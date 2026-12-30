"""Offline ROS 2 regression for lost Action acceptance responses."""

from concurrent.futures import Future
from contextlib import contextmanager
import os
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import patch
from uuid import uuid4

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src' / package) for package in ('zekeep_grasp', 'zekeep_teach')]
from drivers.robot.ros_robot_client import RosRobotClient
from zekeep_teach.ros_client import TeachRosClient


class ActionRecoveryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        rclpy.init(domain_id=100 + uuid4().int % 100, signal_handler_options=SignalHandlerOptions.NO)

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    @staticmethod
    def goal(wait_for_cancel=False):
        goal = FollowJointTrajectory.Goal()
        goal.goal_time_tolerance.sec = int(wait_for_cancel)
        return goal

    @contextmanager
    def client_and_server(self, client_type):
        namespace = 'action_recovery_' + uuid4().hex
        shutdown = threading.Event()
        cancelled_ids = []
        node = rclpy.create_node(namespace + '_server')

        def execute(handle):
            if handle.request.goal_time_tolerance.sec:
                while not shutdown.wait(0.01):
                    if handle.is_cancel_requested:
                        handle.canceled()
                        break
                else:
                    handle.abort()
            else:
                handle.succeed()
            return FollowJointTrajectory.Result()

        def cancel(handle):
            cancelled_ids.append(bytes(handle.goal_id.uuid))
            return CancelResponse.ACCEPT

        server = ActionServer(node, FollowJointTrajectory, f'/{namespace}/follow_joint_trajectory',
                              execute, callback_group=ReentrantCallbackGroup(),
                              cancel_callback=cancel)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        client = None
        try:
            kwargs = {'T_link6_to_end': np.eye(4)} if client_type is RosRobotClient else {}
            client = client_type(namespace=namespace, joint_state_topic=f'/{namespace}/joint_states',
                                 timeout_s=4.0, joint_state_max_age_s=0.5, **kwargs)
            client._spin_thread.start()
            action = client._follow_joint_trajectory_client
            self.assertTrue(action.wait_for_server(timeout_sec=4.0))
            yield client, action, cancelled_ids
            client.close()
            client = None
        finally:
            shutdown.set()
            if client is not None:
                # The fixture can discard an unresolved goal in its isolated domain.
                client._executor.shutdown(timeout_sec=4.0)
                client._spin_thread.join(timeout=4.0)
                client._node.destroy_node()
            executor.shutdown(timeout_sec=4.0)
            thread.join(timeout=4.0)
            server.destroy()
            node.destroy_node()

    def test_lost_acceptance_response_can_cancel_by_original_uuid(self):
        for client_type in (RosRobotClient, TeachRosClient):
            with self.subTest(client=client_type.__name__), self.client_and_server(client_type) as fixture:
                client, action, cancelled_ids = fixture
                send = action.send_goal_async
                unrelated = client._wait_future(send(self.goal(wait_for_cancel=True)), 4.0)
                self.assertTrue(unrelated.accepted)

                def lose_response(goal, *, goal_uuid):
                    broken = Future()

                    def drop(accepted):
                        try:
                            if not accepted.result().accepted:
                                raise AssertionError('Dummy server unexpectedly rejected the goal')
                        except Exception as exc:
                            broken.set_exception(exc)
                        else:
                            broken.set_exception(RuntimeError('injected acceptance response failure'))

                    send(goal, goal_uuid=goal_uuid).add_done_callback(drop)
                    return broken

                with patch.object(action, 'send_goal_async', side_effect=lose_response):
                    with self.assertRaisesRegex(RuntimeError, 'injected acceptance response failure'):
                        client._run_action(action, self.goal(wait_for_cancel=True), 4.0)
                self.assertFalse(client._action_starting)
                old_id = bytes(client._unconfirmed_goal[1].uuid)
                client.cancel_active(timeout_s=4.0)
                self.assertEqual(cancelled_ids, [old_id])
                unrelated_result = unrelated.get_result_async()
                self.assertFalse(unrelated_result.done())
                client._wait_future(unrelated.cancel_goal_async(), 4.0)
                self.assertEqual(client._wait_future(unrelated_result, 4.0).status,
                                 GoalStatus.STATUS_CANCELED)
                self.assertIsNone(client._unconfirmed_goal)
                self.assertEqual(client._run_action(action, self.goal(), 4.0).error_code, 0)

    def test_unknown_goal_blocks_retries_until_late_goal_is_terminal(self):
        for client_type in (RosRobotClient, TeachRosClient):
            with self.subTest(client=client_type.__name__), self.client_and_server(client_type) as fixture:
                client, action, cancelled_ids = fixture
                old_goal = self.goal(wait_for_cancel=True)
                broken = Future()
                broken.set_exception(RuntimeError('injected acceptance response failure'))
                with patch.object(action, 'send_goal_async', return_value=broken) as send:
                    with self.assertRaisesRegex(RuntimeError, 'injected acceptance response failure'):
                        client._run_action(action, old_goal, 4.0)
                    old_id = send.call_args.kwargs['goal_uuid']
                    with self.assertRaisesRegex(RuntimeError, 'termination unconfirmed'):
                        client._run_action(action, self.goal(), 4.0)
                    send.assert_called_once()
                self.assertFalse(client._action_starting)
                self.assertEqual(client._unconfirmed_goal[1], old_id)
                delayed = client._wait_future(action.send_goal_async(old_goal, goal_uuid=old_id), 4.0)
                self.assertTrue(delayed.accepted)
                result = client._run_action(action, self.goal(), 4.0)
                self.assertEqual(result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)
                self.assertEqual(cancelled_ids, [bytes(old_id.uuid)])
                self.assertEqual(client._wait_future(delayed.get_result_async(), 4.0).status,
                                 GoalStatus.STATUS_CANCELED)
                self.assertIsNone(client._unconfirmed_goal)


if __name__ == '__main__':
    unittest.main(verbosity=2)
