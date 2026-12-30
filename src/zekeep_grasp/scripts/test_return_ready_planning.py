"""Offline coverage for collision-checked return-to-ready planning."""

from pathlib import Path
import sys
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np
from moveit_msgs.msg import RobotState, RobotTrajectory
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parent / 'zekeep_shadow')]
from drivers.robot.ros_robot_client import RosRobotClient
from zekeep_shadow.web_pipeline_grasp import RosPipelineGraspRunner


class ReturnReadyPlanningTest(unittest.TestCase):
    def setUp(self):
        self.client = RosRobotClient.__new__(RosRobotClient)
        self.client._GetStateValidity = GetStateValidity
        self.client._RobotState = RobotState
        self.client._RobotTrajectory = RobotTrajectory
        self.client._JointState = JointState
        self.client._JointTrajectoryPoint = JointTrajectoryPoint
        self.client._gripper_open_joint_position_m = 0.031
        self.client._timeout_s = 1.0
        self.client._state_validity_client = Mock()
        self.client._wait_future = Mock(return_value=SimpleNamespace(valid=True))
        self.start = np.zeros(6)
        self.target = np.array([0.051, -0.03, 0.01, 0, 0, 0])

    def test_direct_path_checks_every_sample_and_preserves_line(self):
        trajectory = self.client.plan_direct_joint_path(
            self.start, self.target, max_joint_velocity_rad_s=0.2, gripper_open=True)
        requests = [call.args[0] for call in self.client._state_validity_client.call_async.call_args_list]
        samples = np.array([request.robot_state.joint_state.position[:6] for request in requests])
        self.assertEqual(len(samples), 7)
        np.testing.assert_allclose(samples[0], self.start)
        np.testing.assert_allclose(samples[-1], self.target)
        self.assertLessEqual(np.max(np.abs(np.diff(samples, axis=0))), 0.01)
        self.assertTrue(all(request.robot_state.is_diff for request in requests))
        self.assertTrue(all(list(request.robot_state.joint_state.position[6:]) == [0.031, 0.031] for request in requests))
        points = trajectory.joint_trajectory.points
        self.assertEqual(len(points), 2)
        np.testing.assert_allclose(points[0].positions, self.start)
        np.testing.assert_allclose(points[1].positions, self.target)
        self.assertEqual(list(points[0].velocities), [0.0] * 6)
        self.assertEqual(list(points[1].velocities), [0.0] * 6)
        duration = points[1].time_from_start.sec + points[1].time_from_start.nanosec * 1e-9
        self.assertLessEqual(1.5 * 0.051 / duration, 0.2)

    def test_collision_and_unavailable_service_reject_direct_path(self):
        self.client._wait_future.side_effect = [SimpleNamespace(valid=True), SimpleNamespace(valid=False)]
        self.assertIsNone(self.client.plan_direct_joint_path(self.start, self.target, max_joint_velocity_rad_s=0.2))
        self.assertEqual(self.client._state_validity_client.call_async.call_count, 2)
        self.client._state_validity_client.wait_for_service.return_value = False
        self.assertIsNone(self.client.plan_direct_joint_path(self.start, self.target, max_joint_velocity_rad_s=0.2))

    def test_cancelled_validation_does_not_return_trajectory(self):
        cancel = Event()
        cancel.set()
        with self.assertRaisesRegex(RuntimeError, 'cancelled'):
            self.client.plan_direct_joint_path(self.start, self.target, max_joint_velocity_rad_s=0.2, cancel_event=cancel)
        self.client._state_validity_client.call_async.assert_not_called()

    def test_return_ready_prefers_direct_and_falls_back_only_when_rejected(self):
        runner = RosPipelineGraspRunner.__new__(RosPipelineGraspRunner)
        runner.cfg = {'official_sdk': {'ready_joints': self.target.tolist()}}
        runner.speed = 0.2
        runner.client = Mock()
        runner.client.latest_sample.return_value = SimpleNamespace(positions=self.start)
        runner.joint_plan = Mock(return_value='rrt')
        runner.execute_trajectory = Mock()
        checkpoint, feedback, cancel = Mock(), Mock(), Event()

        runner.client.plan_direct_joint_path.return_value = 'direct'
        runner.return_ready(checkpoint, feedback, cancel, label='visual return ready')
        runner.joint_plan.assert_not_called()
        runner.execute_trajectory.assert_called_once_with('direct', 'RETURNING_READY', checkpoint, feedback, cancel)

        runner.client.plan_direct_joint_path.return_value = None
        runner.return_ready(checkpoint, feedback, cancel, label='visual return ready')
        runner.joint_plan.assert_called_once()
        runner.execute_trajectory.assert_called_with('rrt', 'RETURNING_READY', checkpoint, feedback, cancel)


if __name__ == '__main__':
    unittest.main()
