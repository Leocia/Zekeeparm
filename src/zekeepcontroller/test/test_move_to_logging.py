"""Check example log precision without creating a ROS node."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from zekeep_msgs.srv import MoveToPoseIK

from zekeepcontroller.examples.log_format import format_log
from zekeepcontroller.examples.move_to import _parse_args
from zekeepcontroller.examples.move_to_pose import DemoMoveToPose, _parse_args as parse_pose_args


class MoveToLoggingTest(unittest.TestCase):
    def test_default_and_full_precision(self):
        message = (
            "error_code=0 joint1=+0.10423 "
            "positions=[0.09708595275878906, -0.00934600830078125] "
            "velocities=[-1e-05, 0.0073261260986328125]"
        )
        with patch("sys.argv", ["MoveTo"]):
            default = _parse_args().full_precision
        with patch("sys.argv", ["MoveTo", "--full-precision"]):
            precise = _parse_args().full_precision

        self.assertEqual(
            format_log(message, default),
            "error_code=0 joint1=+0.10 positions=[0.10, -0.01] velocities=[0.00, 0.01]",
        )
        self.assertEqual(format_log(message, precise), message)

    @patch("zekeepcontroller.examples.move_to_pose.rclpy.spin_until_future_complete")
    def test_pose_ik_only_logs_solution_without_an_action_goal(self, _spin):
        node = Mock(_namespace="zekeep")
        node._query_ik.side_effect = lambda pose: DemoMoveToPose._query_ik(node, pose)
        client = node.create_client.return_value
        client.call_async.return_value.result.return_value = MoveToPoseIK.Response(
            success=True, message="IK solution ready", q_solution=[1.3982977189622154, -2e-6],
        )

        for flag, solution in (
            ([], "[1.40, 0.00]"),
            (["--full-precision"], "[1.3982977189622154, -2e-06]"),
        ):
            with patch("sys.argv", ["MoveToPose", "--ik-only", "--qx", "0.5", *flag]):
                node._target = parse_pose_args()
            self.assertTrue(DemoMoveToPose.run(node))
            node.create_client.assert_called_with(MoveToPoseIK, "/zekeep/move_to_pose_ik")
            self.assertEqual(client.call_async.call_args.args[0].target_pose.orientation.x, 0.5)
            node._move_to_pose.send_goal_async.assert_not_called()
            node.get_logger().info.assert_called_with(
                f"success=True message=IK solution ready\n  q_solution={solution}",
            )

    @patch("zekeepcontroller.examples.move_to_pose.rclpy.spin_until_future_complete")
    def test_pose_action_prints_positions_and_velocities_on_separate_lines(self, _spin):
        with patch("sys.argv", ["MoveToPose"]):
            node = Mock(_target=parse_pose_args())
        goal_handle = node._move_to_pose.send_goal_async.return_value.result.return_value
        goal_handle.get_result_async.return_value.result.return_value.result = SimpleNamespace(
            success=True, message="move_to_traj accepted positions=[1.396009] velocities=[0.017093]",
        )

        self.assertTrue(DemoMoveToPose.run(node))
        node.get_logger().info.assert_called_once_with(
            "success=True message=move_to_traj accepted\n  positions=[1.40]\n  velocities=[0.02]",
        )
