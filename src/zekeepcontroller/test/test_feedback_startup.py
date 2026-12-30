"""Verify the initial joint feedback wait without opening the motor transport."""

import unittest
from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time

from zekeepcontroller.ros_publishers import JointStatePublisher


class FeedbackStartupTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.node.create_publisher.side_effect = lambda *args, **kwargs: Mock()
        self.node.get_clock().now().to_msg.return_value = Time()
        self.hardware = Mock(
            joint_names=["joint1"], has_gripper=True, error_codes=[],
            mode="posvel", enabled=False, control_loop_active=False, state_machine="IDLE",
        )
        self.hardware.get_joint_status_codes.return_value = [0]
        self.hardware.get_joint_state.return_value = ([0.1], [0.2], [0.3])
        self.hardware.get_gripper_state.return_value = (0.0, 0.0, 0.0, 0)
        self.hardware.gripper_open_position = 0.0
        self.hardware.gripper_close_position = 1.0
        self.hardware.gripper_max_width = 0.08
        self.publisher = JointStatePublisher(self.node, self.hardware, "zekeep", 100.0)
        self.warn = self.node.get_logger().warn

    @patch("zekeepcontroller.ros_publishers.monotonic", return_value=10.0)
    def test_first_complete_sample_ends_startup_wait(self, clock):
        self.hardware.get_gripper_state.side_effect = RuntimeError("gripper: no motor feedback")
        self.publisher.publish()
        self.warn.assert_not_called()
        self.publisher._publisher.publish.assert_not_called()
        self.publisher._joint_state_publishers["joint1"].publish.assert_not_called()

        clock.return_value = 10.01
        self.hardware.get_gripper_state.side_effect = None
        self.publisher.publish()
        self.publisher._publisher.publish.assert_called_once()
        msg = self.publisher._publisher.publish.call_args.args[0]
        self.assertEqual(msg.name, ["joint1", "gripper_joint", "right_joint"])

        self.hardware.get_joint_state.side_effect = RuntimeError("joint1: no motor feedback")
        self.publisher.publish()
        self.warn.assert_called_once_with("joint state read failed: joint1: no motor feedback")

    @patch("zekeepcontroller.ros_publishers.monotonic", return_value=10.0)
    def test_missing_feedback_warns_at_timeout_and_can_recover(self, clock):
        self.hardware.get_joint_state.side_effect = RuntimeError("joint1: no motor feedback")
        self.publisher.publish()
        self.warn.assert_not_called()

        clock.return_value = 10.25
        self.publisher.publish()
        self.warn.assert_called_once_with("joint state read failed: joint1: no motor feedback")
        self.publisher._publisher.publish.assert_not_called()

        self.hardware.get_joint_state.side_effect = None
        self.publisher.publish()
        self.publisher._publisher.publish.assert_called_once()

    @patch("zekeepcontroller.ros_publishers.monotonic", return_value=10.0)
    def test_other_feedback_errors_warn_immediately(self, _clock):
        self.hardware.get_joint_state.side_effect = RuntimeError("joint1: stale motor feedback")
        self.publisher.publish()
        self.warn.assert_called_once_with("joint state read failed: joint1: stale motor feedback")
