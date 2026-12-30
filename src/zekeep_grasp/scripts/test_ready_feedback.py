"""Offline checks for the direct SDK's arrival confirmation."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parents[1] / "zekeeparm_SDK")]
from drivers.robot.official_sdk_robot import OfficialSdkRobot
from zekeeparm_SDK.actuator.joint_group import StaleMotorFeedbackError


class ReadyFeedbackTest(unittest.TestCase):
    def setUp(self):
        self.robot = OfficialSdkRobot.__new__(OfficialSdkRobot)
        self.robot.cfg = {}
        self.robot.grasp_driver = SimpleNamespace(_gripper_name="gripper")
        self.robot._arm = Mock()
        self.read = self.robot._arm.get_state
        self.target = np.zeros(6)

    @patch("drivers.robot.official_sdk_robot.time.sleep")
    def test_fresh_samples_restart_after_stale_gripper(self, _sleep):
        fresh = (np.zeros(7), np.zeros(7), np.zeros(7))
        self.read.side_effect = [fresh, fresh, StaleMotorFeedbackError("gripper")] + [fresh] * 5
        self.robot._wait_for_target_reached(self.target)
        self.assertEqual(self.read.call_count, 8)

    @patch("drivers.robot.official_sdk_robot.time.sleep")
    def test_persistent_gripper_or_stale_arm_stops_confirmation(self, _sleep):
        for name, attempts in (("gripper", 2), ("joint2", 1)):
            with self.subTest(name=name):
                self.read.reset_mock()
                self.read.side_effect = StaleMotorFeedbackError(name)
                with self.assertRaisesRegex(RuntimeError, f"{name}: stale motor feedback"):
                    self.robot._wait_for_target_reached(self.target)
                self.assertEqual(self.read.call_count, attempts)


if __name__ == "__main__":
    unittest.main()
