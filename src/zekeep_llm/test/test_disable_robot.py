"""Disable waits for the real service response even with stale telemetry."""

from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from zekeep_llm.robot import RobotTools


class DisableRobotTest(unittest.TestCase):
    def test_disable_success_and_failure_do_not_require_live_feedback(self):
        for success in (True, False):
            with self.subTest(success=success):
                robot = RobotTools.__new__(RobotTools)
                robot._delegated_busy = False
                robot.cancel_event = None
                robot._require_live_telemetry = Mock(side_effect=RuntimeError('joint_states 已过期: 17.77s'))
                robot.stop_best_effort = Mock()
                future = Mock()
                future.done.side_effect = [False, True, True]
                future.result.return_value = SimpleNamespace(success=success, message='disabled' if success else '驱动拒绝失能')
                service = Mock()
                service.call_async.return_value = future
                robot._triggers = {'disable_robot': service}
                robot._spin_once = Mock()
                with patch('zekeep_llm.robot.rclpy.ok', return_value=True):
                    if success:
                        self.assertEqual(robot._call_trigger('disable_robot'), 'disabled')
                    else:
                        with self.assertRaisesRegex(RuntimeError, '驱动拒绝失能'):
                            robot._call_trigger('disable_robot')
                robot._require_live_telemetry.assert_not_called()
                robot.stop_best_effort.assert_not_called()


if __name__ == '__main__':
    unittest.main()
