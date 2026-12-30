"""Offline verification of desktop shutdown ordering and failure handling."""

import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from threading import Event, RLock

from zekeep_llm.robot import RobotTools
from zekeep_llm.startup import RobotStartup


class ShutdownTest(unittest.TestCase):
    def robot(self, enabled=True):
        robot = RobotTools.__new__(RobotTools)
        robot._startup = Mock()
        robot._startup.running_backends.return_value = {'web_tasks': [1], 'driver': [2], 'moveit': [3]}
        robot.poll = Mock()
        robot._task_heartbeat = Mock()
        robot._call_service = Mock(return_value=SimpleNamespace(success=True, status_json=json.dumps({
            'busy': False, 'owner': '', 'recording': False, 'held_object': False})))
        robot._status = SimpleNamespace(enabled=enabled, control_loop_active=enabled, state_machine='IDLE')
        robot._wait_for_fresh_telemetry = Mock()
        robot._require_live_telemetry = Mock()
        robot._telemetry_is_fresh = Mock(return_value=True)
        robot._require_ready_status = Mock()
        robot._motor_status = {'joint1': (int(enabled), 0.0)}
        robot.cancel_event = Event()
        robot._ai_gravity = False
        robot.hold_unconfirmed = False
        robot._vision_lock = RLock()
        robot._stop_vision = Mock()
        events = []

        def spin(predicate, timeout, message):
            if not predicate():
                raise RuntimeError(message)

        def trigger(name):
            events.append(name)
            if name == 'disable_robot':
                robot._status.enabled = False
                robot._status.control_loop_active = False
                robot._motor_status = {'joint1': (0, 0.0)}

        robot._spin_until = spin
        robot._call_trigger = Mock(side_effect=trigger)
        robot._startup.stop_backend.side_effect = lambda name, processes: events.append(name)
        robot._stop_vision.side_effect = lambda: events.append('vision')
        return robot, events

    def test_home_disable_then_stop_backends(self):
        robot, events = self.robot()
        robot.shutdown_related_backends(Mock())
        self.assertEqual(events, ['safe_home', 'disable_robot', 'vision', 'web_tasks', 'driver', 'moveit'])

    def test_already_disabled_skips_movement(self):
        robot, events = self.robot(enabled=False)
        robot.shutdown_related_backends(Mock())
        self.assertEqual(events, ['vision', 'web_tasks', 'driver', 'moveit'])

    def test_home_failure_keeps_all_ros_processes(self):
        robot, _ = self.robot()
        robot._call_trigger.side_effect = RuntimeError('回零失败')
        with self.assertRaisesRegex(RuntimeError, '回零失败'):
            robot.shutdown_related_backends(Mock())
        robot._call_trigger.assert_called_once_with('safe_home')
        robot._startup.stop_backend.assert_not_called()
        robot._stop_vision.assert_not_called()

    def test_unconfirmed_disable_keeps_backends(self):
        robot, _ = self.robot()
        robot._call_trigger.side_effect = lambda name: None
        with self.assertRaisesRegex(RuntimeError, '未确认机械臂电机全部失能'):
            robot.shutdown_related_backends(Mock())
        robot._startup.stop_backend.assert_not_called()

    def test_cancel_after_home_preserves_holding(self):
        robot, _ = self.robot()
        robot._call_trigger.side_effect = lambda name: robot.cancel_event.set()
        with self.assertRaisesRegex(RuntimeError, '已取消自动关闭'):
            robot.shutdown_related_backends(Mock())
        robot._call_trigger.assert_called_once_with('safe_home')
        robot._startup.stop_backend.assert_not_called()

    def test_held_object_blocks_shutdown(self):
        robot, _ = self.robot()
        robot._call_service.return_value.status_json = json.dumps({'held_object': True})
        with self.assertRaisesRegex(RuntimeError, '夹持物'):
            robot.shutdown_related_backends(Mock())
        robot._call_trigger.assert_not_called()
        robot._startup.stop_backend.assert_not_called()

    def test_driver_stop_timeout_never_force_kills(self):
        import psutil
        process = Mock()
        process.wait.side_effect = psutil.TimeoutExpired(15)
        with self.assertRaisesRegex(RuntimeError, '未正常退出'):
            RobotStartup.stop_backend('driver', [process])
        process.send_signal.assert_called_once()
        process.kill.assert_not_called()


if __name__ == '__main__':
    unittest.main()
