"""Offline unit tests for fast vision startup, early observation stop, and parallel prepare."""

from __future__ import annotations

from collections import deque
from threading import Lock
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from zekeep_llm.robot import RobotTools


class VisionStartupTests(unittest.TestCase):
    def _make_robot(self):
        robot = RobotTools.__new__(RobotTools)
        robot._autostart = True
        robot._startup = Mock()
        robot._vision_topic = '/zekeep/web/vision/detections'
        robot._vision_process = None
        robot._vision_log = None
        robot._vision_file_lock = None
        robot._vision_lock = Lock()
        robot._spin_lock = Lock()
        robot._detections = None
        robot._detection_history = deque(maxlen=60)
        robot._detection_received = 0.0
        robot._validity = Mock()
        robot._triggers = {'enable_robot': Mock()}
        robot._task_heartbeat = Mock()
        robot._manipulate = Mock()
        robot._pick = Mock()
        robot.get_logger = Mock(return_value=Mock())
        robot.get_clock = Mock(return_value=SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_000_000_000)))
        robot._spin_once = Mock()
        return robot

    def test_prepare_starts_vision_before_moveit_and_driver(self):
        robot = self._make_robot()
        order = []
        robot._start_vision = Mock(side_effect=lambda: order.append('vision'))
        robot._startup.ensure.side_effect = lambda name, _ready: order.append(name)
        robot._spin_until = Mock(side_effect=lambda *a, **kw: order.append('telemetry'))

        robot.prepare('detect_blocks')
        self.assertEqual(order, ['vision', 'moveit', 'driver', 'telemetry'])

    def test_prewarm_vision_is_best_effort(self):
        robot = self._make_robot()
        robot._start_vision = Mock(side_effect=RuntimeError('no camera'))
        robot.prewarm_vision()
        robot.get_logger().warning.assert_called_once()

    def test_detect_blocks_starts_immediately_without_publisher_and_returns_early_on_3_frames(self):
        robot = self._make_robot()
        robot.count_publishers = Mock(return_value=0)
        started = []

        def fake_start():
            started.append(time.monotonic())
            now = time.monotonic()
            for idx in range(3):
                frame = {
                    'frame_id': 'base_link',
                    'calibration_status': 'CALIBRATED_STATIONARY',
                    'calibration_identity': 'cal-1',
                    'stamp': {'sec': 99, 'nanosec': (500 + idx * 100) * 1_000_000},
                    'detections': [
                        {'id': f'd{idx}', 'class_name': 'red block', 'confidence': 0.9, 'bbox': [10, 10, 50, 50]}
                    ],
                }
                robot._detections = frame
                robot._detection_received = now
                robot._detection_history.append(frame)

        robot._start_vision = Mock(side_effect=fake_start)

        def fast_spin(predicate, timeout_s, message, **_kw):
            if not predicate():
                raise TimeoutError(message)

        robot._spin_until = Mock(side_effect=fast_spin)
        t0 = time.monotonic()
        result = robot.detect_blocks()
        elapsed = time.monotonic() - t0

        robot._start_vision.assert_called_once()
        self.assertLess(elapsed, 0.5)
        self.assertEqual(result['calibration_status'], 'CALIBRATED_STATIONARY')
        self.assertEqual(len(result['observations']), 1)
        self.assertEqual(result['observations'][0]['class_name'], 'red block')


if __name__ == '__main__':
    unittest.main()
