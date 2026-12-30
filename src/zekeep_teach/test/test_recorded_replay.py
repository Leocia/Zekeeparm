"""Offline checks for recorded timing, smoothing and replay bounds."""

from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from zekeep_teach.cli import MotionWorker, build_teach_config, decode_key, dispatch_key
from zekeep_teach.robot import RosTeachRobot, TeachConfig
from zekeep_teach.session import TeachingSample, TeachingSession, retime_path


def samples(times, angles):
    return [TeachingSample.create([q] * 6, captured_s=t) for t, q in zip(times, angles)]


class RecordedReplayTests(unittest.TestCase):
    def test_terminal_ignores_enter_after_guiding_key(self):
        robot = Mock()
        worker = MotionWorker(robot)
        messages = []

        for char in (b"t", b"\r", b"\n"):
            self.assertTrue(dispatch_key(
                decode_key(char), robot, worker, Path("unused.json"), report=messages.append,
            ))

        robot.enter_guiding.assert_called_once_with()
        self.assertEqual(messages, ["[Key T] guiding enabled"])

    def test_terminal_reports_replay_completion_and_error(self):
        robot = Mock()
        worker = MotionWorker(robot)
        messages = []
        robot.replay_path.side_effect = RuntimeError("trajectory aborted")

        for key in ("1", "1", "2"):
            dispatch_key(key, robot, worker, Path("unused.json"), report=messages.append)
            worker.join(timeout_s=1.0)

        self.assertEqual(messages, [
            "[Replay] point replay started",
            "[Replay] point replay completed",
            "[Replay] point replay started",
            "[Replay] point replay completed",
            "[Replay] path replay started",
            "[Replay] path replay ended: trajectory aborted",
        ])

    def test_recorded_timing_and_pause(self):
        path = samples([5, 6, 8, 9], [0, .1, .1, .2])
        result = retime_path(path, preserve_timing=True, max_velocity_rad_s=1,
                             minimum_segment_s=.05)
        np.testing.assert_allclose([p.time_from_start_s for p in result], [0, 1, 3, 4])
        np.testing.assert_array_equal(result[1].velocities, np.zeros(6))
        np.testing.assert_array_equal(result[2].velocities, np.zeros(6))

    def test_dense_interpolation_obeys_limits(self):
        path = samples([0, .01, .025, .04], [0, .3, .4, -.1])
        result = retime_path(path, preserve_timing=True, max_velocity_rad_s=.4,
                             max_acceleration_rad_s2=.8, minimum_segment_s=.05)
        original = np.array([p.captured_s for p in path])
        times = np.array([p.time_from_start_s for p in result])
        np.testing.assert_allclose(times[1:] / original[1:], times[-1] / original[-1])
        self.assertGreaterEqual(np.min(np.diff(times)), .05 - 1e-12)
        for a, b in zip(result, result[1:]):
            h = b.time_from_start_s - a.time_from_start_s
            u = np.linspace(0, 1, 1001)[:, None]
            delta = b.positions - a.positions
            c2 = 3 * delta - h * (2 * a.velocities + b.velocities)
            c3 = -2 * delta + h * (a.velocities + b.velocities)
            q = a.positions + h * a.velocities * u + c2 * u**2 + c3 * u**3
            velocity = a.velocities + (2 * c2 * u + 3 * c3 * u**2) / h
            acceleration = (2 * c2 + 6 * c3 * u) / h**2
            self.assertLessEqual(float(np.max(np.abs(velocity))), .4 + 1e-10)
            self.assertLessEqual(float(np.max(np.abs(acceleration))), .8 + 1e-10)
            self.assertTrue(np.all(q >= np.minimum(a.positions, b.positions) - 1e-12))
            self.assertTrue(np.all(q <= np.maximum(a.positions, b.positions) + 1e-12))

    def test_smoothing_bounds_and_endpoints(self):
        path = samples(np.arange(21) * .05, [0, .1] * 10 + [0])
        result = retime_path(path, preserve_timing=True, max_velocity_rad_s=1,
                             minimum_segment_s=.05, smoothing_time_s=.05,
                             max_smoothing_deviation_rad=.01)
        adjustments = np.array([a.positions - b.positions for a, b in zip(result, path)])
        self.assertGreater(float(np.max(np.abs(adjustments))), 0)
        self.assertLessEqual(float(np.max(np.abs(adjustments))), .01 + 1e-12)
        np.testing.assert_array_equal(result[0].positions, path[0].positions)
        np.testing.assert_array_equal(result[-1].positions, path[-1].positions)

    def test_invalid_timestamps_and_limits(self):
        for times in ([0, 0], [1, 0]):
            with self.subTest(times=times), self.assertRaises(ValueError):
                retime_path(samples(times, [0, .1]), preserve_timing=True,
                            max_velocity_rad_s=1, minimum_segment_s=.05)
        for name in ('max_velocity_rad_s', 'minimum_segment_s',
                     'max_acceleration_rad_s2', 'max_smoothing_deviation_rad'):
            for value in (0, -1, float('nan'), float('inf')):
                options = dict(max_velocity_rad_s=1, minimum_segment_s=.05)
                options[name] = value
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    retime_path(samples([0, 1], [0, .1]), **options)

    def test_legacy_retiming_remains_available(self):
        path = samples([0, 100], [0, .1])
        result = retime_path(path, max_velocity_rad_s=.1, minimum_segment_s=.05)
        self.assertAlmostEqual(result[-1].time_from_start_s, 1.5)

    def test_facade_keeps_stationary_samples(self):
        path = samples([0, 1, 2, 3], [0, .1, .1, .2])
        client = Mock()
        client.latest_sample.return_value.positions = np.zeros(6)
        robot = RosTeachRobot(client, TeachConfig(replay_smoothing_time_s=0),
                              session=TeachingSession(path=path))
        robot._prepare_replay = Mock()
        robot._finish_replay = Mock()
        robot._wait_for_settle = Mock()
        robot.replay_path()
        actual = client.execute_joint_trajectory.call_args.args[0]
        self.assertEqual(len(actual), len(path))
        self.assertAlmostEqual(actual[-1].time_from_start_s, 3)

    def test_config_rejects_invalid_new_settings(self):
        for options in ({'replay_use_recorded_timing': 'false'},
                        {'replay_smoothing_time_s': -1},
                        {'replay_smoothing_time_s': float('nan')},
                        {'replay_max_acceleration_rad_s2': 0}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                build_teach_config(options)
        config, _ = build_teach_config({'replay_use_recorded_timing': False,
                                        'replay_smoothing_time_s': 0})
        self.assertFalse(config.replay_use_recorded_timing)


if __name__ == '__main__':
    unittest.main()
