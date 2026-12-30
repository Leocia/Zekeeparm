"""Exercise the leader target filter without opening a serial device."""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from lerobot_teleoperator_zhongling import ZhonglingLeader, ZhonglingLeaderConfig


class SmoothingTests(unittest.TestCase):
    def leader(self, **options):
        config = ZhonglingLeaderConfig(port='unused', smoothing_time_constant_s=.04,
                                       **options)
        leader = ZhonglingLeader(config)
        leader._serial = SimpleNamespace(is_open=True)
        leader._last_action = [0.] * 7
        leader._last_action_time = 1.
        leader._read_targets = Mock(return_value=[10.] * 7)
        return leader

    def test_elapsed_time_controls_smoothing(self):
        leader = self.leader(max_step_deg=None)
        with patch('lerobot_teleoperator_zhongling.zhongling_leader.time.perf_counter', return_value=1.02):
            action = leader.get_action()
        for value in action.values():
            self.assertAlmostEqual(value, 10 * (1 - math.exp(-.5)))

    def test_filter_uses_last_limited_output(self):
        leader = self.leader(max_step_deg=.1)
        clock = 'lerobot_teleoperator_zhongling.zhongling_leader.time.perf_counter'
        with patch(clock, return_value=1.02):
            leader.get_action()
        leader._read_targets.return_value = [0.] * 7
        with patch(clock, return_value=1.04):
            action = leader.get_action()
        for value in action.values():
            self.assertAlmostEqual(value, .1 * math.exp(-.5))

    def test_velocity_and_step_limits_still_apply(self):
        leader = self.leader(max_step_deg=.1, max_velocity_deg_s=1)
        with patch('lerobot_teleoperator_zhongling.zhongling_leader.time.perf_counter', return_value=1.02):
            action = leader.get_action()
        for value in action.values():
            self.assertAlmostEqual(value, .02)

    def test_zero_disables_filter(self):
        leader = self.leader(max_step_deg=None)
        leader.config.smoothing_time_constant_s = 0
        self.assertEqual(list(leader.get_action().values()), [10.] * 7)

    def test_invalid_time_constant(self):
        for value in (-1, float('inf'), float('nan')):
            with self.subTest(value=value), self.assertRaises(ValueError):
                ZhonglingLeaderConfig(port='unused', smoothing_time_constant_s=value)


if __name__ == '__main__':
    unittest.main()
