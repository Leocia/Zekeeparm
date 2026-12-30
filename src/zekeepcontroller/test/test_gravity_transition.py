"""Check gravity-compensation startup and configuration without hardware."""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/zekeepcontroller'))
from zekeepcontroller.hardware_config import _add_runtime_config
from zekeepcontroller.hardware_manager import HardwareManager


def manager(duration=.5):
    hardware = HardwareManager.__new__(HardwareManager)
    hardware._cmd_lock = threading.RLock()
    hardware._arm_group = SimpleNamespace(joint_names=[f'joint{i}' for i in range(1, 7)],
                                         mode_mit=Mock(return_value=True), send_mit=Mock())
    hardware._robot = SimpleNamespace(has_gripper=False, _rate=4, control_loop_active=False,
        stop_control_loop=Mock(), disable_all=Mock(), enable_all=Mock(), start_control_loop=Mock())
    hardware._endpos_ctrl = SimpleNamespace(_running=False)
    hardware._require_motion_available = Mock()
    hardware._gravity_compensation_enabled = True
    hardware._motion_authorized = True
    hardware._gravity_comp_trial_authorized = False
    hardware._gravity_comp_dynamics_verified = True
    hardware._gravity_comp_dynamics_source = 'test-model'
    hardware._state_machine = 'IDLE'
    hardware._gravity_comp_active = False
    hardware._enabled = False
    hardware._motion_generation = 0
    hardware._home_cancel = threading.Event()
    hardware._error_codes = []
    hardware.stop_gravity_compensation = Mock()
    hardware.stop_motion = Mock()
    hardware._reset_gravity_feedforward_state = Mock()
    hardware.set_state_machine = Mock()
    hardware.get_joint_positions = Mock(return_value=np.zeros(6))
    hardware._read_gravity_comp_positions = Mock(return_value=np.zeros(6))
    hardware.get_joint_velocities = Mock(return_value=np.zeros(6))
    hardware._gravity_stop_assist_enabled = False
    hardware._compute_gravity_stop_assist = Mock(return_value=np.zeros(6))
    hardware._compute_gravity_torque = Mock(return_value=np.ones(6))
    hardware._limit_gravity_comp_torque = lambda tau, dt: tau
    hardware._joint_mapping = SimpleNamespace(positions_to_motor=np.copy, efforts_to_motor=np.copy)
    hardware._gc_model = None
    hardware._pad_q_for_model = lambda model, q, n: q
    hardware._arm_mit_kp = np.full(6, 100.)
    hardware._arm_mit_kd = np.full(6, 5.)
    hardware._gravity_comp_kp = np.full(6, 1.5)
    hardware._gravity_comp_kd = np.ones(6)
    hardware._gravity_comp_transition_duration = duration
    return hardware


class GravityTransitionTest(unittest.TestCase):
    @patch('zekeepcontroller.hardware_manager.validate_dynamics_model')
    @patch('zekeepcontroller.hardware_manager.time.sleep')
    def test_start_holds_then_fades_to_compliant_gains(self, sleep, validate):
        hardware = manager()
        hardware.start_gravity_compensation()
        np.testing.assert_allclose(hardware._arm_group.mode_mit.call_args.kwargs['kp'], 100.)
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.kwargs['kp'], 100.)
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.args[0], 0.)
        hardware._read_gravity_comp_positions.return_value = np.full(6, .1)
        hardware._gravity_comp_tick(hardware._robot, .25)
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.kwargs['kp'], 50.75)
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.kwargs['kd'], 3.)
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.args[0], .05)
        hardware._gravity_comp_tick(hardware._robot, .25)
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.kwargs['kp'], 1.5)
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.kwargs['kd'], 1.)
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.args[0], .1)
        hardware._arm_group.send_mit.assert_called()
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.kwargs['tau'], 1.)
        hardware._robot.start_control_loop.assert_called_once()

    @patch('zekeepcontroller.hardware_manager.validate_dynamics_model')
    @patch('zekeepcontroller.hardware_manager.time.sleep')
    def test_existing_mit_hold_is_not_disabled_before_fade(self, sleep, validate):
        hardware = manager()
        hardware._enabled = True
        hardware._arm_group.mode = 'mit'
        hardware.start_gravity_compensation()
        hardware._robot.disable_all.assert_not_called()
        hardware._arm_group.mode_mit.assert_not_called()
        sleep.assert_not_called()
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.kwargs['kp'], 100.)

    @patch('zekeepcontroller.hardware_manager.validate_dynamics_model')
    @patch('zekeepcontroller.hardware_manager.time.sleep')
    def test_zero_duration_preserves_immediate_compliant_mode(self, sleep, validate):
        hardware = manager(0.)
        hardware.start_gravity_compensation()
        np.testing.assert_allclose(hardware._arm_group.mode_mit.call_args.kwargs['kp'], 1.5)
        np.testing.assert_allclose(hardware._arm_group.send_mit.call_args.kwargs['kp'], 1.5)

    @patch('zekeepcontroller.hardware_manager.validate_dynamics_model')
    @patch('zekeepcontroller.hardware_manager.time.sleep')
    def test_send_failure_disables_output(self, sleep, validate):
        hardware = manager()
        hardware._arm_group.send_mit.side_effect = OSError('test write failure')
        with self.assertRaises(OSError):
            hardware.start_gravity_compensation()
        self.assertFalse(hardware._gravity_comp_active)
        self.assertFalse(hardware._enabled)
        hardware._robot.start_control_loop.assert_not_called()
        self.assertEqual(hardware._robot.disable_all.call_count, 3)
        self.assertTrue(hardware._home_cancel.is_set())
        self.assertIn("ENABLE_FAILED", hardware._error_codes)

    def test_stopping_gravity_requests_verified_pos_vel_gains(self):
        hardware = manager()
        del hardware.stop_gravity_compensation
        hardware._sync_control_loop_fault = Mock()
        hardware._gravity_comp_active = True
        hardware._gravity_comp_q_last = np.zeros(6)
        hardware._gravity_comp_tau_last = None
        hardware._gravity_stop_assist_active = np.zeros(6, dtype=bool)
        hardware._enabled = True
        hardware._arm_control_mode = 'posvel'
        hardware._robot.control_loop_error = None
        hardware._start_endpos_loop = Mock()

        hardware.stop_gravity_compensation()

        self.assertFalse(hardware._gravity_comp_active)
        self.assertTrue(hardware._start_endpos_loop.call_args.kwargs['reuse_verified_gains'])
        np.testing.assert_array_equal(hardware._start_endpos_loop.call_args.args[0], np.zeros(6))
        hardware._robot.disable_all.assert_not_called()

    def test_runtime_validates_duration_and_expands_scalar_gains(self):
        for duration in (0., .5, -1., float('nan'), float('inf')):
            data = {'groups': {'arm': {'joints': [f'joint{i}' for i in range(1, 7)]}},
                    'control': {'arm_control_mode': 'mit', 'mit_kp': 100., 'mit_kd': 5.},
                    'gravity_compensation': {'kp': 1.5, 'kd': 1., 'transition_duration': duration}}
            with self.subTest(duration=duration):
                if duration >= 0 and np.isfinite(duration):
                    runtime = _add_runtime_config(data)['_runtime']['gravity_compensation']
                    self.assertEqual(runtime['transition_duration'], duration)
                    self.assertEqual(runtime['kp'], [1.5] * 6)
                    self.assertEqual(runtime['kd'], [1.] * 6)
                else:
                    with self.assertRaisesRegex(ValueError, 'transition_duration'):
                        _add_runtime_config(data)

    def test_all_profiles_and_sdk_use_requested_parameters(self):
        for path in (ROOT / 'src/zekeep_bringup/config').glob('zekeep_hardware*.yaml'):
            overrides = yaml.safe_load(path.read_text())['models']['sixaxis']['overrides']
            config = overrides['gravity_compensation']
            with self.subTest(profile=path.name):
                self.assertEqual(config['kp'], [1.5, 1.5, 1.5, 1.0, 1.0, 1.0])
                self.assertEqual(config['kd'], 1.)
                self.assertEqual(config['transition_duration'], .5)
                self.assertEqual(config['tau_scale'], [1.] * 6)
                self.assertEqual(config['tau_scale_positive'], [1.] * 6)
                self.assertEqual(overrides['control']['arm_control_mode'], 'posvel')
                self.assertFalse(overrides['control']['gravity_feedforward']['enabled'])
        grasp = 'rebot_grasp' if (ROOT / 'src/rebot_grasp').is_dir() else 'zekeep_grasp'
        config = yaml.safe_load((ROOT / 'src' / grasp / 'config/default.yaml').read_text())['official_sdk']
        self.assertEqual(config['arm_control_mode'], 'posvel')
        self.assertEqual(config['gravity_tau_scale'], [1.] * 6)
        self.assertEqual(config['gravity_tau_scale_positive'], [1., 1., 1.2, 1., 1., 1.])


if __name__ == '__main__':
    unittest.main()
