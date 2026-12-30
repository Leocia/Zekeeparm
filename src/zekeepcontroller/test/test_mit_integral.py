"""Exercise the ROS MIT position hold path without connecting motors."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from zekeepcontroller.hardware_config import _add_runtime_config
from zekeepcontroller.hardware_manager import HardwareManager
from zekeepcontroller.joint_mapping import JointCalibration, JointMapping


def manager():
    hardware = HardwareManager.__new__(HardwareManager)
    hardware._arm_control_mode = "mit"
    hardware._gravity_feedforward_enabled = True
    hardware._gravity_feedforward_faulted = False
    hardware._state_machine = "TRAJ_RUNNING"
    hardware._mit_ki = np.array([160.0])
    hardware._mit_integral_tau_limit = np.array([2.0])
    hardware._gravity_comp_tau_limit = np.array([27.0])
    hardware._gravity_comp_tau_rate_limit = np.array([20.0])
    hardware._hybrid_arm_groups = {}
    hardware._joint_mapping = JointMapping([JointCalibration("joint3", direction=-1)])
    hardware._arm_group = SimpleNamespace(
        joint_names=["joint3"], _mit_kp=np.array([240.0]),
        _mit_kd=np.array([5.0]), send_mit=Mock(),
    )
    hardware._endpos_ctrl = SimpleNamespace(_q_target=np.array([0.5]), _qd_target=np.zeros(1))
    hardware._compute_gravity_feedforward = Mock(return_value=np.array([7.2]))
    state = SimpleNamespace(pos=-0.49, vel=0.0, fault_code=0, status_code=1)
    snapshot = SimpleNamespace(state=state, feedback_age_s=0.002)
    motor = SimpleNamespace(get_state_snapshot=Mock(return_value=snapshot))
    hardware._robot = SimpleNamespace(_motor_map={"joint3": motor}, _poll_state=Mock())
    hardware._reset_mit_integral_state()
    return hardware, snapshot


class MitIntegralTest(unittest.TestCase):
    def test_normal_hold_reduces_offset_with_reversed_motor_direction(self):
        hardware, feedback = manager()
        # Quasi-static plant: actual gravity is 1.57 N*m higher than its model.
        motor_gravity = 8.77
        feedback.state.pos = -(0.5 - (motor_gravity - 7.2) / 240.0)
        self.assertGreater(abs(0.5 + feedback.state.pos), 0.005)
        for _ in range(4000):
            hardware._send_endpos_hold_once(0.002)
            motor_tau = hardware._arm_group.send_mit.call_args.kwargs["tau"][0]
            self.assertLessEqual(abs(motor_tau), 9.2 + 1e-9)
            feedback.state.pos = -(0.5 - (motor_gravity + motor_tau) / 240.0)
        self.assertLessEqual(abs(0.5 + feedback.state.pos), 0.0004)
        self.assertGreater(hardware._mit_integral_tau[0], 1.4)

    def test_caps_anti_windup_resets_and_stale_feedback(self):
        hardware, feedback = manager()
        hardware._compute_gravity_feedforward.return_value[:] = 3.0
        for _ in range(1000):
            hardware._send_endpos_hold_once(0.002)
        np.testing.assert_allclose(hardware._mit_integral_tau, 2.0)

        feedback.state.pos = -0.497
        feedback.state.vel = -0.05
        hardware._send_endpos_hold_once(0.002)
        np.testing.assert_allclose(hardware._mit_integral_tau, 1.96)
        feedback.state.pos = -0.49
        feedback.state.vel = 0.0

        # The base MIT PD and gravity demand is already above the limit.
        hardware._compute_gravity_feedforward.return_value[:] = 26.0
        hardware._send_endpos_hold_once(0.002)
        np.testing.assert_allclose(hardware._mit_integral_tau, 0.0)

        hardware._compute_gravity_feedforward.return_value[:] = 3.0
        for _ in range(100):
            hardware._send_endpos_hold_once(0.002)
        self.assertGreater(hardware._mit_integral_tau[0], 0.0)
        feedback.feedback_age_s = 0.2
        hardware._send_endpos_hold_once(0.002)
        np.testing.assert_allclose(hardware._mit_integral_tau, 0.0)

        feedback.feedback_age_s = 0.002
        for _ in range(200):
            hardware._send_endpos_hold_once(0.002)
        hardware._endpos_ctrl._q_target[:] = 0.51
        hardware._send_endpos_hold_once(0.002)
        np.testing.assert_allclose(hardware._mit_integral_tau, 0.0)

        hardware._state_machine = "GRAVITY_COMP"
        for _ in range(200):
            hardware._send_endpos_hold_once(0.002)
        np.testing.assert_allclose(hardware._mit_integral_tau, 0.0)

    def test_runtime_legacy_defaults_and_invalid_integral_limits(self):
        data = {"groups": {"arm": {"joints": ["joint3"]}},
                "control": {"arm_control_mode": "mit", "mit_kp": 240.0, "mit_kd": 5.0},
                "gravity_compensation": {"kp": 1.5, "kd": 1.0, "tau_limit": 27.0,
                                         "tau_rate_limit": 20.0}}
        self.assertEqual(_add_runtime_config(data)["_runtime"]["control"]["mit_ki"], [0.0])
        data["control"].update(mit_ki=160.0, mit_integral_tau_limit=2.0)
        self.assertEqual(_add_runtime_config(data)["_runtime"]["control"]["mit_ki"], [160.0])
        for cap in (-1.0, 0.0, float("nan"), 28.0):
            data["control"]["mit_integral_tau_limit"] = cap
            with self.subTest(cap=cap), self.assertRaises(ValueError):
                _add_runtime_config(data)


if __name__ == "__main__":
    unittest.main()
