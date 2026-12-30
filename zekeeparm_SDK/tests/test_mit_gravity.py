"""Test the regular MIT command path against independent static RNEA torques."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pinocchio as pin
import yaml

from zekeeparm_SDK import RebotArm
from zekeeparm_SDK.controllers import RebotArmEndPose
from zekeeparm_SDK.kinematics import compute_fk

GRASP = Path(__file__).resolve().parents[2] / "src/zekeep_grasp"


class MitGravityTest(unittest.TestCase):
    def setUp(self):
        self.arm = RebotArm()
        self.ctrl = RebotArmEndPose(self.arm, arm_control_mode="mit")
        self.motor = [Mock() for _ in self.arm.joint_names]
        self.bus = Mock()
        self.bus.add_damiao_motor.side_effect = self.motor
        with patch.object(self.arm, "_make_controller", return_value=self.bus):
            self.arm.connect()
        self.q = np.array([0.1, 0.7, 0.8, -0.6, 0.2, 0.3])
        self.feedback(self.q)

    def feedback(self, q):
        for motor, p in zip(self.motor, [*(-q), 0.01]):
            state = SimpleNamespace(pos=p, vel=0.0, torq=0.0, status_code=1)
            motor.get_state_snapshot.return_value = SimpleNamespace(state=state, feedback_age_s=0.0)

    def send(self):
        self.ctrl._loop_cb(self.arm, 0.002)
        return np.array([m.send_mit.call_args.args[4] for m in self.motor[:6]])

    def rnea(self, q):
        m = self.ctrl._model
        zero = np.zeros(m.nv)
        return pin.rnea(m, m.createData(), q, zero, zero).copy()

    def test_live_pose_not_target_or_fixed_scale(self):
        self.ctrl._q_target[:] = -self.q
        self.assertIsNot(self.ctrl._data, self.ctrl._gravity_data)
        rng = np.random.default_rng(6)
        model = self.ctrl._model
        poses = rng.uniform(
            model.lowerPositionLimit, model.upperPositionLimit, (128, 6)
        )
        for q in poses:
            self.feedback(q)
            np.testing.assert_allclose(self.send(), -self.rnea(q), atol=1e-10)
        self.assertEqual(self.bus.poll_feedback_once.call_count, len(poses))
        self.assertEqual(self.motor[2].send_mit.call_args.args[0], -self.q[2])

    def test_missing_and_invalid_feedback(self):
        for state, error in ((None, "no motor feedback"),
                             (SimpleNamespace(pos=np.nan, vel=0.0, torq=0.0), "invalid motor feedback")):
            self.motor[2].get_state_snapshot.return_value.state = state
            with self.assertRaisesRegex(RuntimeError, f"joint3: {error}"):
                self.send()
        self.motor[0].send_mit.assert_not_called()

    def test_gravity_off(self):
        self.ctrl = RebotArmEndPose(
            self.arm, arm_control_mode="mit", use_gravity_ff=False
        )
        np.testing.assert_array_equal(self.send(), np.zeros(6))
        self.bus.poll_feedback_once.assert_not_called()

    def test_ik_uses_same_joint_convention(self):
        self.ctrl._running = True
        p, r, _ = compute_fk(self.ctrl._model, self.q)
        self.assertTrue(self.ctrl.move_to_ik(*p, *pin.rpy.matrixToRpy(r)))
        np.testing.assert_allclose(self.ctrl._q_target, -self.q, atol=1e-4)
        with patch(
            "zekeeparm_SDK.controllers.rebotarm_endpose_controller.threading.Thread"
        ):
            self.assertTrue(
                self.ctrl.move_to_traj(*p, *pin.rpy.matrixToRpy(r), duration=0.2)
            )
        np.testing.assert_allclose(self.ctrl._traj[-1], -self.q, atol=1e-4)

    @unittest.skipUnless(GRASP.is_dir(), "Requires the workspace grasp adapter")
    def test_grasp_converts_torque_once(self):
        with patch.object(sys, "path", [str(GRASP), *sys.path]):
            from drivers.robot.grasp_driver import install_arm_joint_mapping
            from drivers.robot.official_sdk_robot import OfficialSdkRobot
        cfg = yaml.safe_load((GRASP / "config/default.yaml").read_text())
        mapping = cfg["robot"]["joint_mapping"]
        mapping["joint3"]["model_zero"] = 0.03
        install_arm_joint_mapping(self.arm, self.arm.arm, mapping)
        self.ctrl._q_target[:] = self.q
        adapter = OfficialSdkRobot.__new__(OfficialSdkRobot)
        adapter.gravity_tau_scale = np.ones(6)
        adapter.gravity_tau_scale_positive = np.ones(6)
        adapter._apply_gravity_tau_scale(self.ctrl)
        q = self.q.copy()
        q[2] += 0.03
        np.testing.assert_allclose(self.send(), -self.rnea(q), atol=1e-10)
