"""P0 guard tests: grouped enable, estop/loop faults, send validation,
POS_VEL register readback, POS_VEL coordinate mapping, wheel assets.

All offline: the bus is a mock, no serial port is opened.
"""
import time
import unittest
import zipfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import yaml

from motorbridge import CallError

from zekeeparm_SDK import RebotArm
from zekeeparm_SDK.actuator.rebotarm import JointCfg, JointGroup
from zekeeparm_SDK.controllers import RebotArmEndPose
from zekeeparm_SDK.kinematics import compute_fk

ROOT = Path(__file__).resolve().parents[1]


def make_arm(test):
    arm = RebotArm()
    motors = []
    for jc in arm._all_joints:
        motor = Mock()
        state = SimpleNamespace(pos=0.0, vel=0.0, torq=0.0, status_code=0)
        motor.get_state.return_value = state
        motor.get_state_snapshot.return_value = SimpleNamespace(state=state, feedback_age_s=0.0)
        registers = {25: jc.vel_kp, 26: jc.vel_ki,
                     27: jc.pos_kp, 28: jc.pos_ki}
        motor.get_register_f32.side_effect = (
            lambda rid, timeout_ms=1000, r=registers: r[rid])
        motors.append(motor)
    bus = Mock()
    bus.add_damiao_motor.side_effect = list(motors)
    sleep = patch("zekeeparm_SDK.actuator.rebotarm.time.sleep")
    sleep.start()
    test.addCleanup(sleep.stop)
    with patch.object(arm, "_make_controller", return_value=bus):
        arm.connect()
    return arm, motors, bus


class GroupedEnableTest(unittest.TestCase):
    def test_gripper_disable_does_not_disable_arm(self):
        arm, motors, bus = make_arm(self)
        arm.gripper.disable()
        motors[-1].disable.assert_called_once()
        for motor in motors[:6]:
            motor.disable.assert_not_called()
        bus.disable_all.assert_not_called()

    def test_arm_enable_only_enables_six_axes(self):
        arm, motors, bus = make_arm(self)
        arm.arm.enable()
        for motor in motors[:6]:
            motor.enable.assert_called_once()
        motors[-1].enable.assert_not_called()
        bus.enable_all.assert_not_called()

    def test_enable_failure_raises(self):
        arm, motors, _ = make_arm(self)
        motors[2].enable.side_effect = CallError("enable rejected")
        with self.assertRaisesRegex(CallError, "joint3"):
            arm.arm.enable()
        # Remaining motors were still attempted.
        motors[5].enable.assert_called_once()


class SendValidationTest(unittest.TestCase):
    def setUp(self):
        self.arm, self.motors, _ = make_arm(self)

    def test_length_and_finite_checks_send_nothing(self):
        with self.assertRaises(ValueError):
            self.arm.arm.send_pos_vel(np.zeros(5))
        with self.assertRaises(ValueError):
            self.arm.arm.send_mit(np.array([0.0] * 5 + [np.nan]))
        with self.assertRaises(ValueError):
            self.arm.arm.send_vel(np.zeros(7))
        for motor in self.motors:
            motor.send_pos_vel.assert_not_called()
            motor.send_mit.assert_not_called()
            motor.send_vel.assert_not_called()

    def test_gripper_upper_limit_enforced_at_actuator(self):
        with self.assertRaisesRegex(ValueError, "gripper"):
            self.arm.gripper.send_mit(np.array([1.31]))
        with self.assertRaisesRegex(ValueError, "gripper"):
            self.arm.gripper.send_pos_vel(np.array([1.5]))
        with self.assertRaisesRegex(ValueError, "gripper"):
            self.arm.gripper.send_mit(np.array([-1.31]))
        self.motors[-1].send_mit.assert_not_called()
        self.motors[-1].send_pos_vel.assert_not_called()
        self.arm.gripper.send_mit(np.array([1.30]))
        # Grasp driver uses the negative sign convention (-1.30..0).
        self.arm.gripper.send_mit(np.array([-1.30]))
        self.assertEqual(self.motors[-1].send_mit.call_count, 2)

    def test_velocity_caps(self):
        with self.assertRaises(ValueError):
            self.arm.arm.send_pos_vel(np.zeros(6), vlim=np.full(6, 5.0))
        with self.assertRaises(ValueError):
            self.arm.arm.send_vel(np.full(6, 5.0))

    def test_call_errors_are_aggregated_not_swallowed(self):
        self.motors[1].send_pos_vel.side_effect = CallError("bus NAK")
        with self.assertRaisesRegex(CallError, "joint2"):
            self.arm.arm.send_pos_vel(np.zeros(6))
        # Other joints still received their command.
        self.motors[0].send_pos_vel.assert_called_once()
        self.motors[5].send_pos_vel.assert_called_once()


class RegisterReadbackTest(unittest.TestCase):
    def test_mode_pos_vel_writes_and_reads_back_gains(self):
        arm, motors, _ = make_arm(self)
        self.assertTrue(arm.arm.mode_pos_vel())
        self.assertEqual(arm.arm.mode, "pos_vel")
        # J4 (index 3): vel_kp 0.004, pos_kp 54, pos_ki 0 -- as configured.
        writes = {c.args[0]: c.args[1]
                  for c in motors[3].write_register_f32.call_args_list}
        self.assertEqual(writes, {25: 0.004, 26: 0.002, 27: 54.0, 28: 0.0})
        reads = [c.args[0] for c in motors[3].get_register_f32.call_args_list]
        self.assertEqual(reads, [25, 26, 27, 28])

    def test_restore_pos_vel_only_reads_already_matching_gains(self):
        arm, motors, _ = make_arm(self)
        for motor in motors[:6]:
            motor.write_register_f32.side_effect = CallError(
                "register 25 write ack not received within 50ms",
            )

        self.assertTrue(arm.arm.mode_pos_vel(reuse_verified_gains=True))
        self.assertEqual(arm.arm.mode, "pos_vel")
        for motor in motors[:6]:
            self.assertEqual([c.args[0] for c in motor.get_register_f32.call_args_list], [25, 26, 27, 28])
            motor.write_register_f32.assert_not_called()
            motor.ensure_mode.assert_called_once()

    def test_restore_after_missing_write_ack_requires_a_matching_fresh_read(self):
        for readback in ('matching', 'different', 'timeout'):
            with self.subTest(readback=readback):
                arm, motors, _ = make_arm(self)
                motor = motors[0]
                jc = arm.arm._jcfgs[0]
                actual = {
                    'matching': jc.vel_kp,
                    'different': 0.0,
                    'timeout': CallError('register 25 not received'),
                }[readback]
                motor.get_register_f32.side_effect = [
                    0.0, actual, jc.vel_kp, jc.vel_ki, jc.pos_kp, jc.pos_ki,
                ]
                motor.write_register_f32.side_effect = [
                    CallError('register 25 write ack not received within 50ms'), None, None, None,
                ]

                success = arm.arm.mode_pos_vel(reuse_verified_gains=True)

                self.assertEqual(success, readback == 'matching')
                self.assertEqual(motor.ensure_mode.call_count, int(success))
                self.assertEqual(motor.write_register_f32.call_count, 4 if success else 1)

    def test_readback_mismatch_fails_and_keeps_mode(self):
        arm, motors, _ = make_arm(self)
        motors[3].get_register_f32.side_effect = (
            lambda rid, timeout_ms=1000: 0.0008 if rid == 25 else 0.0)
        self.assertFalse(arm.arm.mode_pos_vel(reuse_verified_gains=True))
        self.assertEqual(motors[3].write_register_f32.call_count, 4)
        motors[3].ensure_mode.assert_not_called()
        self.assertEqual(arm.arm.mode, "mit")

    def test_unknown_vendor_does_not_claim_success(self):
        jc = JointCfg(name="joint1", motor_id=1, feedback_id=0x11,
                      model="x", vendor="myactuator")
        group = JointGroup("arm", ["joint1"], [jc],
                           {"joint1": Mock()}, {})
        self.assertFalse(group._write_pv_params(jc))


class EstopAndLoopFaultTest(unittest.TestCase):
    def test_estop_stops_loop_then_disables(self):
        arm, motors, _ = make_arm(self)
        calls = []
        arm.start_control_loop(lambda r, dt: calls.append(1), rate=200.0)
        deadline = time.monotonic() + 2.0
        while not calls and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(calls)
        arm.estop()
        self.assertFalse(arm.control_loop_active)
        self.assertTrue(arm.estopped)
        for motor in motors:
            motor.disable.assert_called()
        count = len(calls)
        time.sleep(0.05)
        self.assertEqual(len(calls), count)

    def test_loop_exception_disables_and_records(self):
        arm, motors, _ = make_arm(self)

        def boom(r, dt):
            raise RuntimeError("feedback lost")

        arm.start_control_loop(boom, rate=200.0)
        deadline = time.monotonic() + 2.0
        while arm.control_loop_active and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertFalse(arm.control_loop_active)
        self.assertIsInstance(arm.control_loop_error, RuntimeError)
        for motor in motors:
            motor.disable.assert_called()

    def test_start_loop_requires_connection_and_positive_rate(self):
        arm = RebotArm()
        with self.assertRaises(RuntimeError):
            arm.start_control_loop(lambda r, dt: None)
        arm, _, _ = make_arm(self)
        with self.assertRaises(ValueError):
            arm.start_control_loop(lambda r, dt: None, rate=0.0)

    def test_disconnect_cleans_up_even_if_disable_fails(self):
        arm, motors, bus = make_arm(self)
        motors[0].disable.side_effect = CallError("disable rejected")
        with self.assertRaisesRegex(CallError, "disable"):
            arm.disconnect()
        self.assertFalse(arm.connected)
        bus.close.assert_called()


class PosVelMappingTest(unittest.TestCase):
    def test_send_signs_with_all_minus_one_directions(self):
        arm, motors, _ = make_arm(self)
        arm.set_joint_mapping([-1.0] * 6)
        q_model = np.array([0.1, 0.7, 0.8, -0.6, 0.2, 0.3])
        arm.arm.send_pos_vel(q_model)
        sent = [m.send_pos_vel.call_args.args[0] for m in motors[:6]]
        np.testing.assert_allclose(sent, -q_model)
        arm.arm.send_mit(q_model, tau=np.ones(6))
        sent_tau = [m.send_mit.call_args.args[4] for m in motors[:6]]
        np.testing.assert_allclose(sent_tau, -np.ones(6))

    def test_feedback_signs_with_mapping(self):
        arm, motors, _ = make_arm(self)
        arm.set_joint_mapping()  # YAML model_direction: all -1
        for motor, p in zip(motors, [0.1, -0.7, -0.8, 0.6, -0.2, -0.3, 0.0]):
            motor.get_state_snapshot.return_value.state = SimpleNamespace(
                pos=p, vel=0.0, torq=0.0, status_code=1)
        pos, _, _ = arm.get_state(request_feedback=False)
        np.testing.assert_allclose(
            pos[:6], [-0.1, 0.7, 0.8, -0.6, 0.2, 0.3])

    def test_double_install_refused(self):
        arm, _, _ = make_arm(self)
        arm.set_joint_mapping()
        with self.assertRaises(RuntimeError):
            arm.set_joint_mapping()

    def test_posvel_move_refused_without_mapping(self):
        arm, _, _ = make_arm(self)
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        ctrl._running = True
        with self.assertRaisesRegex(RuntimeError, "set_joint_mapping"):
            ctrl.move_to_ik(0.3, 0.0, 0.3)
        with self.assertRaisesRegex(RuntimeError, "set_joint_mapping"):
            ctrl.move_to_traj(0.3, 0.0, 0.3)

    def test_posvel_move_with_mapping_sends_motor_signs(self):
        arm, motors, _ = make_arm(self)
        arm.set_joint_mapping([-1.0] * 6)
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        q_model = np.array([0.1, 0.7, 0.8, -0.6, 0.2, 0.3])
        for motor, p in zip(motors, [*(-q_model), 0.0]):
            motor.get_state_snapshot.return_value.state = SimpleNamespace(
                pos=p, vel=0.0, torq=0.0, status_code=1)
        ctrl._running = True
        p, r, _ = compute_fk(ctrl._model, q_model)
        import pinocchio as pin
        self.assertTrue(ctrl.move_to_ik(*p, *pin.rpy.matrixToRpy(r)))
        np.testing.assert_allclose(ctrl._q_target, q_model, atol=1e-4)
        ctrl._loop_cb(arm, 0.01)
        sent = [m.send_pos_vel.call_args.args[0] for m in motors[:6]]
        np.testing.assert_allclose(sent, -q_model, atol=1e-4)


class ConfigAndWheelTest(unittest.TestCase):
    def test_configured_gains_unchanged(self):
        cfg = yaml.safe_load(
            (ROOT / "config/rebotarm_dm.yaml").read_text(encoding="utf-8"))
        joints = {j["name"]: j for j in cfg["joints"]}
        for name in ("joint4", "joint5", "joint6"):
            self.assertEqual(joints[name]["POS_VEL"]["vel_kp"], 0.004)
        self.assertEqual(joints["joint4"]["POS_VEL"]["pos_kp"], 54.0)
        self.assertEqual(joints["joint4"]["POS_VEL"]["pos_ki"], 0.0)
        for name in ("joint5", "joint6"):
            self.assertEqual(joints[name]["POS_VEL"]["pos_kp"], 80.0)
            self.assertEqual(joints[name]["POS_VEL"]["pos_ki"], 1.0)

    def test_pyproject_version_and_motorbridge(self):
        text = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
        self.assertIn('version = "0.1.8"', text)
        self.assertIn('"motorbridge==0.6.1"', text)

    def test_wheel_assets_match_source_config(self):
        wheels = sorted((ROOT / "dist").glob("zekeeparm_sdk-0.1.8-*.whl"))
        if not wheels:
            self.skipTest("0.1.8 wheel not built yet")
        source = yaml.safe_load(
            (ROOT / "config/rebotarm_dm.yaml").read_text(encoding="utf-8"))
        with zipfile.ZipFile(wheels[-1]) as zf:
            names = zf.namelist()
            self.assertIn("zekeeparm_SDK/config/rebotarm_dm.yaml", names)
            self.assertIn("zekeeparm_SDK/urdf/sixaxis.urdf", names)
            bundled = yaml.safe_load(zf.read(
                "zekeeparm_SDK/config/rebotarm_dm.yaml").decode("utf-8"))
        self.assertEqual(bundled["urdf_path"], "urdf/sixaxis.urdf")
        # Everything except urdf_path must be identical: no gain drift.
        source.pop("urdf_path")
        bundled.pop("urdf_path")
        self.assertEqual(bundled, source)


if __name__ == "__main__":
    unittest.main()
