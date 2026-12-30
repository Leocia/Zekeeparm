from contextlib import ExitStack
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from motorbridge import CallError

from zekeeparm_SDK import controllers, trajectory
from zekeeparm_SDK.actuator import RebotArm
from zekeeparm_SDK.trajectory import CLIKParams, IKParams


class EndPoseAPITest(unittest.TestCase):
    def setUp(self):
        self.arm = RebotArm()
        self.motors = []
        for jc in self.arm._all_joints:
            state = SimpleNamespace(pos=0.4, vel=0.0, torq=0.0)
            motor = Mock(get_state_snapshot=Mock(
                return_value=SimpleNamespace(state=state, feedback_age_s=0.0)))
            registers = {25: jc.vel_kp, 26: jc.vel_ki,
                         27: jc.pos_kp, 28: jc.pos_ki}
            motor.get_register_f32.side_effect = (
                lambda rid, timeout_ms=1000, r=registers: r[rid])
            self.motors.append(motor)
        self.bus = Mock()
        self.bus.add_damiao_motor.side_effect = self.motors
        self.controller = controllers.RebotArmEndPose(
            self.arm, gripper_open_position=1.30
        )
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(patch.object(self.arm, "_make_controller", return_value=self.bus))
        stack.enter_context(patch("zekeeparm_SDK.controllers.rebotarm_endpose_controller.time.sleep"))
        self.loop = stack.enter_context(patch.object(self.arm, "start_control_loop"))
        self.home = stack.enter_context(patch.object(self.controller, "safe_home"))

    def test_with_starts_once_holds_feedback_and_disconnects(self):
        with self.controller as controller:
            self.assertIs(controller, self.controller)
            controller.start()
            self.loop.assert_called_once()
            for motor in self.motors:
                motor.enable.assert_called_once()
            self.bus.enable_all.assert_not_called()
            controller._loop_cb(self.arm, 0.01)
            self.motors[0].send_pos_vel.assert_called_once_with(0.4, 0.5)
            self.motors[-1].send_mit.assert_called_once_with(0.4, 0.0, 8.0, 1.0, 0.0)
        self.home.assert_called_once()
        self.bus.close.assert_called_once()

    def test_open_then_close_preserves_gripper_gains(self):
        gripper = self.motors[-1]
        with self.controller as controller:
            for angle in (1.30, 0.0, 1.30, 0.0):
                if angle:
                    controller.open_gripper()
                else:
                    controller.close_gripper()
                controller._loop_cb(self.arm, 0.01)
                self.assertEqual(gripper.send_mit.call_args.args, (angle, 0.0, 8.0, 1.0, 0.0))

    def test_open_without_calibration_releases_and_close_restores_gains(self):
        controller = controllers.RebotArmEndPose(self.arm)
        with patch.object(controller, "safe_home"), controller:
            controller.set_gripper_target(1.30)
            controller.open_gripper()
            controller.open_gripper()
            controller._loop_cb(self.arm, 0.01)
            self.assertEqual(self.motors[-1].send_mit.call_args.args, (1.30, 0.0, 0.0, 0.0, 0.0))
            controller.close_gripper()
            controller._loop_cb(self.arm, 0.01)
            self.assertEqual(self.motors[-1].send_mit.call_args.args, (0.0, 0.0, 8.0, 1.0, 0.0))
            controller.open_gripper()
            controller.set_gripper_target(0.6)
            controller._loop_cb(self.arm, 0.01)
            self.assertEqual(self.motors[-1].send_mit.call_args.args, (0.6, 0.0, 8.0, 1.0, 0.0))

    def test_mode_failure_closes_transport_before_enabling(self):
        self.motors[-1].ensure_mode.side_effect = CallError("mode rejected")
        with self.assertRaisesRegex(RuntimeError, "Failed to set gripper control mode"):
            with self.controller:
                self.fail("The context entered after a failed mode change")
        for motor in self.motors:
            motor.enable.assert_not_called()
        self.loop.assert_not_called()
        self.bus.close.assert_called_once()

    def test_missing_startup_feedback_prevents_enable(self):
        self.motors[0].get_state_snapshot.return_value = None
        with patch("zekeeparm_SDK.controllers.rebotarm_endpose_controller.time.monotonic",
                   side_effect=[0.0, 0.0, 2.0]):
            with self.assertRaisesRegex(RuntimeError, "startup position feedback"):
                self.controller.start()
        for motor in self.motors:
            motor.enable.assert_not_called()
        self.loop.assert_not_called()
        self.bus.close.assert_called_once()

    def test_public_exports_keep_existing_names(self):
        namespace = {}
        exec("from zekeeparm_SDK import *\nfrom zekeeparm_SDK.trajectory import *", namespace)
        self.assertIs(namespace["controllers"], controllers)
        self.assertIs(namespace["trajectory"], trajectory)
        self.assertIs(namespace["CLIKParams"], CLIKParams)
        self.assertIs(CLIKParams, IKParams)
