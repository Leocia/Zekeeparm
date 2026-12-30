from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from motorbridge import CallError, MotorState
import numpy as np

from zekeeparm_SDK import RebotArm
from zekeeparm_SDK.dynamics import compute_generalized_gravity
from zekeeparm_SDK.kinematics import compute_fk, load_robot_model


class SDKDeliveryTests(unittest.TestCase):
    @patch("zekeeparm_SDK.actuator.rebotarm.Controller")
    def test_unconfigured_channel_does_not_open_a_bus(self, controller):
        arm = RebotArm()
        with self.assertRaisesRegex(ValueError, "Configure channel"):
            arm.connect()
        controller.assert_not_called()
        controller.from_dm_serial.assert_not_called()
        self.assertFalse(arm.connected)

    def test_default_config_and_model_run_without_a_bus(self):
        arm = RebotArm()
        model = load_robot_model()
        self.assertEqual(arm.arm.joint_names, list(model.names)[1:])
        self.assertEqual(model.nq, 6)
        q = np.zeros(model.nq)
        position, _, transform = compute_fk(model, q)
        self.assertEqual(position.shape, (3,))
        self.assertTrue(np.isfinite(transform).all())
        gravity = compute_generalized_gravity(q=q)
        self.assertEqual(gravity.shape, (6,))
        self.assertTrue(np.isfinite(gravity).all())

    @patch("zekeeparm_SDK.actuator.rebotarm.time.sleep")
    def test_named_feedback_preserves_missing_samples_and_real_zero(self, _sleep):
        arm = RebotArm()
        self.assertFalse(arm.connected)
        with self.assertRaisesRegex(RuntimeError, "Connect the arm"):
            arm.read_joint_states()
        zero = MotorState(can_id=1, arbitration_id=17, status_code=0, pos=0.0,
                          vel=0.0, torq=0.0, t_mos=24.0, t_rotor=25.0)
        motors = [Mock(get_state=Mock(return_value=zero)) for _ in arm.joint_names]
        for motor in motors:
            motor.get_state_snapshot.return_value = SimpleNamespace(state=zero, feedback_age_s=0.0)
        motors[1].get_state.return_value = None
        motors[1].get_state_snapshot.return_value = None
        controller = Mock()
        controller.add_damiao_motor.side_effect = motors
        with patch.object(arm, "_make_controller", return_value=controller):
            arm.connect()
        self.addCleanup(arm.disconnect)
        self.assertTrue(arm.connected)

        states = arm.read_joint_states(refresh=False)
        self.assertEqual(list(states), arm.joint_names)
        self.assertEqual(states["joint1"], zero)
        self.assertIsNone(states["joint2"])
        controller.poll_feedback_once.assert_not_called()
        for motor in motors:
            motor.request_feedback.assert_not_called()

        self.assertEqual(arm.read_joint_states(), states)
        controller.poll_feedback_once.assert_called_once()
        for motor in motors:
            motor.request_feedback.assert_called_once()
        controller.enable_all.assert_not_called()
        controller.disable_all.assert_not_called()

        with self.assertRaisesRegex(RuntimeError, "joint2: no motor feedback"):
            arm.get_state(request_feedback=False)
        motors[1].get_state_snapshot.return_value = SimpleNamespace(state=zero, feedback_age_s=0.0)
        positions, _, _ = arm.get_state(request_feedback=False)
        np.testing.assert_array_equal(positions, np.zeros(arm.num_joints))
        self.assertEqual(controller.poll_feedback_once.call_count, 3)
        arm.disconnect()
        self.assertFalse(arm.connected)

    def test_connect_retries_with_new_transport_after_partial_setup(self):
        arm = RebotArm()
        partial, healthy = Mock(), Mock()
        motor = Mock()
        partial.add_damiao_motor.side_effect = [motor, RuntimeError("registration failed")]
        with patch.object(arm, "_make_controller", side_effect=[partial, healthy]) as make:
            with self.assertRaisesRegex(RuntimeError, "registration failed"):
                arm.connect()
            motor.close.assert_called_once()
            partial.close.assert_called_once()
            self.assertFalse(arm._motor_map)
            arm.connect()
            self.assertEqual(make.call_count, 2)
            self.assertEqual(healthy.add_damiao_motor.call_count, arm.num_joints)
            healthy.enable_all.assert_not_called()

    @patch("zekeeparm_SDK.actuator.rebotarm.time.sleep")
    def test_failed_reconnect_can_retry_and_successful_reconnect_can_disconnect(self, _sleep):
        arm = RebotArm()
        initial, partial, replacement = Mock(), Mock(), Mock()
        partial.add_damiao_motor.side_effect = RuntimeError("registration failed")
        with patch.object(arm, "_make_controller", side_effect=[initial, partial, replacement]) as make:
            arm.connect()
            with self.assertRaisesRegex(RuntimeError, "registration failed"):
                arm.reconnect()
            initial.close.assert_called_once()
            partial.close.assert_called_once()

            arm.reconnect()
            arm.connect()
            self.assertEqual(make.call_count, 3)
            replacement.enable_all.assert_not_called()

            arm.disconnect()
            arm.disconnect()
            replacement.shutdown.assert_called_once()
            replacement.close.assert_called_once()

    @patch("zekeeparm_SDK.actuator.rebotarm.time.sleep")
    def test_disconnect_defers_cleanup_until_the_control_loop_stops(self, _sleep):
        arm = RebotArm()
        controller = Mock()
        with patch.object(arm, "_make_controller", return_value=controller):
            arm.connect()
        thread = Mock()
        thread.is_alive.return_value = True
        arm._ctrl_thread = thread

        with self.assertRaisesRegex(RuntimeError, "control loop is still running"):
            arm.disconnect()
        thread.join.assert_called_once()
        controller.disable_all.assert_not_called()
        controller.close.assert_not_called()

        thread.is_alive.return_value = False
        arm.disconnect()
        controller.close.assert_called_once()

    @patch("zekeeparm_SDK.actuator.rebotarm.time.sleep")
    def test_shutdown_error_is_reported_and_handles_are_closed_after_disable(self, _sleep):
        arm = RebotArm()
        controller = Mock()
        motors = [Mock() for _ in arm.joint_names]
        controller.add_damiao_motor.side_effect = motors
        controller.shutdown.side_effect = CallError("bus shutdown failed")
        with patch.object(arm, "_make_controller", return_value=controller):
            arm.connect()

        with self.assertRaisesRegex(CallError, "bus shutdown failed"):
            arm.disconnect()
        for motor in motors:
            motor.close.assert_called_once()
        arm.disconnect()
        controller.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
