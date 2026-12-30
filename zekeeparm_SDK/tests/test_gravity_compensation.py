from types import SimpleNamespace
from threading import Event
from time import monotonic, sleep
from unittest.mock import Mock, patch
import unittest

import numpy as np

from zekeeparm_SDK import RebotArm
from zekeeparm_SDK.controllers import GravityCompensation, gravity_compensation as gc


class FakeMotor:
    def __init__(self, pos):
        self.pos = pos
        self.velocity = 0.
        self.torque = 0.
        self.position_step = 0.
        self.status = 0
        self.sequence = 0
        self.commands = []
        self.stale = False
        self.disable_attempts = 0

    def ensure_mode(self, *_):
        pass

    def request_feedback(self):
        self.sequence += 1
        self.pos += self.position_step

    def get_state_snapshot(self):
        state = SimpleNamespace(status_code=self.status, fault_code=0, pos=self.pos,
                                vel=self.velocity, torq=self.torque, t_mos=25., t_rotor=25.)
        return SimpleNamespace(state=state, feedback_sequence=self.sequence,
                               feedback_age_s=.1 if self.stale and self.status else .001)

    def enable(self):
        self.status = 1

    def disable(self):
        self.disable_attempts += 1
        self.status = 0

    def send_mit(self, pos, vel, kp, kd, tau):
        self.commands.append((pos, kp, kd, tau))

    def close(self):
        pass


class GravityCompensationTests(unittest.TestCase):
    def setUp(self):
        self.arm = RebotArm()
        self.drag = GravityCompensation(self.arm)
        self.initial_angles = [-.25, -.013161, -.030327, .032998, .010490, .20]
        self.motors = [FakeMotor(p) for p in [*self.initial_angles, .3]]
        bus = Mock()
        bus.add_damiao_motor.side_effect = self.motors
        self.transport = self.enterContextCompat(patch.object(self.arm, "_make_controller", return_value=bus))
        self.enterContextCompat(patch.object(gc, "Motor", FakeMotor))
        ticks = iter(np.arange(100_000) / 100)
        self.enterContextCompat(patch.object(gc, "monotonic", side_effect=lambda: next(ticks)))
        self.settle_before_return = self.motors[3]
        self.transfer_error = 0.0
        original = self.settle_before_return.send_mit

        def command(pos, vel, kp, kd, tau):
            original(pos, vel, kp, kd, tau)
            if len(self.settle_before_return.commands) == 3:
                self.settle_before_return.pos += self.transfer_error

        self.settle_before_return.send_mit = command

    def enterContextCompat(self, manager):
        value = manager.__enter__()
        self.addCleanup(manager.__exit__, None, None, None)
        return value

    def test_context_ramps_tracks_and_stops(self):
        with self.drag as controller:
            self.assertIs(controller, self.drag)
            self.assertTrue(self.drag.active)
            self.assertEqual([m.commands[0][0] for m in self.motors[:6]],
                             self.initial_angles)
            self.drag.start()
            joint = self.motors[1]
            joint.velocity = -.359
            joint.pos -= np.deg2rad(11)
            end = monotonic() + .4
            while monotonic() < end and abs(joint.commands[-1][0] - joint.pos) > 1e-10:
                sleep(.01)
            self.assertAlmostEqual(joint.commands[-1][0], joint.pos)
            self.assertEqual(joint.commands[-1][1:3], (1.5, 1.0))
            self.assertLess(self.motors[2].commands[-1][-1], -7.)
            self.transport.assert_called_once()
        self.assertFalse(self.drag.active)
        self.assertTrue(self.drag.disable_verified)
        self.assertFalse(self.arm.connected)
        self.assertEqual([m.disable_attempts for m in self.motors], [1] * 6 + [0])
        self.assertFalse(self.motors[-1].commands)
        self.drag.stop()

    def test_startup_motion_aborts_and_disables(self):
        self.transfer_error = .021
        with self.assertRaisesRegex(RuntimeError, "J4 启动位置偏差"):
            self.drag.start()
        self.assertEqual([m.status for m in self.motors], [0] * 7)
        self.assertFalse(self.arm.connected)

    def test_moving_arm_is_rejected_before_enabling(self):
        self.motors[4].position_step = .0004
        with self.assertRaisesRegex(RuntimeError, "启动时关节位置变化.*未使能"):
            self.drag.start()
        self.assertTrue(all(not m.commands and m.disable_attempts == 0 for m in self.motors))
        self.assertFalse(self.arm.connected)

    def test_stale_feedback_aborts_and_disables(self):
        self.drag.start()
        self.motors[2].stale = True
        with self.assertRaisesRegex(RuntimeError, "新鲜反馈"):
            self.drag.wait(timeout=1)
        self.assertEqual([m.status for m in self.motors], [0] * 7)
        self.assertFalse(self.arm.connected)

    def test_gravity_demand_above_old_limits_and_model_effort_limit(self):
        demand = np.array([9.2, 9.76, -9.1, 3.8, -3.7, 3.6])
        with patch.object(self.drag, "_gravity", return_value=demand) as gravity:
            self.drag.start()
            try:
                for motor, torque in zip(self.motors[:6], demand):
                    self.assertAlmostEqual(motor.commands[-1][-1], torque)
                for motor, torque in zip(self.motors[:6], demand):
                    motor.torque = torque
                self.assertFalse(self.drag.wait(timeout=.05))
                self.assertTrue(self.drag.active)
                gravity.return_value = np.array([0., 28., 0., 0., 0., 0.])
                limit = self.drag._model.effortLimit[1]
                end = monotonic() + 4.
                while monotonic() < end and self.motors[1].commands[-1][-1] != limit:
                    sleep(.01)
                self.assertAlmostEqual(self.motors[1].commands[-1][-1], limit)
                self.motors[1].torque = limit + .1
                with self.assertRaisesRegex(RuntimeError, "关节反馈力矩超限"):
                    self.drag.wait(timeout=1.)
                self.assertEqual([m.status for m in self.motors], [0] * 7)
            finally:
                if self.drag.active:
                    self.drag.stop()

    def test_model_limit_still_aborts_and_disables(self):
        self.drag.start()
        self.motors[1].pos = .05  # J2 is reversed and has a model lower limit of zero.
        with self.assertRaisesRegex(RuntimeError, "J2 超出模型关节限位"):
            self.drag.wait(timeout=1)
        self.assertEqual([m.status for m in self.motors], [0] * 7)
        self.assertFalse(self.arm.connected)

    def test_stop_waits_for_retry_and_confirmation(self):
        retry_started = Event()
        finish_retry = Event()
        motor = self.motors[2]
        original_disable = motor.disable

        def disable():
            if not motor.disable_attempts:
                motor.disable_attempts += 1
                return
            retry_started.set()
            if finish_retry.wait(timeout=2.):
                original_disable()

        motor.disable = disable
        self.drag.start()
        self.drag.request_stop()
        try:
            self.assertTrue(retry_started.wait(timeout=1.))
            self.assertFalse(self.drag.wait(timeout=.02))
            self.assertFalse(self.drag.disable_verified)
        finally:
            finish_retry.set()
            self.drag.stop()
        self.assertTrue(self.drag.disable_verified)
        self.assertEqual([m.status for m in self.motors], [0] * 7)

    def test_stop_reports_unconfirmed_disable(self):
        motor = self.motors[2]
        motor.disable = Mock()
        self.drag.start()
        with self.assertRaisesRegex(RuntimeError, "无法确认六轴全部失能"):
            self.drag.stop()
        self.assertFalse(self.drag.disable_verified)
        self.assertEqual(motor.disable.call_count, 3)
        self.assertFalse(self.arm.connected)

    def test_missing_snapshot_interface_stops_before_open(self):
        with patch.object(gc, "Motor", object):
            with self.assertRaisesRegex(RuntimeError, "MotorBridge"):
                self.drag.start()
        self.transport.assert_not_called()


if __name__ == '__main__':
    unittest.main()
