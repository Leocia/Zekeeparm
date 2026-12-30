"""No motor bus is opened in these checks."""

import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from zekeeparm_SDK import RebotArm
from zekeeparm_SDK.controllers import mit_short_lift as lift, run_mit_short_lift

ROOT = Path(__file__).resolve().parents[2]


class ShortLiftTest(unittest.TestCase):
    def setUp(self):
        self.arm = RebotArm()
        self.bus = Mock()
        self.positions = lift.ref.copy()
        self.fault = 0
        self.now = 0.0
        self.motors = []
        for i in range(7):
            motor = Mock()
            motor.get_register_u32.return_value = 1
            motor.get_register_f32.return_value = 28 if i < 3 else 10

            def send(p, v, kp, kd, tau, index=i):
                self.assertTrue(self.bus.enable_all.called)
                self.positions[index] = p

            motor.send_mit = send
            self.motors.append(motor)
        self.bus.add_damiao_motor.side_effect = self.motors
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.trace = Path(tmp.name) / "trace.csv"

    def read(self):
        active = self.bus.enable_all.called
        return {
            n: SimpleNamespace(
                pos=self.positions[i],
                vel=0.0,
                torq=self.fault if active and i == 2 else 0.0,
                t_mos=23,
                t_rotor=21,
                status_code=int(active),
            )
            for i, n in enumerate(lift.NAMES)
        }

    def sleep(self, seconds):
        self.now += seconds

    def execute(self):
        with (
            patch.object(self.arm, "_make_controller", return_value=self.bus),
            patch.object(self.arm, "read_joint_states", self.read),
            patch.object(lift.time, "monotonic", lambda: self.now),
            patch.object(lift.time, "sleep", self.sleep),
            patch.object(lift, "validate_path"),
        ):
            run_mit_short_lift(self.arm, workspace=ROOT, trace_path=self.trace)

    def test_roundtrip(self):
        self.execute()
        self.bus.enable_all.assert_called_once()
        for motor in self.motors:
            motor.disable.assert_called()
        self.assertFalse(self.arm.connected)
        with self.trace.open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(rows[-1]["phase"], "10.0")
        self.assertTrue(np.allclose(self.positions, lift.ref))
        hold = [r for r in rows if r["stage"] == "hold"]
        self.assertGreater(len(hold), 280)
        for r in hold:
            np.testing.assert_allclose(
                [float(r["ff_joint" + j]) for j in "234"], [-1.68325174, -7.73, -1.58]
            )
        self.assertTrue(all(float(rows[-1]["ff_" + j]) == 0 for j in lift.NAMES))
        with self.assertRaises(FileExistsError):
            self.execute()
        self.bus.enable_all.assert_called_once()

    def test_torque_stop(self):
        self.fault = -9
        with self.assertRaisesRegex(RuntimeError, "torque"):
            self.execute()
        for motor in self.motors:
            motor.disable.assert_called()
        self.assertFalse(self.arm.connected)
        self.assertIn("-9", self.trace.read_text())

    def test_no_enable_outside_pose(self):
        self.positions[2] -= 0.002
        with self.assertRaisesRegex(ValueError, "起点"):
            self.execute()
        self.bus.enable_all.assert_not_called()

    def test_already_enabled_bus_is_left_alone(self):
        states = self.read()
        states["joint3"].status_code = 1
        with (
            patch.object(self, "read", return_value=states),
            self.assertRaisesRegex(RuntimeError, "失能"),
        ):
            self.execute()
        for motor in self.motors:
            motor.disable.assert_not_called()
        self.bus.enable_all.assert_not_called()
        self.bus.close.assert_called_once()
        self.assertFalse(self.arm.connected)

    def test_failed_switch(self):
        self.motors[2].get_register_u32.return_value = 2
        with self.assertRaisesRegex(RuntimeError, "mode"):
            self.execute()
        self.bus.enable_all.assert_not_called()

    def test_trim_and_shoulder_limits(self):
        self.assertEqual(lift.wrist_trim(0.6, 0.01, 0.01), 0.6)
        self.assertAlmostEqual(lift.wrist_trim(0.0, -0.005, 0.02), -0.004)
        delta = np.array([0.0, -0.005839, -0.006973, 0, 0, 0])
        self.assertGreater(
            lift.shoulder(-0.019, -0.017, -0.0305, lift.ref, delta, 0.005), -0.017
        )
        self.assertAlmostEqual(
            lift.shoulder(-0.019, -0.017, -0.037, lift.ref, delta, 0.005), -0.01705
        )
