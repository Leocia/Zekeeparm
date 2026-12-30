"""Offline control and recording regressions. All transports are mocked."""
from concurrent.futures import Future, ThreadPoolExecutor
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
import time
from types import MethodType, SimpleNamespace as NS
import unittest
from unittest.mock import Mock, call, patch

import numpy as np
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src" / package) for package in (
    "zekeep_grasp", "zekeep_shadow", "zekeep_llm",
    "zekeepcontroller",
)]

from drivers.robot.grasp_driver import GraspDriver
from zekeep_llm.robot import RobotTools
from zekeepcontroller.hardware_manager import HardwareManager
from zekeepcontroller.ros_actions import ArmActions
from zekeepcontroller.servo_stream import ServoStream

ROS_ARM_JOINTS = tuple(f"joint{i}" for i in range(1, 7))


def snapshot(age=0.01, code=1, position=0.0):
    return NS(feedback_age_s=age,
              state=NS(pos=position, vel=0.0, torq=0.0, status_code=code))


class GraspTests(unittest.TestCase):
    def test_failed_start_rolls_back_only_groups_that_may_have_enabled(self):
        for failure in ("prime", "gripper", "loop"):
            with self.subTest(failure=failure):
                driver = GraspDriver.__new__(GraspDriver)
                driver._controller = NS(_running=False, _arm_control_mode="posvel")
                driver._arm = Mock(control_loop_active=False)
                groups = Mock()
                driver._arm_group = groups.arm
                driver._gripper_group = groups.gripper
                driver._arm_group.mode_pos_vel.return_value = True
                driver._gripper_group.mode_mit.return_value = True
                driver._arm_group.enable.return_value = None
                driver._gripper_group.enable.return_value = None
                driver._gripper_group._mm = {"gripper": Mock()}
                driver._gripper_name = "gripper"
                driver.read_stable_arm_positions = Mock()
                driver._prime_arm_target = Mock()
                driver._prime_gripper_state = Mock()
                if failure == "prime":
                    driver._prime_gripper_state.side_effect = RuntimeError("prime failed")
                elif failure == "gripper":
                    driver._gripper_group.enable.return_value = False
                else:
                    driver._arm.start_control_loop.side_effect = RuntimeError("loop failed")

                with self.assertRaisesRegex(RuntimeError, f"{failure}.*failed"):
                    driver.start()
                self.assertFalse(driver._controller._running)
                driver._arm.stop_control_loop.assert_called_once()
                if failure == "prime":
                    driver._arm_group.enable.assert_not_called()
                    driver._gripper_group.enable.assert_not_called()
                    driver._arm_group.disable.assert_not_called()
                    driver._gripper_group.disable.assert_not_called()
                else:
                    self.assertEqual(groups.mock_calls[-4:], [
                        call.arm.enable(), call.gripper.enable(),
                        call.gripper.disable(), call.arm.disable(),
                    ])
                if failure != "loop":
                    driver._arm.start_control_loop.assert_not_called()

    def test_stale_gripper_feedback_and_cancel_remove_closing_torque(self):
        driver = GraspDriver.__new__(GraspDriver)
        driver._controller = NS(_running=True)
        driver._gripper_motor = Mock()
        driver._gripper_state_max_age_s = 0.2
        driver._state_lock = threading.Lock()
        driver._ensure_running = Mock()
        driver._wait_gripper_state = Mock(return_value=(0.2, 0.0, 0.0))
        driver._close_sign, driver._default_force, driver._tau_max = -1.0, 0.3, 1.5
        driver._kd_close, driver._kp_move, driver._kd_move = 0.5, 5.0, 1.0
        driver._send_gripper_mit = Mock()

        motor = driver._gripper_motor
        for invalid in (None, snapshot(age=1.0), snapshot(code=0),
                        snapshot(position=float("nan"))):
            motor.get_state_snapshot.return_value = invalid
            self.assertIsNone(driver._read_gripper_state_cached())
        motor.get_state_snapshot.return_value = snapshot(position=0.2)
        self.assertEqual(driver._read_gripper_state_cached(), (0.2, 0.0, 0.0))

        def cancel_during_close(*args, **kwargs):
            self.assertEqual(driver._state, driver._STATE_CLOSING)
            motor.get_state_snapshot.return_value = snapshot(age=1.0)
            driver.gripper_tick()
            driver._send_gripper_mit.assert_called_once_with(
                0.2, vel=0.0, kp=0.0, kd=driver._kd_close, tau=0.0)
            raise RuntimeError("grasp cancelled")

        driver._wait_until = cancel_during_close
        with self.assertRaisesRegex(RuntimeError, "grasp cancelled"):
            driver.grasp()
        self.assertEqual(driver._state, driver._STATE_WAIT_HOLD)
        driver.gripper_tick()
        driver._send_gripper_mit.assert_called_with(
            0.0, vel=0.0, kp=0.0, kd=driver._kd_close, tau=0.0)
        motor.get_state_snapshot.return_value = snapshot(position=0.3)
        driver.gripper_tick()
        driver._send_gripper_mit.assert_called_with(
            0.3, vel=0.0, kp=driver._kp_move, kd=driver._kd_move, tau=0.0)
        motor.get_state.assert_not_called()


class LlmTests(unittest.TestCase):
    def robot(self, service, code):
        now = time.monotonic()
        reply = Future()
        robot = NS(
            _triggers={service: Mock(call_async=Mock(return_value=reply))},
            _joint_state_received=now,
            _motor_status={name: (code, now) for name in ROS_ARM_JOINTS},
            _status=NS(enabled=False, control_loop_active=False, error_codes=[], state_machine="IDLE"),
            _delegated_busy=False, cancel_event=None, stop_best_effort=Mock(),
        )
        for name in ("_call_trigger", "_call_service", "_spin_until", "_telemetry_is_fresh",
                     "_require_live_telemetry", "_require_healthy_motors", "_heartbeat_age"):
            setattr(robot, name, MethodType(getattr(RobotTools, name), robot))
        return robot, reply

    @patch("zekeep_llm.robot.rclpy.ok", return_value=True)
    def test_enable_waits_for_enabled_feedback_after_service_accepts(self, _ok):
        robot, reply = self.robot("enable_robot", code=0)

        def accept():
            reply.set_result(NS(success=True, message="enabled"))

        def confirm():
            now = time.monotonic()
            robot._motor_status = {name: (1, now) for name in ROS_ARM_JOINTS}
            robot._status.enabled = robot._status.control_loop_active = True

        callbacks = iter((accept, confirm))
        robot._spin_once = Mock(side_effect=lambda **kwargs: next(callbacks)())
        self.assertEqual(robot._call_trigger("enable_robot"), "enabled")
        self.assertEqual(robot._spin_once.call_count, 2)
        robot.stop_best_effort.assert_not_called()

    @patch("zekeep_llm.robot.rclpy.ok", return_value=True)
    def test_motion_wait_requests_stop_when_one_motor_disables(self, _ok):
        robot, _reply = self.robot("safe_home", code=1)

        def disable_one(**kwargs):
            robot._motor_status["joint3"] = (0, time.monotonic())

        robot._spin_once = Mock(side_effect=disable_one)
        with self.assertRaisesRegex(RuntimeError, "未使能.*joint3"):
            robot._call_trigger("safe_home")
        robot.stop_best_effort.assert_called_once()


class ControllerTests(unittest.TestCase):
    def hardware(self):
        hardware = HardwareManager.__new__(HardwareManager)
        hardware._cmd_lock = threading.RLock()
        hardware._home_cancel = threading.Event()
        hardware._motion_generation = 4
        hardware._error_codes = []
        hardware._state_machine = "LOWLEVEL_STREAMING"
        hardware._enabled = hardware._control_output_enabled = True
        hardware._gravity_comp_active = False
        hardware._robot = NS(control_loop_error=None, control_loop_active=False,
                             stop_control_loop=Mock(), _motor_map={"joint1": Mock()})
        hardware._endpos_ctrl = NS(_running=False, _stop_send=threading.Event())
        hardware.stop_motion = Mock()
        hardware.set_state_machine = Mock()
        return hardware

    def test_invalid_zero_joint_does_not_touch_control(self):
        hardware = self.hardware()
        hardware._require_motion_available = Mock()
        with self.assertRaisesRegex(KeyError, "unknown joint"):
            hardware.set_zero("invalid", confirm=True)
        hardware.stop_motion.assert_not_called()
        hardware._robot.stop_control_loop.assert_not_called()
        hardware.set_state_machine.assert_not_called()
        self.assertEqual(hardware._motion_generation, 4)

    def test_loop_fault_invalidates_motion_even_when_status_is_polled_twice(self):
        hardware = self.hardware()
        hardware._robot.control_loop_error = RuntimeError("feedback lost")
        hardware._endpos_ctrl._running = True
        self.assertFalse(hardware.enabled)
        self.assertFalse(hardware.enabled)
        self.assertFalse(hardware._control_output_enabled)
        self.assertFalse(hardware._endpos_ctrl._running)
        self.assertTrue(hardware._home_cancel.is_set())
        self.assertTrue(hardware._endpos_ctrl._stop_send.is_set())
        self.assertEqual(hardware._motion_generation, 5)
        self.assertIn("CONTROL_LOOP_FAULT", hardware._error_codes)

    def test_stop_in_low_level_mode_requires_running_position_hold(self):
        hardware = self.hardware()
        hardware._start_endpos_loop = Mock()
        with self.assertRaisesRegex(RuntimeError, "control loop is inactive"):
            hardware.stop_and_hold()
        hardware.set_state_machine.assert_not_called()

        def start_hold():
            hardware._robot.control_loop_active = True
            hardware._endpos_ctrl._running = True

        hardware._start_endpos_loop.side_effect = start_hold
        hardware.stop_and_hold()
        hardware.set_state_machine.assert_called_once_with("IDLE")

    def test_servo_stop_reports_unconfirmed_hold_on_lost_feedback(self):
        hardware = self.hardware()
        hardware._state_machine = "SERVO_RUNNING"
        hardware._endpos_ctrl._q_target = np.full(6, 0.1)
        hardware._endpos_ctrl._qd_target = np.full(6, 0.1)
        hardware._reset_mit_integral_state = Mock()
        hardware.get_joint_positions = Mock(side_effect=RuntimeError("stale motor feedback"))
        node = Mock()
        stream = NS(_lock=threading.RLock(), hardware=hardware, node=node, last_command=1.0)
        response = ServoStream.stop(stream, Trigger.Request(), Trigger.Response())
        self.assertFalse(response.success)
        self.assertIn("servo position hold unconfirmed", response.message)
        hardware.set_state_machine.assert_called_once_with("IDLE")
        np.testing.assert_array_equal(hardware._endpos_ctrl._q_target, np.full(6, 0.1))
        np.testing.assert_array_equal(hardware._endpos_ctrl._qd_target, np.zeros(6))
        self.assertIsNone(stream.last_command)
        node.publish_arm_status.assert_called_once_with(read_hardware=False)

    def test_trajectory_honors_tighter_requested_goal_tolerance(self):
        for tolerance, expected in (
            ([], FollowJointTrajectory.Result.SUCCESSFUL),
            ([JointTolerance(name="joint3", position=0.001)],
             FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED),
        ):
            with self.subTest(expected_result=expected):
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = list(ROS_ARM_JOINTS)
                goal.trajectory.points = [JointTrajectoryPoint(positions=[0.0] * 6)]
                goal.goal_tolerance = tolerance
                goal.goal_time_tolerance.nanosec = 50_000_000
                handle = Mock(request=goal, is_cancel_requested=False)
                positions = np.zeros(6)
                positions[2] = 0.004
                hardware = Mock(
                    joint_names=list(ROS_ARM_JOINTS), mit_integral_active=False,
                    trajectory_generation=1, state_machine="TRAJ_RUNNING", control_loop_active=True,
                    get_joint_positions=Mock(return_value=positions),
                    get_joint_velocities=Mock(return_value=np.zeros(6)),
                    begin_trajectory_stream=Mock(return_value=1),
                )
                node = NS(_hardware=hardware, _node=Mock())
                with patch("zekeepcontroller.ros_actions.time") as clock:
                    clock.monotonic.side_effect = (tick / 1000.0 for tick in range(100))
                    result = ArmActions.execute_follow_joint_trajectory(node, handle)
                self.assertEqual(result.error_code, expected, result.error_string)
                if tolerance:
                    handle.abort.assert_called_once()
                    hardware.hold_current_position.assert_called_once()
                else:
                    handle.succeed.assert_called_once()
                    hardware.hold_current_position.assert_not_called()


if __name__ == "__main__":
    unittest.main()
