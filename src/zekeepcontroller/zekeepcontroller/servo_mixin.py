"""Servo streaming mixin extracted from HardwareManager."""
from __future__ import annotations

import math
import time

import numpy as np

from ._locking import _locked

_GRIPPER_GOAL_TOLERANCE_RAD = 0.12


class _ServoMixin:
    """Real-time joint/gripper servo stream lifecycle and target updates."""

    @_locked
    def begin_servo_stream(self, *, with_gripper=False, gripper_grasp=False) -> None:
        self._require_idle("servo stream")
        if gripper_grasp and not with_gripper:
            raise ValueError("gripper grasp servo requires gripper ownership")
        if with_gripper and not self.has_gripper:
            raise RuntimeError("gripper is not initialized")
        self.start_endpos_control()
        holding = (
            gripper_grasp
            and self._gripper_grasp_state is not None
            and self._gripper_grasp_state.state == "holding"
        )
        if with_gripper and not holding:
            self.stop_gripper_grasp()
        self._servo_gripper_grasp = gripper_grasp
        self._servo_gripper_goal = self.gripper_close_position if holding else None
        self._servo_gripper_deadline = None
        self._servo_gripper_active = with_gripper
        self._servo_gripper_time = time.monotonic()
        self.set_state_machine("SERVO_RUNNING")

    @_locked
    def set_servo_target(self, positions, velocities, *, gripper_position=None) -> None:
        self._sync_control_loop_fault()
        if self._state_machine != "SERVO_RUNNING" or not self._enabled or not self.control_loop_active:
            raise RuntimeError("servo command received while servo stream is inactive")
        target = np.asarray(positions, dtype=np.float64).reshape(-1)
        velocity = np.asarray(velocities, dtype=np.float64).reshape(-1)
        if target.size != len(self.joint_names) or velocity.size != len(self.joint_names):
            raise ValueError("servo command must contain all arm joints")
        if not np.all(np.isfinite(target)) or not np.all(np.isfinite(velocity)):
            raise ValueError("servo command contains non-finite values")
        self._joint_mapping.validate_positions(target)
        limited_velocity = self._joint_mapping.clamp_velocities(velocity)
        grasp_mode = getattr(self, "_servo_gripper_grasp", False)
        if gripper_position is not None:
            if not self.has_gripper:
                raise RuntimeError("gripper is not initialized")
            gripper_position = float(gripper_position)
            low, high = sorted((self.gripper_close_position, self.gripper_open_position))
            if not np.isfinite(gripper_position) or not low <= gripper_position <= high:
                raise ValueError("servo gripper target outside configured open/close limits")
            self._gripper_mapping.validate_positions([gripper_position])
            if grasp_mode and not any(
                math.isclose(gripper_position, endpoint, rel_tol=0, abs_tol=1e-9)
                for endpoint in (self.gripper_close_position, self.gripper_open_position)
            ):
                raise ValueError("gripper grasp servo accepts only calibrated open/close endpoints")
        if grasp_mode:
            if self._update_servo_gripper_grasp(gripper_position):
                # Match joystick demonstrations: hold the arm until the gripper transition finishes.
                self._endpos_ctrl._qd_target[:] = 0.0
                return
        elif gripper_position is not None:
            now = time.monotonic()
            dt = min(max(0.0, now - self._servo_gripper_time), 0.2)
            step = float(self._gripper_mapping.ros_velocity_limits[0]) * dt
            previous = (
                self._endpos_ctrl._gripper_target
                if self._servo_gripper_active
                else self.get_gripper_state()[0]
            )
            previous = self._gripper_feedback_target(previous)
            gripper_position = float(np.clip(gripper_position, previous - step, previous + step))
            self._gripper_grasp_state = None
            self._endpos_ctrl.set_gripper_target(gripper_position)
            self._gripper_target_position = gripper_position
            self._servo_gripper_active = True
            self._servo_gripper_time = now
        self._endpos_ctrl._q_target[:] = target
        self._endpos_ctrl._qd_target[:] = limited_velocity

    def _update_servo_gripper_grasp(self, requested) -> bool:
        """Advance the owned gripper state; return whether the arm must wait."""
        now = time.monotonic()
        position = self._gripper_feedback_target(self.get_gripper_state()[0])
        if requested is not None and requested != self._servo_gripper_goal:
            if math.isclose(requested, self.gripper_close_position, rel_tol=0, abs_tol=1e-9):
                self._start_gripper_grasp()
                requested = self.gripper_close_position
            else:
                self.stop_gripper_grasp()
                requested = self.gripper_open_position
            self._servo_gripper_goal = requested
            self._servo_gripper_deadline = now + self.gripper_grasp_timeout
        if self._servo_gripper_goal is None:
            return False
        if self._servo_gripper_goal == self.gripper_close_position:
            # Keep a validated hold fallback current while torque control owns the output.
            self._endpos_ctrl.set_gripper_target(position)
            done, _, state, *_ = self.get_gripper_grasp_status()
            grasp = self._gripper_grasp_state
            if (
                state == "empty"
                and abs(grasp.start_position - self.gripper_close_position)
                > self._gripper_grasp_config.hard_stop_margin_rad
            ):
                raise RuntimeError("servo gripper empty grasp; holding arm")
            busy = not done
        else:
            dt = min(max(0.0, now - self._servo_gripper_time), 0.2)
            step = float(self._gripper_mapping.ros_velocity_limits[0]) * dt
            previous = self._gripper_feedback_target(self._endpos_ctrl._gripper_target)
            target = float(np.clip(self.gripper_open_position, previous - step, previous + step))
            self._endpos_ctrl.set_gripper_target(target)
            self._gripper_target_position = target
            busy = abs(position - self.gripper_open_position) >= _GRIPPER_GOAL_TOLERANCE_RAD
        self._servo_gripper_time = now
        if busy and self._servo_gripper_deadline is not None and now >= self._servo_gripper_deadline:
            raise RuntimeError("servo gripper transition timed out; holding arm")
        if not busy:
            self._servo_gripper_deadline = None
        return busy

    @_locked
    def stop_servo_stream(self) -> None:
        self._sync_control_loop_fault()
        if "CONTROL_LOOP_FAULT" in self._error_codes:
            raise RuntimeError("motor control fault; servo hold unconfirmed")
        if self._state_machine != "SERVO_RUNNING":
            return
        self._reset_mit_integral_state()
        feedback_error = None
        try:
            hold = self.get_joint_positions(request=True)
            self._joint_mapping.validate_positions(hold)
            self._endpos_ctrl._q_target[:] = hold
        except Exception as exc:
            feedback_error = exc  # Keep the last accepted position as fallback.
        self._endpos_ctrl._qd_target[:] = 0.0
        if getattr(self, "_servo_gripper_active", False):
            try:
                holding = (
                    getattr(self, "_servo_gripper_grasp", False)
                    and self._gripper_grasp_state is not None
                    and self._gripper_grasp_state.state == "holding"
                )
                if not holding:
                    self.stop_gripper_grasp()
            except Exception as exc:
                feedback_error = feedback_error or exc
            self._servo_gripper_active = False
        self._servo_gripper_grasp = False
        self._servo_gripper_goal = self._servo_gripper_deadline = None
        self.set_state_machine("IDLE")
        if feedback_error is not None:
            raise RuntimeError("servo position hold unconfirmed") from feedback_error
