"""Gripper position, force-grasp, and low-level control mixin."""
from __future__ import annotations

import math
import threading
import time

import numpy as np

from ._locking import _locked
from .gripper_grasp import GripperGraspState

_GRIPPER_GOAL_TOLERANCE_RAD = 0.12
_GRIPPER_FEEDBACK_LOWER_TOLERANCE_RAD = math.radians(1.0)


class _GripperMixin:
    """Gripper targets, torque grasp state machine, and low-level commands."""

    @_locked
    def set_gripper_target(self, position: float) -> None:
        self._begin_gripper_command(allow_endpos=True)
        target = float(position)
        self._gripper_mapping.validate_positions([target])
        self._gripper_grasp_state = None
        # Free MIT mode clears these gains; restore configured position gains.
        self._gripper_group._mit_kp = self._gripper_mit_kp.copy()
        self._gripper_group._mit_kd = self._gripper_mit_kd.copy()
        self._endpos_ctrl.set_gripper_target(target)
        self._gripper_group.send_mit(
            self._gripper_mapping.positions_to_motor([target]),
            kp=getattr(self._gripper_group, "_mit_kp"),
            kd=getattr(self._gripper_group, "_mit_kd"),
        )
        self._gripper_target_position = target

    def wait_gripper_target(self, timeout: float = 3.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.gripper_reached_target():
                return True
            time.sleep(0.02)
        return False

    def set_gripper_position(
        self,
        position: float,
        timeout: float = 3.0,
    ) -> tuple[bool, float]:
        self.set_gripper_target(position)
        reached = self.wait_gripper_target(timeout)
        return reached, self.get_gripper_state()[0]

    def get_gripper_state(self) -> tuple[float, float, float, int]:
        if not self.has_gripper or not self._gripper_name:
            return 0.0, 0.0, 0.0, 0
        state = self._gripper_group._read_feedback()[0]
        return (
            float(self._gripper_mapping.positions_to_ros([state.pos])[0]),
            float(self._gripper_mapping.velocities_to_ros([state.vel])[0]),
            float(self._gripper_mapping.efforts_to_ros([state.torq])[0]),
            int(state.status_code),
        )

    def gripper_reached_target(self) -> bool:
        if self._gripper_target_position is None:
            return True
        pos = self.get_gripper_state()[0]
        return abs(pos - self._gripper_target_position) < _GRIPPER_GOAL_TOLERANCE_RAD

    def _gripper_feedback_target(self, position: float) -> float:
        """Validate feedback and form an in-range hold target near the closed stop."""
        low = self._gripper_mapping.calibrations[0].hard_lower
        if low - _GRIPPER_FEEDBACK_LOWER_TOLERANCE_RAD <= position < low:
            position = low
        self._gripper_mapping.validate_positions([position])
        return position

    @_locked
    def start_gripper_grasp(
        self,
        closing_torque: float = 0.0,
        hold_torque: float = 0.0,
    ) -> None:
        self._begin_gripper_command(allow_endpos=True)
        self._start_gripper_grasp(closing_torque, hold_torque)

    def _start_gripper_grasp(self, closing_torque=0.0, hold_torque=0.0) -> None:
        state = GripperGraspState(self._gripper_grasp_config)
        state.start(
            self.get_gripper_state()[0],
            closing_torque=closing_torque,
            hold_torque=hold_torque,
        )
        self._gripper_grasp_state = state
        self._gripper_target_position = None

    @_locked
    def get_gripper_grasp_status(self) -> tuple[bool, bool, str, float, float, float]:
        state = self._gripper_grasp_state
        position, velocity, torque, _ = self.get_gripper_state()
        if state is None:
            return True, False, "idle", position, velocity, torque
        # Status polling must also advance contact detection. The real-time
        # control callback deliberately skips a cycle when the command lock is
        # busy, so relying on that callback alone can leave a physically
        # closed gripper reported as "closing" until the action times out.
        state.update(
            position=position,
            velocity=velocity,
            torque=torque,
        )
        return (
            state.done,
            state.object_detected,
            state.state,
            position,
            velocity,
            torque,
        )

    @_locked
    def stop_gripper_grasp(self) -> None:
        state = self._gripper_grasp_state
        self._gripper_grasp_state = None
        feedback_error = None
        try:
            position = self.get_gripper_state()[0]
        except Exception as exc:
            if state is None:
                raise
            feedback_error = exc
            position = state.contact_position
        position = self._gripper_feedback_target(position)
        self._endpos_ctrl.set_gripper_target(position)
        self._gripper_target_position = position
        if feedback_error is not None:
            raise RuntimeError("gripper position hold unconfirmed") from feedback_error

    @_locked
    def send_gripper_mit_cmd(
        self,
        pos: float,
        vel: float,
        kp: float,
        kd: float,
        tau: float,
    ) -> None:
        self._begin_gripper_command()
        self._begin_gripper_lowlevel("mit")
        self._gripper_mapping.validate_positions([pos])
        motor_velocity = self._gripper_mapping.velocities_to_motor(
            self._gripper_mapping.clamp_velocities([vel])
        )
        self._gripper_group.send_mit(
            self._gripper_mapping.positions_to_motor([pos]),
            vel=motor_velocity,
            kp=np.array([float(kp)], dtype=np.float64),
            kd=np.array([float(kd)], dtype=np.float64),
            tau=self._gripper_mapping.efforts_to_motor([tau]),
        )
        self._gripper_target_position = None

    @_locked
    def send_gripper_pos_vel_cmd(self, pos: float, vlim: float) -> None:
        self._begin_gripper_command()
        self._begin_gripper_lowlevel("pos_vel")
        self._gripper_mapping.validate_positions([pos])
        ros_vlim = min(
            abs(float(vlim)),
            float(self._gripper_mapping.ros_velocity_limits[0]),
        )
        self._gripper_group.send_pos_vel(
            self._gripper_mapping.positions_to_motor([pos]),
            vlim=np.abs(self._gripper_mapping.velocities_to_motor([ros_vlim])),
        )
        self._gripper_target_position = None

    def _begin_gripper_command(self, *, allow_endpos: bool = False) -> None:
        self._require_motion_available()
        if not self._enabled:
            raise RuntimeError("rejecting gripper command while arm is disabled")
        if self._gravity_comp_active or self.state_machine == "GRAVITY_COMP":
            raise RuntimeError("rejecting gripper command during gravity compensation")
        if (
            self.state_machine == "SAFE_HOMING"
            and threading.get_ident() != self._homing_thread
        ):
            raise RuntimeError("rejecting gripper command during safe home")
        if self.state_machine in ("TRAJ_RUNNING", "SERVO_RUNNING"):
            raise RuntimeError("rejecting gripper command while trajectory is running")
        if not self.has_gripper or not self._gripper_name:
            raise RuntimeError("gripper is not initialized")
        if not allow_endpos and self.control_loop_active:
            self.stop_motion()
            self._robot.stop_control_loop()
            self._endpos_ctrl._running = False
