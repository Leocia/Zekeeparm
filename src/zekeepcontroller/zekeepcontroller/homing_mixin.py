"""Safe-home, zero calibration, and low-level single-joint command mixin."""
from __future__ import annotations

import threading
import time

import numpy as np

from ._locking import _locked

_GRIPPER_CLOSED_POSITION = 0.0


class _HomingMixin:
    """Collision-validated safe_home/return_ready, zeroing, and raw joint cmds."""

    def safe_home(self) -> None:
        self._safe_home(close_gripper=True)

    def return_ready(self) -> None:
        if self._ready_pose_positions is None:
            raise RuntimeError("return_ready requires ready_pose.positions configuration")
        self._safe_home(close_gripper=False, positions=self._ready_pose_positions)

    def _safe_home(self, *, close_gripper: bool, positions=None) -> None:
        target_positions = self._safe_home_positions if positions is None else positions
        if target_positions is None:
            raise RuntimeError(
                "safe_home is disabled until a collision-checked pose is configured"
            )
        with self._cmd_lock:
            if positions is not None and self._state_machine != "IDLE":
                raise RuntimeError(
                    f"rejecting return_ready in state {self._state_machine}"
                )
            if self._homing_thread is not None:
                raise RuntimeError("safe_home already running")
            self._home_cancel.clear()
            self._motion_generation += 1
            self.stop_motion()
            self.set_state_machine("IDLE")
            if self._gravity_comp_active:
                if self._arm_control_mode == "mit" and self.control_loop_active:
                    hold_target = (
                        self._gravity_comp_q_last.copy()
                        if self._gravity_comp_q_last is not None
                        else self._arm_group.get_positions(request_feedback=False).copy()
                    )
                    self._arm_group._mit_kp = self._arm_mit_kp.copy()
                    self._arm_group._mit_kd = self._arm_mit_kd.copy()
                    self._endpos_ctrl._q_target[:] = hold_target
                    self._endpos_ctrl._qd_target[:] = 0.0
                    self._endpos_ctrl._running = True
                    self._control_output_enabled = True
                    self._reset_gravity_feedforward_state()
                    self._send_endpos_hold_once()
                    self._robot._ctrl_fn = self._endpos_loop_cb
                    self._gravity_comp_active = False
                    self._gravity_comp_q_last = None
                else:
                    self.stop_gravity_compensation()
            else:
                self.start_endpos_control()
            # Freeze the current pose before potentially slow scene checks.
            self.hold_current_position()
            self.set_state_machine("SAFE_HOMING")
            self._homing_thread = threading.get_ident()
        try:
            if close_gripper and self.has_gripper:
                self.set_gripper_position(_GRIPPER_CLOSED_POSITION)
            self._move_to_safe_home(target_positions)
        except Exception:
            self.stop_and_hold()
            raise
        finally:
            with self._cmd_lock:
                self._homing_thread = None
                self.set_state_machine("IDLE")

    def _move_to_safe_home(self, positions=None) -> None:
        target = np.asarray(
            self._safe_home_positions if positions is None else positions,
            dtype=np.float64,
        )
        self._joint_mapping.validate_positions(target)
        current = self.get_joint_positions(request=True)
        max_error = float(np.max(np.abs(target - current)))
        if self.validate_home_path is None:
            raise RuntimeError("safe_home requires MoveIt path collision validation")
        # Check the full direct joint path, at most 0.01 rad between samples.
        samples = np.linspace(
            current, target, max(2, int(np.ceil(max_error / 0.01)) + 1)
        )
        self.validate_home_path(samples)
        if np.max(np.abs(self.get_joint_positions(request=True) - current)) > 0.01:
            raise RuntimeError("arm moved during safe_home path validation")
        duration = max(1.0, 2.0 * max_error / 0.5)
        steps = max(2, int(duration * 50.0))
        for ratio in np.linspace(0.0, 1.0, steps):
            with self._cmd_lock:
                if self._home_cancel.is_set() or not self._enabled:
                    raise RuntimeError("safe_home interrupted")
                blend = 10.0 * ratio**3 - 15.0 * ratio**4 + 6.0 * ratio**5
                self._endpos_ctrl._q_target[:] = current + (target - current) * blend
                self._endpos_ctrl._qd_target[:] = 0.0
            time.sleep(duration / steps)
        deadline = time.monotonic() + 5.0
        settled = 0
        last_position = None
        last_valid = False
        while time.monotonic() < deadline:
            if self._home_cancel.is_set() or not self._enabled:
                raise RuntimeError("safe_home interrupted")
            position = self.get_joint_positions(request=True)
            velocity = self.get_joint_velocities(request=True)
            valid = np.all(np.isfinite(position)) and np.all(np.isfinite(velocity))
            last_position = position
            last_valid = bool(valid)
            reached = (
                valid
                and np.max(np.abs(position - target)) < 0.01
                and np.max(np.abs(velocity)) < 0.03
            )
            settled = settled + 1 if reached else 0
            if settled >= 3:
                return
            time.sleep(0.02)
        if last_valid and last_position is not None and len(self.joint_names) == len(target):
            joint_errors = last_position - target
            worst_idx = int(np.argmax(np.abs(joint_errors)))
            details = ",".join(
                f"{n}:{float(e):.4f}" for n, e in zip(self.joint_names, joint_errors)
            )
            diag = f"; worst={self.joint_names[worst_idx]} errors=[{details}]"
        else:
            diag = "; errors=unavailable"
        raise RuntimeError(
            f"safe_home target did not settle; motors remain enabled{diag}"
        )

    @_locked
    def set_zero(self, joint_name: str = "", confirm: bool = False) -> bool:
        if not confirm:
            raise ValueError(
                "set_zero clears calibration; pass confirm=True to proceed"
            )
        self._require_motion_available()
        if joint_name and joint_name not in self._robot._motor_map:
            raise KeyError(f"unknown joint: {joint_name}")
        if self._state_machine in ("SERVO_RUNNING", "TRAJ_RUNNING", "GRAVITY_COMP", "SAFE_HOMING"):
            raise RuntimeError(f"rejecting set_zero in state {self._state_machine}")
        self._motion_generation += 1
        self.stop_motion()
        self._control_output_enabled = False
        self._robot.stop_control_loop()
        self._endpos_ctrl._running = False
        try:
            if self._robot.control_loop_active:
                raise RuntimeError("control loop did not stop before set_zero")
            if joint_name:
                self._set_zero_single(joint_name, confirm=True)
            else:
                self._robot.set_zero(confirm=True)
        except Exception as zero_error:
            try:
                self._robot.disable_all()
            except Exception as disable_error:
                if "MOTOR_DISABLE_UNCONFIRMED" not in self._error_codes:
                    self._error_codes.append("MOTOR_DISABLE_UNCONFIRMED")
                raise RuntimeError(f"set_zero failed: {zero_error}; motor disable unconfirmed: {disable_error}") from zero_error
            raise
        finally:
            self._enabled = False
            self.set_state_machine("IDLE")
        return True

    @_locked
    def send_joint_mit_cmd(
        self,
        joint_name: str,
        pos: float,
        vel: float,
        kp: float,
        kd: float,
        tau: float,
    ) -> None:
        if self._hybrid_arm_groups:
            raise RuntimeError(
                "raw arm MIT/POS_VEL commands are disabled during hybrid control"
            )
        if not self._allow_raw_arm_mit:
            raise RuntimeError(
                "raw arm MIT is disabled; use independent gravity compensation"
            )
        index = self._joint_index(joint_name)
        self._begin_lowlevel_streaming("mit")
        q = self.get_joint_positions(request=True)
        target_pos = np.array(q, dtype=np.float64, copy=True)
        target_vel = np.zeros(len(self.joint_names), dtype=np.float64)
        target_tau = np.zeros(len(self.joint_names), dtype=np.float64)
        target_kp = np.array(self._arm_mit_kp, dtype=np.float64, copy=True)
        target_kd = np.array(self._arm_mit_kd, dtype=np.float64, copy=True)
        target_pos[index] = float(pos)
        target_vel[index] = float(vel)
        target_kp[index] = float(kp)
        target_kd[index] = float(kd)
        target_tau[index] = float(tau)
        self._joint_mapping.validate_positions(target_pos)
        target_vel = self._joint_mapping.clamp_velocities(target_vel)
        self._arm_group.send_mit(
            self._joint_mapping.positions_to_motor(target_pos),
            vel=self._joint_mapping.velocities_to_motor(target_vel),
            kp=target_kp,
            kd=target_kd,
            tau=self._joint_mapping.efforts_to_motor(target_tau),
        )
        self.set_state_machine("LOWLEVEL_STREAMING")

    @_locked
    def send_joint_pos_vel_cmd(
        self,
        joint_name: str,
        pos: float,
        vlim: float,
    ) -> None:
        if self._hybrid_arm_groups:
            raise RuntimeError(
                "raw arm MIT/POS_VEL commands are disabled during hybrid control"
            )
        index = self._joint_index(joint_name)
        self._begin_lowlevel_streaming("pos_vel")
        q = self.get_joint_positions(request=True)
        target_pos = np.array(q, dtype=np.float64, copy=True)
        target_vlim = self._joint_mapping.ros_velocity_limits
        target_pos[index] = float(pos)
        target_vlim[index] = min(abs(float(vlim)), target_vlim[index])
        self._joint_mapping.validate_positions(target_pos)
        self._arm_group.send_pos_vel(
            self._joint_mapping.positions_to_motor(target_pos),
            vlim=np.abs(self._joint_mapping.velocities_to_motor(target_vlim)),
        )
        self.set_state_machine("LOWLEVEL_STREAMING")

    def _set_zero_single(self, joint_name: str, confirm: bool = False) -> None:
        if not confirm:
            raise ValueError(
                "set_zero clears calibration; pass confirm=True to proceed"
            )
        self._robot.disable_all()
        time.sleep(0.3)
        motor = self._robot._motor_map[joint_name]
        ctrl = None
        for joint in self._robot._all_joints:
            if joint.name == joint_name:
                ctrl = self._robot._ctrl_map[str(joint.vendor)]
                break
        if ctrl is None:
            raise KeyError(f"unknown joint: {joint_name}")
        disabled = False
        for _ in range(200):
            try:
                motor.request_feedback()
                ctrl.poll_feedback_once()
            except Exception:
                pass
            st = motor.get_state()
            if st is not None and st.status_code == 0:
                disabled = True
                break
            time.sleep(0.05)
        if not disabled:
            raise RuntimeError(
                f"[set_zero] {joint_name}: disabled state not confirmed; aborted, zero not set"
            )
        motor.set_zero_position()
        time.sleep(0.1)
        verified = False
        last_pos = None
        for _ in range(200):
            try:
                motor.request_feedback()
                ctrl.poll_feedback_once()
            except Exception:
                pass
            st = motor.get_state()
            if st is not None:
                last_pos = st.pos
                if abs(st.pos) <= 0.05:
                    verified = True
                    break
            time.sleep(0.05)
        if not verified:
            raise RuntimeError(
                f"[set_zero] {joint_name}: readback pos={last_pos} not within 0.05 rad of zero"
            )
