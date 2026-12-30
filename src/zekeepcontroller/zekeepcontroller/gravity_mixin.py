"""Gravity compensation, gravity feedforward, and MIT integral mixin."""
from __future__ import annotations

import time

import numpy as np

from ._locking import _locked

_MIT_INTEGRAL_SETTLE_S = 0.10
_MIT_INTEGRAL_ERROR_LIMIT_RAD = 0.03
_MIT_INTEGRAL_DEADBAND_RAD = 0.0004
_MIT_INTEGRAL_VELOCITY_LIMIT_RAD_S = 0.03
_MIT_INTEGRAL_FEEDBACK_MAX_AGE_S = 0.10
_MIT_INTEGRAL_BRAKING_LOOKAHEAD_S = 0.10


class _GravityMixin:
    """Gravity compensation loop, feedforward torque, and bounded MIT integral."""

    @_locked
    def start_gravity_compensation(self) -> None:
        self._require_motion_available()
        if not self._gravity_compensation_enabled:
            raise RuntimeError("gravity compensation is disabled for this robot model")
        if not (
            self._motion_authorized or self._gravity_comp_trial_authorized
        ):
            raise RuntimeError("gravity compensation requires authorized motor output")
        if not (
            self._gravity_comp_dynamics_verified
            or self._gravity_comp_trial_authorized
        ):
            raise RuntimeError(
                "gravity compensation requires verified mass, center-of-mass, "
                "and inertia parameters"
            )
        if not self._gravity_comp_dynamics_source:
            raise RuntimeError("gravity compensation requires dynamics provenance")
        self._validate_dynamics_model()
        if self._state_machine in ("TRAJ_RUNNING", "SERVO_RUNNING", "SAFE_HOMING"):
            raise RuntimeError(
                f"rejecting gravity compensation in state {self._state_machine}"
            )
        self.stop_gravity_compensation()
        self.stop_motion()
        current = self.get_joint_positions(request=True).copy()
        try:
            self._robot.stop_control_loop()
            if self._robot.control_loop_active:
                raise RuntimeError("previous control loop did not stop")
            self._endpos_ctrl._running = False
            self._reset_gravity_feedforward_state()

            self._gravity_comp_q_last = current
            self._gravity_comp_transition_q = self._gravity_comp_q_last.copy()
            self._gravity_comp_transition_elapsed = 0.0
            self._gravity_comp_tau_last = np.zeros(len(self.joint_names), dtype=np.float64)
            if self._gravity_stop_assist_enabled:
                self._gravity_stop_assist_positions = self._gravity_comp_q_last[
                    self._gravity_stop_assist_indices
                ].copy()
                self._gravity_stop_assist_active[:] = True
            transitioning = self._gravity_comp_transition_duration > 0.0
            # Reuse MIT hold without briefly releasing the arm before the fade.
            mode_ok = self._enabled and self._arm_group.mode == "mit"
            if not mode_ok:
                self._robot.disable_all()
                time.sleep(0.1)
                mode_ok = self._arm_group.mode_mit(
                    kp=self._arm_mit_kp if transitioning else self._gravity_comp_kp,
                    kd=self._arm_mit_kd if transitioning else self._gravity_comp_kd,
                )
            if not mode_ok:
                self._control_output_enabled = False
                self._robot.stop_control_loop()
                raise RuntimeError("arm did not enter mit mode for gravity compensation")
            if self.has_gripper and not self._gripper_group.mode_mit(
                kp=np.zeros(1, dtype=np.float64),
                kd=np.zeros(1, dtype=np.float64),
            ):
                self._control_output_enabled = False
                self._robot.stop_control_loop()
                raise RuntimeError("gripper did not enter free MIT mode")
            self._robot.enable_all()
            self._enabled = True
            self._gravity_comp_active = True
            arm_rate = float(getattr(self._robot, "_rate", 500.0))
            self._gravity_comp_tick(self._robot, 1.0 / arm_rate)
            self._robot.start_control_loop(self._gravity_comp_tick, rate=arm_rate)
            self.set_state_machine("GRAVITY_COMP")
        except Exception as startup_error:
            self._rollback_control_start(startup_error)
            raise

    @_locked
    def stop_gravity_compensation(self) -> None:
        self._sync_control_loop_fault()
        if not self._gravity_comp_active:
            return
        hold_target = (
            self._gravity_comp_q_last.copy()
            if self._gravity_comp_q_last is not None
            else None
        )
        gravity_tau = (
            self._gravity_comp_tau_last.copy()
            if self._gravity_comp_tau_last is not None
            else None
        )
        handed_off = self._handoff_gravity_to_mit_hold(
            hold_target,
            gravity_tau,
        )
        if not handed_off:
            self._robot.stop_control_loop()
            self._control_output_enabled = False
        self._gravity_comp_active = False
        self._gravity_comp_q_last = None
        self._gravity_comp_tau_last = None
        self._gravity_stop_assist_positions = None
        self._gravity_stop_assist_active[:] = False
        if not handed_off:
            self._reset_gravity_feedforward_state()
            if self._enabled and self._motion_authorized:
                self._start_endpos_hold(target=hold_target)
            else:
                self._robot.disable_all()
                self._enabled = False
        self.set_state_machine("IDLE")

    def _handoff_gravity_to_mit_hold(
        self,
        hold_target: np.ndarray | None,
        gravity_tau: np.ndarray | None,
    ) -> bool:
        """Replace the active gravity callback with MIT hold without disabling."""
        if not (
            self._enabled
            and self._motion_authorized
            and self._arm_control_mode == "mit"
            and not self._hybrid_arm_groups
            and self.control_loop_active
            and hold_target is not None
        ):
            return False

        target = np.asarray(hold_target, dtype=np.float64)
        self._joint_mapping.validate_positions(target)
        self._arm_group._mit_kp = self._arm_mit_kp.copy()
        self._arm_group._mit_kd = self._arm_mit_kd.copy()
        self._reset_mit_integral_state()
        self._endpos_ctrl._q_target[:] = target
        self._endpos_ctrl._qd_target[:] = 0.0
        self._gravity_feedforward_tau_last = (
            np.asarray(gravity_tau, dtype=np.float64).copy()
            if self._gravity_feedforward_enabled and gravity_tau is not None
            else np.zeros(len(self.joint_names), dtype=np.float64)
        )
        self._gravity_feedforward_q_last = target.copy()
        self._gravity_feedforward_faulted = False
        self._control_output_enabled = True

        # Send the first hold command while the gravity callback still owns the
        # active loop. Only after that command succeeds do we transfer ownership.
        self._send_endpos_hold_once()
        self._endpos_ctrl._running = True
        self._robot._ctrl_fn = self._endpos_loop_cb
        return True

    def gravity_compensation_active(self) -> bool:
        return self._gravity_comp_active

    @staticmethod
    def _angles_near_reference(values: np.ndarray, reference: np.ndarray) -> np.ndarray:
        delta = values - reference
        delta = (delta + np.pi) % (2.0 * np.pi) - np.pi
        return reference + delta

    def _read_gravity_comp_positions(
        self,
        *,
        request: bool = False,
        reference: np.ndarray | None = None,
    ) -> np.ndarray:
        motor_q = self._arm_group.get_positions(request_feedback=request)
        q = self._joint_mapping.positions_to_ros(motor_q)
        ref = reference if reference is not None else self._gravity_comp_q_last
        if ref is not None:
            q = self._angles_near_reference(q, ref)
        self._gravity_comp_q_last = np.array(q, dtype=np.float64, copy=True)
        return self._gravity_comp_q_last.copy()

    def _gravity_comp_tick(self, _robot, dt: float) -> None:
        if not self._cmd_lock.acquire(blocking=False):
            return
        try:
            if not self._gravity_comp_active:
                return

            q = self._read_gravity_comp_positions(request=True)
            velocity = self.get_joint_velocities(request=False)
            q_model = self._pad_q_for_model(
                self._gc_model, q, len(self.joint_names)
            )
            tau_requested = self._compute_gravity_torque(q_model)
            tau_requested += self._compute_gravity_stop_assist(q, velocity)
            tau_ros = self._limit_gravity_comp_torque(
                tau_requested,
                dt,
            )
            tau_motor = self._joint_mapping.efforts_to_motor(tau_ros)
            duration = self._gravity_comp_transition_duration
            alpha = (
                min(self._gravity_comp_transition_elapsed / duration, 1.0)
                if duration > 0.0
                else 1.0
            )
            kp = (1.0 - alpha) * self._arm_mit_kp + alpha * self._gravity_comp_kp
            kd = (1.0 - alpha) * self._arm_mit_kd + alpha * self._gravity_comp_kd
            # Keep the initial hold target while stiffness and gravity torque settle.
            command_q = (
                q + (1.0 - alpha) * (self._gravity_comp_transition_q - q)
                if alpha < 1.0
                else q
            )
            motor_q = self._joint_mapping.positions_to_motor(command_q)
            self._gravity_comp_transition_elapsed += max(0.0, float(dt))

            self._arm_group.send_mit(
                motor_q,
                vel=np.zeros(len(self.joint_names), dtype=np.float64),
                kp=kp,
                kd=kd,
                tau=tau_motor,
            )
            if self.has_gripper:
                self._gripper_group.send_mit(
                    np.zeros(1, dtype=np.float64),
                    vel=np.zeros(1, dtype=np.float64),
                    kp=np.zeros(1, dtype=np.float64),
                    kd=np.zeros(1, dtype=np.float64),
                    tau=np.zeros(1, dtype=np.float64),
                )
        except Exception:
            self._control_output_enabled = False
            self._gravity_comp_active = False
            self._enabled = False
            self._robot.disable_all()
            self.set_state_machine("IDLE")
            raise
        finally:
            self._cmd_lock.release()

    def _compute_gravity_stop_assist(
        self,
        q: np.ndarray,
        velocity: np.ndarray,
    ) -> np.ndarray:
        assist = np.zeros(len(self.joint_names), dtype=np.float64)
        if not self._gravity_stop_assist_enabled:
            return assist

        indices = self._gravity_stop_assist_indices
        speeds = np.abs(np.asarray(velocity[indices], dtype=np.float64))
        positions = np.asarray(q[indices], dtype=np.float64)
        if self._gravity_stop_assist_positions is None:
            self._gravity_stop_assist_positions = positions.copy()
            self._gravity_stop_assist_active[:] = True

        released = speeds >= self._gravity_stop_assist_release_velocity
        self._gravity_stop_assist_active[released] = False

        tracking = ~self._gravity_stop_assist_active
        self._gravity_stop_assist_positions[tracking] = positions[tracking]
        engaged = tracking & (
            speeds <= self._gravity_stop_assist_engage_velocity
        )
        self._gravity_stop_assist_active[engaged] = True

        position_error = self._gravity_stop_assist_positions - positions
        joint_assist = np.clip(
            self._gravity_stop_assist_position_gain * position_error,
            -self._gravity_stop_assist_torque_limit,
            self._gravity_stop_assist_torque_limit,
        )
        assist[indices] = np.where(
            self._gravity_stop_assist_active,
            joint_assist,
            0.0,
        )
        return assist

    def _limit_gravity_comp_torque(
        self,
        tau_ros: np.ndarray,
        dt: float,
    ) -> np.ndarray:
        self._gravity_comp_tau_last = self._limit_gravity_torque(
            tau_ros,
            dt,
            self._gravity_comp_tau_last,
        )
        return self._gravity_comp_tau_last.copy()

    def _reset_gravity_feedforward_state(self) -> None:
        self._reset_mit_integral_state()
        self._gravity_feedforward_tau_last = np.zeros(
            len(self.joint_names),
            dtype=np.float64,
        )
        self._gravity_feedforward_q_last = None
        self._gravity_feedforward_faulted = False

    def _read_gravity_feedforward_positions(self) -> np.ndarray:
        q = self.get_joint_positions(request=False)
        reference = self._gravity_feedforward_q_last
        if reference is not None:
            q = self._angles_near_reference(q, reference)
        self._gravity_feedforward_q_last = np.array(q, dtype=np.float64, copy=True)
        return self._gravity_feedforward_q_last.copy()

    def _compute_gravity_feedforward(self, dt: float) -> np.ndarray:
        if not getattr(self, "_gravity_feedforward_enabled", False):
            return np.zeros(len(self.joint_names), dtype=np.float64)
        if getattr(self, "_gravity_feedforward_faulted", False):
            return np.zeros(len(self.joint_names), dtype=np.float64)

        try:
            q = self._read_gravity_feedforward_positions()
            q_model = self._pad_q_for_model(
                self._gc_model,
                q,
                len(self.joint_names),
            )
            tau_ros = self._limit_gravity_torque(
                self._compute_gravity_torque(q_model),
                dt,
                self._gravity_feedforward_tau_last,
            )
            self._gravity_feedforward_tau_last = tau_ros.copy()
            return tau_ros
        except Exception:
            self._gravity_feedforward_faulted = True
            self._gravity_feedforward_tau_last = np.zeros(
                len(self.joint_names),
                dtype=np.float64,
            )
            self._gravity_feedforward_q_last = None
            if "GRAVITY_FEEDFORWARD_FAULT" not in self._error_codes:
                self._error_codes.append("GRAVITY_FEEDFORWARD_FAULT")
            return np.zeros(len(self.joint_names), dtype=np.float64)

    def _compute_gravity_torque(self, q_model: np.ndarray) -> np.ndarray:
        tau_model = self._gc_compute_generalized_gravity(
            self._gc_model,
            q_model,
            self._gc_data,
        )[: len(self.joint_names)]
        tau_model = np.asarray(tau_model, dtype=np.float64)
        scale = np.where(
            tau_model > 0.0,
            self._gravity_comp_tau_scale_positive,
            self._gravity_comp_tau_scale,
        )
        return tau_model * scale

    def _limit_gravity_torque(
        self,
        tau_ros: np.ndarray,
        dt: float,
        previous: np.ndarray | None,
    ) -> np.ndarray:
        tau = np.asarray(tau_ros, dtype=np.float64).reshape(-1)
        if len(tau) != len(self.joint_names):
            raise ValueError(
                f"gravity torque must contain {len(self.joint_names)} values, "
                f"got {len(tau)}"
            )
        if not np.all(np.isfinite(tau)):
            raise ValueError("gravity torque must contain only finite values")

        limit = np.abs(self._gravity_comp_tau_limit)
        tau = np.clip(tau, -limit, limit)

        if previous is not None:
            dt_safe = max(float(dt), 0.0)
            max_delta = np.abs(self._gravity_comp_tau_rate_limit) * dt_safe
            delta = np.clip(tau - previous, -max_delta, max_delta)
            tau = previous + delta
        return np.array(tau, dtype=np.float64, copy=True)

    def _reset_mit_integral_state(self) -> None:
        self._mit_integral_tau = np.zeros_like(self._mit_ki)
        self._mit_integral_target = None
        self._mit_integral_elapsed = 0.0

    def _compute_mit_integral(self, motor_target, motor_velocity, gravity_tau, dt):
        """Correct residual hold error with bounded joint-space torque."""
        if (
            not self.mit_integral_active
            or not 0.0 < dt <= 0.02
            or self._gravity_feedforward_faulted
            or self._state_machine not in ("IDLE", "TRAJ_RUNNING")
        ):
            self._reset_mit_integral_state()
            return self._mit_integral_tau

        if (
            self._mit_integral_target is None
            or not np.array_equal(motor_target, self._mit_integral_target)
            or np.any(abs(motor_velocity) > 1e-6)
        ):
            self._reset_mit_integral_state()
            self._mit_integral_target = motor_target.copy()
            return self._mit_integral_tau
        self._mit_integral_elapsed += dt
        if self._mit_integral_elapsed < _MIT_INTEGRAL_SETTLE_S:
            return self._mit_integral_tau

        try:
            self._robot._poll_state(request_feedback=False)
            samples = [
                self._robot._motor_map[name].get_state_snapshot()
                for name in self.joint_names
            ]
            if any(
                sample is None
                or not 0.0 <= sample.feedback_age_s <= _MIT_INTEGRAL_FEEDBACK_MAX_AGE_S
                or sample.state.fault_code
                or sample.state.status_code != 1
                for sample in samples
            ):
                raise ValueError("invalid MIT position feedback")
            motor_pos = np.array([sample.state.pos for sample in samples])
            motor_vel = np.array([sample.state.vel for sample in samples])
            positions = self._joint_mapping.positions_to_ros(motor_pos)
            self._joint_mapping.validate_positions(positions)
            error = self._joint_mapping.positions_to_ros(motor_target) - positions
            velocity = self._joint_mapping.velocities_to_ros(motor_vel)
            pd_tau = self._joint_mapping.efforts_to_ros(
                self._arm_group._mit_kp * (motor_target - motor_pos)
                + self._arm_group._mit_kd * (motor_velocity - motor_vel)
            )
        except Exception:
            self._reset_mit_integral_state()
            return self._mit_integral_tau

        near = abs(error) <= _MIT_INTEGRAL_ERROR_LIMIT_RAD
        integrate = (
            near
            & (abs(error) > _MIT_INTEGRAL_DEADBAND_RAD)
            & (abs(velocity) <= _MIT_INTEGRAL_VELOCITY_LIMIT_RAD_S)
        )
        delta = np.where(integrate, self._mit_ki * error * dt, 0.0)
        # Shed the stored torque as the joint closes on the target after breakaway.
        braking = (
            (abs(velocity) > _MIT_INTEGRAL_VELOCITY_LIMIT_RAD_S / 2.0)
            & (velocity * self._mit_integral_tau > 0.0)
            & (abs(error) <= abs(velocity) * _MIT_INTEGRAL_BRAKING_LOOKAHEAD_S)
        )
        delta = np.where(braking, -self._mit_integral_tau, delta)
        rate_limit = self._gravity_comp_tau_rate_limit * dt
        delta = np.clip(delta, -rate_limit, rate_limit)
        base_tau = gravity_tau + pd_tau
        # Do not add torque in a direction that would exceed the configured limit.
        upper = np.minimum(
            self._mit_integral_tau_limit,
            np.maximum(0.0, self._gravity_comp_tau_limit - base_tau),
        )
        lower = -np.minimum(
            self._mit_integral_tau_limit,
            np.maximum(0.0, self._gravity_comp_tau_limit + base_tau),
        )
        self._mit_integral_tau = np.clip(
            np.where(near, self._mit_integral_tau + delta, 0.0),
            lower,
            upper,
        )
        return self._mit_integral_tau
