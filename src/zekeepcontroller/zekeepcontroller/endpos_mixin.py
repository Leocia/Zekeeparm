"""End-position real-time hold loop and mode configuration mixin."""
from __future__ import annotations

import numpy as np

from ._locking import _locked


class _EndposLoopMixin:
    """Manages endpos group mode setup and the periodic hold/send callback."""

    def _start_endpos_hold(self, target: np.ndarray | None = None) -> None:
        if self.control_loop_active:
            return
        self._start_endpos_loop(target, reuse_verified_gains=True)

    def _start_endpos_loop(
        self, target: np.ndarray | None = None, *, reuse_verified_gains: bool = False,
    ) -> None:
        self._validate_startup_feedback()
        try:
            needs_enable = self._configure_groups_for_endpos(reuse_verified_gains=reuse_verified_gains)
            if needs_enable:
                self._validate_startup_feedback()
            self._reset_gravity_feedforward_state()
            if target is None:
                target = self.get_joint_positions(request=False)
            self._joint_mapping.validate_positions(target)
            self._endpos_ctrl._q_target[:] = target
            self._endpos_ctrl._qd_target[:] = 0.0
            if self.has_gripper:
                self._gripper_group._mit_kp = self._gripper_mit_kp.copy()
                self._gripper_group._mit_kd = self._gripper_mit_kd.copy()
                self.stop_gripper_grasp()
            if needs_enable:
                groups = self._hybrid_arm_groups.values() if self._hybrid_arm_groups else (self._arm_group,)
                for group in groups:
                    group.enable()
            self._control_output_enabled = True
            self._send_endpos_hold_once()
            if self.has_gripper:
                if needs_enable:
                    self._gripper_group.enable()
                self._send_gripper_hold_once()
            self._robot.start_control_loop(self._endpos_loop_cb)
            self._endpos_ctrl._running = True
            self._enabled = True
        except Exception as startup_error:
            self._rollback_control_start(startup_error)
            raise

    def _rollback_control_start(self, startup_error) -> None:
        self._control_output_enabled = False
        self._endpos_ctrl._running = False
        self._enabled = False
        self._gravity_comp_active = False
        self._motion_generation += 1
        self._home_cancel.set()
        if "ENABLE_FAILED" not in self._error_codes:
            self._error_codes.append("ENABLE_FAILED")
        try:
            self._robot.stop_control_loop()
            self._robot.disable_all()
        except Exception as rollback_error:
            if "MOTOR_DISABLE_UNCONFIRMED" not in self._error_codes:
                self._error_codes.append("MOTOR_DISABLE_UNCONFIRMED")
            raise RuntimeError(f"control startup failed: {startup_error}; motor disable unconfirmed: {rollback_error}") from startup_error
        self.set_state_machine("IDLE")

    def _configure_groups_for_endpos(self, *, reuse_verified_gains: bool = False) -> bool:
        if self._robot.control_loop_active:
            self._robot.stop_control_loop()
            if self._robot.control_loop_active:
                raise RuntimeError("previous control loop did not stop")
        if self._endpos_modes_ready():
            return False
        if self._hybrid_arm_groups:
            # Configure every motor independently: JointGroup mode setters are
            # deliberately group-wide, so the normal arm group cannot be used.
            motor_vlim = np.abs(
                self._joint_mapping.velocities_to_motor(self._arm_pos_vel_vlim)
            )
            for index, name in enumerate(self.joint_names):
                group = self._hybrid_arm_groups[name]
                if self._gravity_feedforward_mask[index]:
                    ok = group.mode_mit(
                        kp=np.array([self._arm_mit_kp[index]]),
                        kd=np.array([self._arm_mit_kd[index]]),
                    )
                else:
                    ok = group.mode_pos_vel(
                        vlim=np.array([motor_vlim[index]]), reuse_verified_gains=reuse_verified_gains,
                    )
                if not ok:
                    mode = "mit" if self._gravity_feedforward_mask[index] else "pos_vel"
                    raise RuntimeError(f"{name} did not enter {mode} mode")
        else:
            if self._arm_control_mode == "mit":
                ok = self._arm_group.mode_mit(
                    kp=self._arm_mit_kp,
                    kd=self._arm_mit_kd,
                )
            else:
                motor_vlim = np.abs(
                    self._joint_mapping.velocities_to_motor(self._arm_pos_vel_vlim)
                )
                ok = self._arm_group.mode_pos_vel(
                    vlim=motor_vlim, reuse_verified_gains=reuse_verified_gains,
                )
            if not ok:
                mode = "mit" if self._arm_control_mode == "mit" else "pos_vel"
                raise RuntimeError(f"arm did not enter {mode} mode")
        if self.has_gripper:
            if not self._gripper_group.mode_mit(kp=self._gripper_mit_kp, kd=self._gripper_mit_kd):
                raise RuntimeError("gripper did not enter mit mode")
        return True

    def _endpos_modes_ready(self) -> bool:
        if not self._enabled or self._robot.control_loop_error is not None:
            return False
        if self._hybrid_arm_groups:
            for index, name in enumerate(self.joint_names):
                expected = "mit" if self._gravity_feedforward_mask[index] else "pos_vel"
                if self._hybrid_arm_groups[name].mode != expected:
                    return False
        else:
            expected = "mit" if self._arm_control_mode == "mit" else "pos_vel"
            if self._arm_group.mode != expected:
                return False
        return not self.has_gripper or self._gripper_group.mode == "mit"

    @_locked
    def stop_motion(self) -> None:
        self._endpos_ctrl._stop_send.set()
        if self._endpos_ctrl._send_thread is not None:
            self._endpos_ctrl._send_thread.join(timeout=5.0)
            if self._endpos_ctrl._send_thread.is_alive():
                raise RuntimeError("trajectory sender did not stop")
        self._endpos_ctrl._moving = False
        self._endpos_ctrl._stop_send.clear()

    def motion_active(self) -> bool:
        return bool(self._endpos_ctrl._moving)

    def _endpos_loop_cb(self, robot, dt: float) -> None:
        del robot
        if not self._cmd_lock.acquire(blocking=False):
            return
        try:
            if not self._control_output_enabled:
                return
            self._send_endpos_hold_once(dt)
            if self.has_gripper:
                if self._gripper_grasp_state is None:
                    self._send_gripper_hold_once()
                else:
                    self._send_gripper_grasp_once()
        finally:
            self._cmd_lock.release()

    def _send_gripper_hold_once(self) -> None:
        motor_target = self._gripper_mapping.positions_to_motor(
            [self._endpos_ctrl._gripper_target]
        )
        self._gripper_group.send_mit(
            motor_target,
            kp=getattr(self._gripper_group, "_mit_kp"),
            kd=getattr(self._gripper_group, "_mit_kd"),
        )

    def _send_gripper_grasp_once(self) -> None:
        position, velocity, torque, _ = self.get_gripper_state()
        command = self._gripper_grasp_state.update(
            position=position,
            velocity=velocity,
            torque=torque,
        )
        self._gripper_group.send_mit(
            self._gripper_mapping.positions_to_motor([command.position]),
            vel=self._gripper_mapping.velocities_to_motor([command.velocity]),
            kp=np.array([command.kp], dtype=np.float64),
            kd=np.array([command.kd], dtype=np.float64),
            tau=self._gripper_mapping.efforts_to_motor([command.torque]),
        )

    def _send_endpos_hold_once(self, dt: float = 0.0) -> None:
        motor_target = self._joint_mapping.positions_to_motor(
            self._endpos_ctrl._q_target
        )
        ros_velocity = self._joint_mapping.clamp_velocities(
            self._endpos_ctrl._qd_target
        )
        motor_velocity = self._joint_mapping.velocities_to_motor(ros_velocity)
        if self._hybrid_arm_groups:
            tau_ros = np.asarray(self._compute_gravity_feedforward(dt), dtype=np.float64)
            tau_ros = np.where(self._gravity_feedforward_mask, tau_ros, 0.0)
            motor_tau = self._joint_mapping.efforts_to_motor(tau_ros)
            motor_vlim = np.minimum(
                np.abs(
                    self._joint_mapping.velocities_to_motor(self._arm_pos_vel_vlim)
                ),
                self._joint_mapping.motor_velocity_limits,
            )
            for index, name in enumerate(self.joint_names):
                group = self._hybrid_arm_groups[name]
                if self._gravity_feedforward_mask[index]:
                    group.send_mit(
                        np.array([motor_target[index]]),
                        vel=np.array([motor_velocity[index]]),
                        kp=np.array([self._arm_mit_kp[index]]),
                        kd=np.array([self._arm_mit_kd[index]]),
                        tau=np.array([motor_tau[index]]),
                    )
                else:
                    group.send_pos_vel(
                        np.array([motor_target[index]]),
                        vlim=np.array([motor_vlim[index]]),
                    )
        elif self._arm_control_mode == "mit":
            tau_ros = self._compute_gravity_feedforward(dt)
            tau_ros = tau_ros + self._compute_mit_integral(
                motor_target,
                motor_velocity,
                tau_ros,
                dt,
            )
            self._arm_group.send_mit(
                motor_target,
                vel=motor_velocity,
                kp=getattr(self._arm_group, "_mit_kp"),
                kd=getattr(self._arm_group, "_mit_kd"),
                tau=self._joint_mapping.efforts_to_motor(tau_ros),
            )
        else:
            motor_vlim = np.minimum(
                np.abs(
                    self._joint_mapping.velocities_to_motor(self._arm_pos_vel_vlim)
                ),
                self._joint_mapping.motor_velocity_limits,
            )
            self._arm_group.send_pos_vel(
                motor_target,
                vlim=motor_vlim,
            )
