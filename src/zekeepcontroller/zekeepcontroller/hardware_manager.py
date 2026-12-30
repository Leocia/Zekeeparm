from __future__ import annotations

import functools
import math
import threading
import time

import numpy as np

from ._locking import _locked
from .endpos_mixin import _EndposLoopMixin
from .gravity_mixin import _GravityMixin
from .gripper_mixin import _GripperMixin
from .hardware_config import resolve_hardware_config
from .homing_mixin import _HomingMixin
from .dynamics_validation import validate_dynamics_model
from .gripper_grasp import GripperGraspConfig, GripperGraspState
from .joint_mapping import joint_mapping_from_config
from .servo_mixin import _ServoMixin

_GRIPPER_GOAL_TOLERANCE_RAD = 0.12
_GRIPPER_CLOSED_POSITION = 0.0
_GRIPPER_FEEDBACK_LOWER_TOLERANCE_RAD = math.radians(1.0)
_MIT_INTEGRAL_SETTLE_S = 0.10
_MIT_INTEGRAL_ERROR_LIMIT_RAD = 0.03
_MIT_INTEGRAL_DEADBAND_RAD = 0.0004
_MIT_INTEGRAL_VELOCITY_LIMIT_RAD_S = 0.03
_MIT_INTEGRAL_FEEDBACK_MAX_AGE_S = 0.10
_MIT_INTEGRAL_BRAKING_LOOKAHEAD_S = 0.10


def _load_gripper_grasp_profile(hardware_data):
    gripper = hardware_data.get("gripper", {}) or {}
    limits = gripper.get("position_limits", {}) or {}
    open_position = float(limits.get("open", 0.0))
    close_position = float(limits.get("close", 0.0))
    max_width = float(gripper.get("max_width_m", 0.0))
    grasp = gripper.get("grasp", {}) or {}
    config = GripperGraspConfig(
        open_position=open_position,
        close_position=close_position,
        closing_torque=float(grasp.get("closing_torque", 1.0)),
        hold_torque=float(grasp.get("hold_torque", 0.30)),
        max_torque=float(grasp.get("max_torque", 1.5)),
        stall_velocity_rad_s=float(grasp.get("stall_velocity_rad_s", 0.05)),
        contact_torque=float(grasp.get("contact_torque", 0.10)),
        minimum_motion_rad=float(grasp.get("minimum_motion_rad", 0.30)),
        hard_stop_margin_rad=float(grasp.get("hard_stop_margin_rad", 0.05)),
        kp_move=float(grasp.get("kp_move", 5.0)),
        kd_move=float(grasp.get("kd_move", 1.0)),
        kd_close=float(grasp.get("kd_close", 0.5)),
    )
    timeout = float(grasp.get("timeout_s", 5.0))
    if not math.isfinite(timeout) or timeout <= 0.0:
        raise ValueError("gripper grasp timeout_s must be finite and positive")
    if not all(
        math.isfinite(value)
        for value in (open_position, close_position, max_width)
    ):
        raise ValueError("gripper positions and max_width_m must be finite")
    if max_width < 0.0:
        raise ValueError("gripper max_width_m must be nonnegative")
    return open_position, close_position, max_width, config, timeout


def _load_configured_dynamics_model(load_robot_model, hardware_data):
    urdf_path = str(hardware_data.get("urdf_path", "")).strip()
    if not urdf_path:
        raise ValueError("hardware config must define urdf_path for dynamics")
    return load_robot_model(urdf_path)


class HardwareManager(
    _ServoMixin, _GravityMixin, _GripperMixin, _HomingMixin, _EndposLoopMixin
):
    """ROS-facing adapter for the new grouped Zekeep SDK."""

    def _validate_dynamics_model(self) -> None:
        validate_dynamics_model(self._gc_model, self.joint_names)

    def __init__(
        self,
        hardware_config: str | None = None,
        model: str = "",
        channel: str = "",
        auto_enable: bool = False,
        motion_authorized: bool = True,
        gravity_compensation_supervised_trial_authorized: bool = False,
    ) -> None:
        self._cmd_lock = threading.RLock()
        hardware_config_path, hardware_data = resolve_hardware_config(
            hardware_config,
            model,
            channel,
        )

        from zekeeparm_SDK.actuator import RebotArm
        from zekeeparm_SDK.controllers import RebotArmEndPose
        from zekeeparm_SDK.dynamics import compute_generalized_gravity
        from zekeeparm_SDK.kinematics import (
            compute_fk,
            load_robot_model,
            pad_q_for_model,
            pos_rot_to_se3,
            solve_ik,
        )

        self._compute_fk = compute_fk
        self._pad_q_for_model = pad_q_for_model
        self._pos_rot_to_se3 = pos_rot_to_se3
        self._solve_ik = solve_ik

        runtime_config = hardware_data["_runtime"]
        control_runtime = runtime_config["control"]
        self._arm_control_mode = control_runtime["arm_control_mode"]
        self._gravity_feedforward_enabled = bool(
            control_runtime.get("gravity_feedforward_enabled", False)
        )
        self._gravity_feedforward_joints = list(
            control_runtime.get("gravity_feedforward_joints", [])
        )
        # Shipped hardware config defaults to false; a true here means an
        # explicit per-launch grant (motion_authorized:=true) or a config
        # someone deliberately edited. Either way it is never implicit.
        self._motion_authorized = bool(motion_authorized) or bool(
            (hardware_data.get("control", {}) or {}).get("motion_authorized", True)
        )
        self._auto_enable = bool(auto_enable)
        self._allow_raw_arm_mit = bool(
            (hardware_data.get("control", {}) or {}).get(
                "allow_raw_arm_mit", False
            )
        )
        _gravity_config = hardware_data.get("gravity_compensation", {}) or {}
        self._gravity_comp_trial_authorized = bool(
            gravity_compensation_supervised_trial_authorized
        ) or bool(_gravity_config.get("supervised_trial_authorized", False))
        self._gravity_comp_dynamics_verified = bool(
            _gravity_config.get("dynamics_verified", False)
        )
        if (
            self._gravity_feedforward_enabled
            and not self._motion_authorized
            and not (
                self._gravity_comp_dynamics_verified
                or self._gravity_comp_trial_authorized
            )
        ):
            # Locked startup must still come up for status/preview: with no
            # motion grant and no supervised-trial grant, feedforward stays
            # off instead of aborting the driver. Authorizing motion without
            # the trial grant still fails loudly below, as before.
            self._gravity_feedforward_enabled = False
        (
            self.gripper_open_position,
            self.gripper_close_position,
            self.gripper_max_width,
            self._gripper_grasp_config,
            self.gripper_grasp_timeout,
        ) = _load_gripper_grasp_profile(hardware_data)
        self._gripper_grasp_state: GripperGraspState | None = None
        self._servo_gripper_grasp = False
        self._servo_gripper_goal = None
        self._servo_gripper_deadline = None

        self._robot = RebotArm(hw_yaml=str(hardware_config_path))
        self._arm_group = self._robot.groups.get("arm")
        if self._arm_group is None:
            raise ValueError("hardware config must define groups.arm")
        self._gravity_feedforward_mask = np.asarray(
            control_runtime.get(
                "gravity_feedforward_mask",
                [
                    name in self._gravity_feedforward_joints
                    for name in self._arm_group.joint_names
                ],
            ),
            dtype=bool,
        )
        if self._gravity_feedforward_mask.shape != (len(self._arm_group.joint_names),):
            raise ValueError("gravity feedforward mask does not match arm joints")
        self._gripper_group = self._robot.groups.get("gripper")
        if self._gripper_group is not None:
            self._gripper_mit_kp = self._gripper_group._mit_kp.copy()
            self._gripper_mit_kd = self._gripper_group._mit_kd.copy()
        self._joint_mapping = joint_mapping_from_config(
            hardware_data,
            self._arm_group.joint_names,
        )
        self._robot_get_state = self._robot.get_state
        self._robot.get_state = self._get_arm_state
        # ROS supplies model-space angles already; SDK MIT IK must not reverse them again.
        self._robot._rebot_joint_mapping_installed = True
        self._arm_mit_kp = np.array(control_runtime["mit_kp"], dtype=np.float64)
        self._arm_mit_kd = np.array(control_runtime["mit_kd"], dtype=np.float64)
        self._mit_ki = np.array(control_runtime["mit_ki"], dtype=np.float64)
        self._mit_integral_tau_limit = np.array(
            control_runtime["mit_integral_tau_limit"], dtype=np.float64,
        )
        self._reset_mit_integral_state()
        configured_vlim = control_runtime.get("pos_vel_vlim")
        self._arm_pos_vel_vlim = np.array(
            configured_vlim
            if configured_vlim is not None
            else self._joint_mapping.ros_velocity_limits,
            dtype=np.float64,
        )
        self._endpos_ctrl = RebotArmEndPose(
            self._robot,
            arm_control_mode=self._arm_control_mode,
        )
        self._hybrid_arm_groups = {}
        if self._arm_control_mode == "posvel" and self._gravity_feedforward_enabled:
            for name in self.joint_names:
                group_name = f"_hybrid_{name}"
                self._hybrid_arm_groups[name] = self._robot.add_group(
                    group_name, [name]
                )
                # These are internal views of the arm, not user-facing groups;
                # keep global enable/disable operations from touching motors twice.
                self._robot._groups.pop(group_name, None)

        self._gripper_name = (
            self._gripper_group.joint_names[0]
            if self.has_gripper and self._gripper_group.joint_names
            else ""
        )
        self._gripper_mapping = (
            joint_mapping_from_config(hardware_data, [self._gripper_name])
            if self._gripper_name
            else None
        )
        self._gripper_target_position: float | None = None

        gravity_config = hardware_data.get("gravity_compensation", {}) or {}
        self._gravity_compensation_enabled = bool(gravity_config.get("enabled", True))
        # _gravity_comp_trial_authorized / _dynamics_verified were resolved
        # above, before feedforward setup, including the launch grant.
        self._gravity_comp_dynamics_source = str(
            gravity_config.get("dynamics_source", "")
        ).strip()
        stop_assist = gravity_config.get("stop_assist", {}) or {}
        if not isinstance(stop_assist, dict):
            raise ValueError("gravity_compensation.stop_assist must be a mapping")
        self._gravity_stop_assist_enabled = bool(stop_assist.get("enabled", False))
        configured_stop_assist_joints = stop_assist.get("joints")
        if configured_stop_assist_joints is None:
            stop_assist_joints = [str(stop_assist.get("joint", "joint2")).strip()]
        elif not isinstance(configured_stop_assist_joints, list):
            raise ValueError(
                "gravity_compensation.stop_assist.joints must be a list"
            )
        else:
            stop_assist_joints = [
                str(name).strip() for name in configured_stop_assist_joints
            ]
        if self._gravity_stop_assist_enabled and (
            not stop_assist_joints or any(not name for name in stop_assist_joints)
        ):
            raise ValueError(
                "gravity_compensation.stop_assist.joints must not be empty"
            )
        if len(stop_assist_joints) != len(set(stop_assist_joints)):
            raise ValueError(
                "gravity_compensation.stop_assist.joints must not contain duplicates"
            )
        unknown_stop_assist_joints = sorted(
            set(stop_assist_joints) - set(self.joint_names)
        )
        if self._gravity_stop_assist_enabled and unknown_stop_assist_joints:
            raise ValueError(
                "gravity_compensation.stop_assist.joints reference unknown arm "
                "joints: " + ", ".join(unknown_stop_assist_joints)
            )
        self._gravity_stop_assist_indices = (
            np.asarray(
                [self.joint_names.index(name) for name in stop_assist_joints],
                dtype=np.int64,
            )
            if self._gravity_stop_assist_enabled
            else np.zeros(0, dtype=np.int64)
        )
        self._gravity_stop_assist_engage_velocity = float(
            stop_assist.get("engage_velocity", 0.03)
        )
        release_velocity = np.asarray(
            stop_assist.get("release_velocity", 0.08), dtype=np.float64
        ).reshape(-1)
        if len(release_velocity) == 1:
            release_velocity = np.full(
                len(stop_assist_joints),
                float(release_velocity[0]),
                dtype=np.float64,
            )
        elif len(release_velocity) != len(stop_assist_joints):
            raise ValueError(
                "gravity_compensation.stop_assist.release_velocity must be a "
                "scalar or match the number of configured joints"
            )
        self._gravity_stop_assist_release_velocity = release_velocity
        position_gain = np.asarray(
            stop_assist.get("position_gain", 2.0), dtype=np.float64
        ).reshape(-1)
        if len(position_gain) == 1:
            position_gain = np.full(
                len(stop_assist_joints), float(position_gain[0]), dtype=np.float64
            )
        elif len(position_gain) != len(stop_assist_joints):
            raise ValueError(
                "gravity_compensation.stop_assist.position_gain must be a scalar "
                "or match the number of configured joints"
            )
        self._gravity_stop_assist_position_gain = position_gain
        torque_limit = np.asarray(
            stop_assist.get("torque_limit", 0.2), dtype=np.float64
        ).reshape(-1)
        if len(torque_limit) == 1:
            torque_limit = np.full(
                len(stop_assist_joints),
                float(torque_limit[0]),
                dtype=np.float64,
            )
        elif len(torque_limit) != len(stop_assist_joints):
            raise ValueError(
                "gravity_compensation.stop_assist.torque_limit must be a scalar "
                "or match the number of configured joints"
            )
        self._gravity_stop_assist_torque_limit = torque_limit
        stop_assist_scalar_values = (
            self._gravity_stop_assist_engage_velocity,
        )
        if not np.all(np.isfinite(stop_assist_scalar_values)) or not np.all(
            np.isfinite(self._gravity_stop_assist_release_velocity)
        ) or not np.all(
            np.isfinite(self._gravity_stop_assist_position_gain)
        ) or not np.all(
            np.isfinite(self._gravity_stop_assist_torque_limit)
        ):
            raise ValueError(
                "gravity_compensation.stop_assist values must be finite"
            )
        if self._gravity_stop_assist_engage_velocity < 0.0:
            raise ValueError(
                "gravity_compensation.stop_assist.engage_velocity must be nonnegative"
            )
        if np.any(
            self._gravity_stop_assist_release_velocity
            <= self._gravity_stop_assist_engage_velocity
        ):
            raise ValueError(
                "gravity_compensation.stop_assist.release_velocity must exceed "
                "engage_velocity"
            )
        if np.any(self._gravity_stop_assist_position_gain < 0.0):
            raise ValueError(
                "gravity_compensation.stop_assist.position_gain must be nonnegative"
            )
        if np.any(self._gravity_stop_assist_torque_limit < 0.0):
            raise ValueError(
                "gravity_compensation.stop_assist.torque_limit must be nonnegative"
            )
        self._motion_generation = 0
        self._shutdown_pending = False
        self._home_cancel = threading.Event()
        self.validate_home_path = None
        safe_home = hardware_data.get("safe_home", {}) or {}
        configured_home = safe_home.get("positions")
        self._safe_home_positions = (
            np.asarray(configured_home, dtype=np.float64).reshape(-1)
            if configured_home is not None
            else None
        )
        configured_ready = hardware_data.get("ready_pose", {}) or {}
        ready_positions = configured_ready.get("positions")
        self._ready_pose_positions = (
            np.asarray(ready_positions, dtype=np.float64).reshape(-1)
            if ready_positions is not None
            else None
        )

        self._gc_model = _load_configured_dynamics_model(
            load_robot_model,
            hardware_data,
        )
        self._gc_data = self._gc_model.createData()
        self._gc_compute_generalized_gravity = compute_generalized_gravity
        gc_runtime = runtime_config["gravity_compensation"]
        self._gravity_comp_transition_duration = gc_runtime["transition_duration"]
        self._gravity_comp_transition_elapsed = 0.0
        self._gravity_comp_transition_q = None
        self._gravity_comp_kp = np.array(gc_runtime["kp"], dtype=np.float64)
        self._gravity_comp_kd = np.array(gc_runtime["kd"], dtype=np.float64)
        self._gravity_comp_tau_scale = np.array(
            gc_runtime["tau_scale"],
            dtype=np.float64,
        )
        self._gravity_comp_tau_scale_positive = np.array(
            gc_runtime["tau_scale_positive"],
            dtype=np.float64,
        )
        self._gravity_comp_tau_limit = np.array(
            gc_runtime["tau_limit"],
            dtype=np.float64,
        )
        self._gravity_comp_tau_rate_limit = np.array(
            gc_runtime["tau_rate_limit"],
            dtype=np.float64,
        )
        if self._gravity_feedforward_enabled:
            if not (
                self._gravity_comp_dynamics_verified
                or self._gravity_comp_trial_authorized
            ):
                raise RuntimeError(
                    "gravity feedforward requires verified mass, center-of-mass, "
                    "and inertia parameters or an authorized supervised trial"
                )
            if not self._gravity_comp_dynamics_source:
                raise RuntimeError(
                    "gravity feedforward requires dynamics provenance"
                )
            validate_dynamics_model(self._gc_model, self.joint_names)

        self._connected = False
        self._enabled = False
        self._control_output_enabled = False
        self._state_machine = "IDLE"
        self._error_codes: list[str] = []
        self._gravity_comp_active = False
        self._gravity_comp_q_last: np.ndarray | None = None
        self._gravity_comp_tau_last: np.ndarray | None = None
        self._gravity_stop_assist_positions: np.ndarray | None = None
        self._gravity_stop_assist_active = np.zeros(
            len(self._gravity_stop_assist_indices), dtype=bool
        )
        self._gravity_feedforward_tau_last: np.ndarray | None = None
        self._gravity_feedforward_q_last: np.ndarray | None = None
        self._gravity_feedforward_faulted = False
        self._homing_thread: int | None = None

    # ------------------------------------------------------------------
    # state
    # ------------------------------------------------------------------

    @property
    def joint_names(self) -> list[str]:
        return list(self._arm_group.joint_names)

    @property
    def mode(self) -> str:
        return str(self._arm_group.mode)

    @property
    def mit_integral_active(self) -> bool:
        return bool(self._arm_control_mode == "mit" and self._gravity_feedforward_enabled
                    and np.any(self._mit_ki > 0.0))

    @_locked
    def _sync_control_loop_fault(self) -> None:
        if self._robot.control_loop_error is None or "CONTROL_LOOP_FAULT" in self._error_codes:
            return
        self._error_codes.append("CONTROL_LOOP_FAULT")
        self._enabled = False
        self._control_output_enabled = False
        self._gravity_comp_active = False
        self._endpos_ctrl._running = False
        self._home_cancel.set()
        self._endpos_ctrl._stop_send.set()
        self._motion_generation += 1
        if self._state_machine != "SHUTDOWN_FAILED":
            self._state_machine = "IDLE"

    @property
    def enabled(self) -> bool:
        self._sync_control_loop_fault()
        return self._enabled

    @property
    def control_loop_active(self) -> bool:
        return bool(self._robot.control_loop_active and self._robot.control_loop_error is None)

    @property
    def has_gripper(self) -> bool:
        return bool(self._robot.has_gripper)

    @property
    def state_machine(self) -> str:
        self._sync_control_loop_fault()
        return self._state_machine

    @property
    def error_codes(self) -> list[str]:
        self._sync_control_loop_fault()
        return list(self._error_codes)

    @_locked
    def set_state_machine(self, state: str) -> None:
        if state not in (
            "IDLE",
            "TRAJ_RUNNING",
            "SERVO_RUNNING",
            "LOWLEVEL_STREAMING",
            "GRAVITY_COMP",
            "SAFE_HOMING",
            "SHUTDOWN_FAILED",
        ):
            raise ValueError(f"unsupported state machine value: {state}")
        self._state_machine = state

    # ------------------------------------------------------------------
    # arm
    # ------------------------------------------------------------------

    @_locked
    def connect(self) -> None:
        if self._connected:
            return
        try:
            self._robot.connect()
            self._connected = True
            if self._motion_authorized and self._auto_enable:
                self.start_endpos_control(allow_motor_enable=True)
            else:
                self._control_output_enabled = False
                self._enabled = False
        except Exception:
            self._control_output_enabled = False
            self._endpos_ctrl._running = False
            try:
                self._robot.stop_control_loop()
                self._robot.disconnect()
            finally:
                self._connected = False
                self._enabled = False
            raise

    def shutdown(self, disable_after_safe_home: bool = True, *, before_disconnect=None) -> None:
        if not self._connected:
            return
        with self._cmd_lock:
            self._sync_control_loop_fault()
            self._shutdown_pending = True
            self._shutdown_thread = threading.get_ident()
            self._motion_generation += 1
        try:
            if self._enabled:
                if not disable_after_safe_home:
                    raise RuntimeError("shutdown refused: enabled arm requires safe_home before disconnect")
                self.safe_home()
                self.disable()
            if before_disconnect is not None:
                before_disconnect()
            with self._cmd_lock:
                self._robot.disconnect()
        except Exception as exc:
            # This arm drops without power. Failed homing must keep its control
            # loop and transport alive, not run an unconditional disable/finally.
            failures = []
            if self._enabled:
                for action in (self.stop_motion, self.stop_gravity_compensation, self.hold_current_position):
                    try:
                        action()
                    except Exception as hold_error:
                        failures.append(str(hold_error))
            self._shutdown_pending = False
            self.set_state_machine("SHUTDOWN_FAILED")
            raise RuntimeError(f"shutdown aborted: {exc}; hold failures={failures}") from exc
        self._connected = False
        self._enabled = False
        self._control_output_enabled = False
        self.set_state_machine("IDLE")

    def get_joint_state(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        return self._get_arm_state()

    def _get_arm_state(
        self,
        request_feedback: bool = True,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        pos, vel, torq = self._robot_get_state(request_feedback=request_feedback)
        n = len(self.joint_names)
        return (
            self._joint_mapping.positions_to_ros(pos[:n]),
            self._joint_mapping.velocities_to_ros(vel[:n]),
            self._joint_mapping.efforts_to_ros(torq[:n]),
        )

    def get_joint_positions(self, request: bool = False) -> np.ndarray:
        positions = self._arm_group.get_positions(request_feedback=request)
        return self._joint_mapping.positions_to_ros(positions)

    def get_joint_velocities(self, request: bool = False) -> np.ndarray:
        velocities = self._arm_group.get_velocities(request_feedback=request)
        return self._joint_mapping.velocities_to_ros(velocities)

    @_locked
    def hold_current_position(self) -> np.ndarray:
        if self._state_machine != "SAFE_HOMING":
            self._reset_mit_integral_state()
            self._endpos_ctrl._qd_target[:] = 0.0
            current = self.get_joint_positions(request=True).copy()
            self._joint_mapping.validate_positions(current)
            self._endpos_ctrl._q_target[:] = current
            return current
        return self.get_joint_positions(request=True).copy()

    @_locked
    def set_joint_position_target(self, positions, velocities=None, *, generation=None) -> None:
        self._require_motion_available()
        if not self._enabled or not self.control_loop_active:
            raise RuntimeError("position control is inactive")
        if generation is not None and generation != self._motion_generation:
            raise RuntimeError("trajectory interrupted by stop or homing")
        if self._shutdown_pending:
            raise RuntimeError("shutdown in progress")
        if self._state_machine == "SAFE_HOMING":
            raise RuntimeError("rejecting joint target during safe home")
        target = np.asarray(positions, dtype=np.float64).reshape(-1)
        if len(target) != len(self.joint_names):
            raise ValueError(
                f"expected {len(self.joint_names)} joint targets, got {len(target)}"
            )
        self._joint_mapping.validate_positions(target)
        target_velocity = (
            np.zeros(len(self.joint_names), dtype=np.float64)
            if velocities is None
            else self._joint_mapping.clamp_velocities(velocities)
        )
        self.stop_motion()
        self._endpos_ctrl._q_target[:] = target
        self._endpos_ctrl._qd_target[:] = target_velocity

    @property
    def joint_velocity_limits(self):
        return self._joint_mapping.ros_velocity_limits

    def validate_joint_positions(self, positions) -> None:
        self._joint_mapping.validate_positions(positions)

    def _require_motion_available(self, *, allow_control_recovery=False):
        self._sync_control_loop_fault()
        if not allow_control_recovery and any(code in self._error_codes for code in (
            "CONTROL_LOOP_FAULT", "ENABLE_FAILED", "MOTOR_DISABLE_UNCONFIRMED"
        )):
            raise RuntimeError("motor control fault; check the fault and explicitly enable again")
        homing_thread = getattr(self, "_homing_thread", None)
        if homing_thread is not None and threading.get_ident() != homing_thread:
            raise RuntimeError("safe_home has not finished")
        if getattr(self, "_shutdown_pending", False) and threading.get_ident() != self._shutdown_thread:
            raise RuntimeError("shutdown in progress; new motion refused")
        if self._state_machine == "SHUTDOWN_FAILED":
            raise RuntimeError("shutdown fault; correct the fault and retry safe_home")

    @property
    def trajectory_generation(self):
        self._sync_control_loop_fault()
        return self._motion_generation

    @_locked
    def start_endpos_control(self, *, allow_motor_enable: bool = False) -> None:
        self._require_motion_available(allow_control_recovery=allow_motor_enable)
        if not self._motion_authorized:
            raise RuntimeError(
                "motor output is locked; relaunch the driver with "
                "motion_authorized:=true after checking the scene"
            )
        if not self._enabled and not allow_motor_enable:
            raise RuntimeError("arm is disabled; call /zekeep/enable before motion")
        if self._gravity_comp_active:
            raise RuntimeError("stop gravity compensation before starting endpos control")
        if self._state_machine in ("SAFE_HOMING", "TRAJ_RUNNING", "SERVO_RUNNING"):
            raise RuntimeError(f"rejecting endpos control in state {self._state_machine}")

        if self.control_loop_active and self._enabled and self._endpos_ctrl._running:
            self.set_state_machine("IDLE")
            return

        if self._robot.control_loop_error is not None or "MOTOR_DISABLE_UNCONFIRMED" in self._error_codes:
            self._robot.stop_control_loop()
            if self._robot.control_loop_active:
                raise RuntimeError("faulted control loop did not stop")
            self._robot.disable_all()
        self.stop_motion()
        self._start_endpos_loop()
        for code in ("CONTROL_LOOP_FAULT", "ENABLE_FAILED", "MOTOR_DISABLE_UNCONFIRMED"):
            if code in self._error_codes:
                self._error_codes.remove(code)
        self.set_state_machine("IDLE")

    def enable(self) -> None:
        self.start_endpos_control(allow_motor_enable=True)

    @_locked
    def disable(self) -> None:
        self._home_cancel.set()
        self._motion_generation += 1
        if self._gravity_comp_active:
            raise RuntimeError("stop gravity compensation before disable")
        self._control_output_enabled = False
        self.stop_motion()
        self._endpos_ctrl._running = False
        self._robot.stop_control_loop()
        self._reset_gravity_feedforward_state()
        try:
            self._robot.disable_all()
        except Exception:
            if "MOTOR_DISABLE_UNCONFIRMED" not in self._error_codes:
                self._error_codes.append("MOTOR_DISABLE_UNCONFIRMED")
            raise
        finally:
            self._enabled = False
            self.set_state_machine("IDLE")

    def stop_and_hold(self) -> None:
        """Interrupt motion and establish a running position hold if enabled."""
        self._home_cancel.set()
        with self._cmd_lock:
            self._sync_control_loop_fault()
            self._motion_generation += 1
            self.stop_motion()
            if any(code in self._error_codes for code in (
                "CONTROL_LOOP_FAULT", "ENABLE_FAILED", "MOTOR_DISABLE_UNCONFIRMED"
            )):
                raise RuntimeError("motor control fault; position hold unconfirmed")
            if self._gravity_comp_active:
                if not self._motion_authorized:
                    raise RuntimeError("position hold requires locally authorized motor output")
                self.stop_gravity_compensation()
            if not self._enabled:
                return
            if (self._state_machine == "LOWLEVEL_STREAMING" or not self.control_loop_active
                    or not self._endpos_ctrl._running):
                self._start_endpos_loop()
            else:
                self.set_state_machine("IDLE")
                self.hold_current_position()
                if self.has_gripper:
                    self.stop_gripper_grasp()
                self._send_endpos_hold_once()
                if self.has_gripper:
                    self._send_gripper_hold_once()
            if not self.control_loop_active:
                raise RuntimeError("position hold control loop is inactive")
            self.set_state_machine("IDLE")

    def current_pose(self):
        from .conversions import fk_to_pose

        q, _, _ = self.get_joint_state()
        q_padded = self._pad_q_for_model(self._gc_model, q, len(self.joint_names))
        position, rotation, _ = self._compute_fk(self._gc_model, q_padded)
        return fk_to_pose(position, rotation)

    def _require_idle(self, what: str) -> None:
        state = self._state_machine
        if self._shutdown_pending or state in ("TRAJ_RUNNING", "SERVO_RUNNING", "GRAVITY_COMP", "SAFE_HOMING", "SHUTDOWN_FAILED"):
            raise RuntimeError(f"rejecting {what} in state {state}")

    @_locked
    def begin_trajectory_stream(self) -> None:
        self._require_idle("trajectory stream")
        self.start_endpos_control()
        self.set_state_machine("TRAJ_RUNNING")
        return self._motion_generation

    @property
    def planned_motion_duration(self) -> float:
        return float(self._endpos_ctrl._traj_duration)

    @property
    def planned_joint_target(self) -> np.ndarray:
        return np.asarray(self._endpos_ctrl._traj[-1], dtype=np.float64).copy()

    def move_to_pose_traj(
        self, x, y, z, roll, pitch, yaw, duration: float
    ) -> bool:
        self.begin_trajectory_stream()
        ok = False
        try:
            ok = bool(
                self._endpos_ctrl.move_to_traj(x, y, z, roll, pitch, yaw, duration)
            )
        finally:
            if not ok and self._state_machine == "TRAJ_RUNNING":
                self.set_state_machine("IDLE")
        return ok

    @_locked
    def move_to_pose_ik(self, x, y, z, roll, pitch, yaw) -> tuple[bool, list[float]]:
        self._require_idle("IK target")
        self.start_endpos_control()
        ok = self._endpos_ctrl.move_to_ik(x, y, z, roll, pitch, yaw)
        return bool(ok), [float(v) for v in self._endpos_ctrl._q_target]

    @_locked
    def solve_pose_ik(self, x, y, z, roll, pitch, yaw) -> tuple[bool, list[float]]:
        state = self._state_machine
        if self._shutdown_pending or state in (
            "TRAJ_RUNNING", "GRAVITY_COMP", "SAFE_HOMING", "SHUTDOWN_FAILED"
        ):
            raise RuntimeError(f"rejecting IK target in state {state}")
        if not self._enabled or not self.control_loop_active:
            raise RuntimeError("arm is disabled; call /zekeep/enable before motion")

        current = self.get_joint_positions(request=True)
        q_curr = self._pad_q_for_model(
            self._endpos_ctrl._model,
            current,
            len(self.joint_names),
        )
        target = self._pos_rot_to_se3(
            np.array([x, y, z]),
            roll=roll,
            pitch=pitch,
            yaw=yaw,
        )
        result = self._solve_ik(
            self._endpos_ctrl._model,
            self._endpos_ctrl._data,
            self._endpos_ctrl._end_frame_id,
            target,
            q_curr,
            self._endpos_ctrl._ik_solver_params,
            controlled_joints=len(self.joint_names),
        )
        if not result.success:
            return False, []

        solution = np.asarray(result.q[: len(self.joint_names)], dtype=np.float64)
        self.validate_joint_positions(solution)
        return True, [float(v) for v in solution]

    def get_joint_status_codes(self) -> list[int]:
        from zekeeparm_SDK.actuator.joint_group import _checked_motor_state

        codes = []
        for name in self.joint_names:
            try:
                state = _checked_motor_state(self._robot._motor_map[name], name)
                codes.append(int(state.status_code))
            except Exception:
                codes.append(255)  # uint8 sentinel for unavailable feedback
        return codes

    def get_motor_feedback_errors(self) -> list[str]:
        errors = []
        from zekeeparm_SDK.actuator.joint_group import _checked_motor_state

        for joint in self._robot._all_joints:
            try:
                state = _checked_motor_state(self._robot._motor_map[joint.name], joint.name)
                valid_codes = (0, 1) if joint.vendor == "damiao" else (0,)
                if int(state.status_code) not in valid_codes:
                    errors.append(f"{joint.name}: status=0x{int(state.status_code):02X}")
            except Exception as exc:
                errors.append(str(exc))
        return errors

    # ------------------------------------------------------------------
    # helpers
    # ------------------------------------------------------------------

    def _validate_startup_feedback(self) -> None:
        deadline = time.monotonic() + 2.0
        missing: list[str] = []
        while True:
            self._robot._poll_state(request_feedback=True)
            missing = self.get_motor_feedback_errors()
            if not missing or time.monotonic() >= deadline:
                break
            time.sleep(0.05)
        if missing:
            raise RuntimeError(
                "startup feedback invalid for motors: " + ", ".join(missing)
            )

        arm_positions = self._joint_mapping.positions_to_ros(
            self._arm_group.get_positions(request_feedback=False)
        )
        self._joint_mapping.validate_positions(arm_positions)
        if self.has_gripper:
            gripper_position = self._gripper_mapping.positions_to_ros(
                self._gripper_group.get_positions(request_feedback=False)
            )
            self._gripper_feedback_target(float(gripper_position[0]))

    def _begin_lowlevel_streaming(self, required_mode: str) -> None:
        self._require_motion_available()
        if not self._enabled:
            raise RuntimeError("rejecting low-level command while arm is disabled")
        if self._gravity_comp_active or self.state_machine == "GRAVITY_COMP":
            raise RuntimeError("rejecting low-level command during gravity compensation")
        if self.state_machine == "SAFE_HOMING":
            raise RuntimeError("rejecting low-level command during safe home")
        if self.state_machine == "SERVO_RUNNING":
            raise RuntimeError("rejecting low-level command while servo is running")
        if self.state_machine == "TRAJ_RUNNING":
            self._motion_generation += 1
            self.stop_motion()
        self._robot.stop_control_loop()
        self._endpos_ctrl._running = False
        self._reset_gravity_feedforward_state()
        if required_mode != self.mode:
            self._enter_mode(
                self._arm_group,
                required_mode,
                "arm",
                kp=self._arm_mit_kp,
                kd=self._arm_mit_kd,
            )
        self.set_state_machine("LOWLEVEL_STREAMING")

    def _begin_gripper_lowlevel(self, required_mode: str) -> None:
        self._enter_mode(self._gripper_group, required_mode, "gripper")
        self.set_state_machine("LOWLEVEL_STREAMING")

    @staticmethod
    def _enter_mode(group, required_mode: str, label: str, **mit_gains) -> None:
        if required_mode == "mit":
            ok = group.mode_mit(**mit_gains)
        elif required_mode == "pos_vel":
            ok = group.mode_pos_vel()
        else:
            raise ValueError(f"unsupported low-level mode: {required_mode}")
        if not ok:
            raise RuntimeError(f"{label} did not enter {required_mode} mode")

    def _joint_index(self, joint_name: str) -> int:
        try:
            return self.joint_names.index(joint_name)
        except ValueError as exc:
            raise KeyError(f"unknown joint: {joint_name}") from exc
