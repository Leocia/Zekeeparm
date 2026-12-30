"""RebotArmEndPose — 末端位姿控制器（IK + 轨迹规划）。

同时支持两种运动模式：

  - ``move_to_ik(...)``   即时 IK 求解，关节角度一步到位。
  - ``move_to_traj(...)`` SE(3) 测地线规划 + CLIK 跟踪，平滑轨迹运动。

arm 部分支持两种控制模式（由 ``arm_control_mode`` 选择）：

  - ``"posvel"``（默认）：位置+速度模式，电机内部 PID 闭环。
  - ``"mit"``           ：MIT 阻抗控制模式，主机下发 pos/vel/kp/kd/tau 五元组。

控制循环中按组发送：rebotarm.arm.send_pos_vel() → rebotarm.gripper.send_mit()
（posvel 模式），或 rebotarm.arm.send_mit() → rebotarm.gripper.send_mit()（mit 模式）。

使用示例::
----
    from zekeeparm_SDK.controllers import RebotArmEndPose

    rebotarm = RebotArm()

    # POS_VEL 模式（默认）
    ctrl = RebotArmEndPose(rebotarm, arm_control_mode="posvel")
    ctrl.start()
    ctrl.move_to_ik(x=0.3, y=0.0, z=0.3)
    ctrl.move_to_traj(x=0.3, y=0.0, z=0.3, duration=2.0)
    ctrl.end()
----
    from zekeeparm_SDK.controllers import RebotArmEndPose

    rebotarm = RebotArm()

    # MIT 模式
    ctrl_mit = RebotArmEndPose(rebotarm, arm_control_mode="mit")
    ctrl_mit.start()
    ctrl_mit.move_to_ik(x=0.3, y=0.0, z=0.3)
    ctrl_mit.move_to_traj(x=0.3, y=0.0, z=0.3, duration=2.0)
    ctrl_mit.end()

上下文管理器::

    with RebotArmEndPose(rebotarm, arm_control_mode="mit") as ctrl:
        ctrl.move_to_ik(x=0.3, y=0.0, z=0.3)
"""

from __future__ import annotations

import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np

from ..dynamics import compute_generalized_gravity
from ..kinematics import (
    compute_fk,
    pos_rot_to_se3,
    get_end_effector_frame_id,
    load_robot_model,
    pad_q_for_model,
)
from ..kinematics.inverse_kinematics import (
    solve_ik,
    IKParams as TrajIKParams,
)
from ..trajectory import (
    TrajProfile,
    TrajPlanParams,
    IKParams as ClikIKParams,
    plan_cartesian_geodesic_trajectory,
    track_trajectory,
)
from ..actuator import RebotArm


class RebotArmEndPose:

    def __init__(
        self,
        rebotarm: RebotArm,
        dt: float = 0.01,
        profile: TrajProfile = TrajProfile.MIN_JERK,
        arm_control_mode: str = "posvel",
        use_gravity_ff: bool = True,
        urdf_path: str | Path | None = None,
        end_effector_frame: str | None = None,
        gripper_open_position: float | None = None,
    ) -> None:
        if arm_control_mode not in ("mit", "posvel"):
            raise ValueError("arm_control_mode must be 'mit' or 'posvel'")
        self._arm_control_mode = arm_control_mode
        self._use_gravity_ff = use_gravity_ff
        self.rebotarm = rebotarm
        self._arm_group = rebotarm.groups.get("arm", None)
        self._gripper_group = rebotarm.groups.get("gripper", None)
        self._has_gripper = rebotarm.has_gripper

        if self._arm_group is None:
            raise ValueError("配置中缺少 arm 组，请检查 groups 配置")

        self._n = self._arm_group.num_joints
        self._dt = dt
        self._model = load_robot_model(None if urdf_path is None else str(urdf_path))
        if end_effector_frame is None:
            self._end_frame_id = get_end_effector_frame_id(self._model)
        else:
            self._end_frame_id = int(self._model.getFrameId(end_effector_frame))
            if self._end_frame_id >= self._model.nframes:
                raise ValueError(
                    f"End-effector frame {end_effector_frame!r} is not present "
                    f"in {urdf_path}"
                )
        self._data = self._model.createData()
        # IK and the control thread may run concurrently.
        self._gravity_data = self._model.createData()
        self._motor_directions = np.array([j.model_direction for j in self._arm_group._jcfgs])
        if arm_control_mode == "mit" and use_gravity_ff:
            if list(self._model.names[1:self._n + 1]) != self._arm_group.joint_names:
                raise ValueError("MIT gravity model and arm joint order differ")

        self._traj_params = TrajPlanParams(dt=dt, profile=profile)
        self._ik_solver_params = TrajIKParams(
            max_iter=200, tolerance=1e-4, step_size=0.5, damping=1e-6,
        )
        self._clik_params = ClikIKParams(
            max_iter=200, tolerance=1e-4, damping=1e-6, step_size=0.8,
        )

        self._q_target: np.ndarray = np.zeros(self._n)
        self._qd_target: np.ndarray = np.zeros(self._n)
        if gripper_open_position is not None and not (0.0 < gripper_open_position <= 1.30):
            raise ValueError("gripper_open_position must be within (0, 1.30] rad")
        self._gripper_open_position = gripper_open_position
        self._gripper_target: float = 0.0
        self._gripper_released = False
        self._running = False

        self._traj: list[np.ndarray] = []
        self._moving = False
        self._send_thread: Optional[threading.Thread] = None
        self._stop_send = threading.Event()

        self._home_vel: float = 0.5
        self._vlim_override: Optional[np.ndarray] = None

    # ── 生命周期 ───────────────────────────────────────────────────────────

    def start(self) -> None:
        if self._running:
            return
        if self.rebotarm.control_loop_active:
            raise RuntimeError("The arm already has an active control loop")
        self.rebotarm.connect()
        try:
            if self._arm_control_mode == "mit":
                arm_ready = self._arm_group.mode_mit(
                    kp=self._arm_group._mit_kp,
                    kd=self._arm_group._mit_kd,
                )
            else:
                arm_ready = self._arm_group.mode_pos_vel()
            if not arm_ready:
                raise RuntimeError(f"Failed to set arm control mode to {self._arm_control_mode}")
            if self._has_gripper and not self._gripper_group.mode_mit():
                raise RuntimeError("Failed to set gripper control mode to mit")

            self._hold_startup_positions()
            self._arm_group.enable()
            if self._has_gripper:
                self._gripper_group.enable()
            self.rebotarm.start_control_loop(self._loop_cb)
        except BaseException as startup_error:
            try:
                self.rebotarm.disconnect()
            except Exception as cleanup_error:
                raise startup_error from cleanup_error
            raise
        self._running = True

    def _hold_startup_positions(self) -> None:
        names = self._arm_group.joint_names
        if self._has_gripper:
            names += self._gripper_group.joint_names
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            self.rebotarm._poll_state(request_feedback=True)
            try:
                states = self._arm_group._read_feedback(request_feedback=False)
                if self._has_gripper:
                    states += self._gripper_group._read_feedback(request_feedback=False)
            except RuntimeError:
                time.sleep(0.01)
                continue
            if len(states) == len(names):
                raw = np.array([state.pos for state in states[:self._n]])
                mapping = getattr(self.rebotarm, "_rebot_joint_mapping", None)
                # _q_target is in command coordinates: model coords when a
                # mapping converts at send time, raw motor coords otherwise.
                self._q_target[:] = (
                    mapping.motor_to_model_positions(raw)
                    if mapping is not None else raw
                )
                self._qd_target.fill(0.0)
                if self._has_gripper:
                    self.set_gripper_target(states[self._n].pos)
                return
            time.sleep(0.01)
        raise RuntimeError("Missing or invalid startup position feedback")

    def end(self) -> None:
        if not self._running:
            return
        self.safe_home()
        self.rebotarm.disconnect()
        self._running = False

    def __enter__(self) -> "RebotArmEndPose":
        self.start()
        return self

    def __exit__(self, *args) -> None:
        self.end()

    # ── 公共 API ───────────────────────────────────────────────────────────

    def set_gripper_target(self, pos: float) -> None:
        target = float(pos)
        if not np.isfinite(target) or not 0.0 <= target <= 1.30:
            raise ValueError("gripper target must be within [0, 1.30] rad")
        self._gripper_target = target
        self._gripper_released = False

    def open_gripper(self, target: float | None = None) -> None:
        # The bridge SDK's no-argument open releases the gripper with zero MIT gains.
        # An explicitly calibrated opening continues to use position control.
        if not self._has_gripper:
            return
        pos = self._gripper_open_position if target is None else target
        if pos is None:
            self._gripper_released = True
            return
        if not (0.0 < pos <= 1.30):
            raise ValueError("gripper open target must be within (0, 1.30] rad")
        self.set_gripper_target(float(pos))

    def close_gripper(self) -> None:
        if self._has_gripper:
            self.set_gripper_target(0.0)

    def safe_home(
        self,
        max_vel: float = 0.5,
        send_freq: float = 50.0,
        settle_thresh: float = 0.01,
        timeout: float = 15.0,
    ) -> None:
        if not self._running:
            return

        q_curr, _, _ = self.rebotarm.get_state()
        q_curr = q_curr[: self._n]
        q_start = q_curr.copy()

        home_pos = np.zeros(self._n)
        q_err = np.abs(home_pos - q_start)
        max_err = float(np.max(q_err))
        if max_err < 0.01:
            return

        t_ramp = max_err / max_vel
        t_total = t_ramp * 2.0
        dt_send = 1.0 / send_freq
        num_steps = max(2, int(t_total / dt_send))

        t = np.linspace(0, t_total, num_steps)
        traj = np.zeros((num_steps, self._n))
        for i in range(self._n):
            err_i = home_pos[i] - q_start[i]
            s = t / t_total
            # 最小jerk (minimum jerk) 轨迹:
            #   q(s) = q0 + Δq * (10s³ - 15s⁴ + 6s⁵)
            # 速度: v(s) = Δq/t_total * (30s² - 60s³ + 30s⁴) → 在 s=0 和 s=1 处均为零
            traj[:, i] = q_start[i] + err_i * (10.0 * s ** 3 - 15.0 * s ** 4 + 6.0 * s ** 5)

        interval = t_total / num_steps if num_steps > 0 else dt_send
        deadline = time.monotonic() + timeout
        self._vlim_override = np.full(self._n, max_vel, dtype=np.float64)
        for i in range(num_steps):
            if time.monotonic() > deadline:
                print("[safe_home] 轨迹发送超时")
                break
            self._q_target[:] = traj[i]
            time.sleep(interval)

        self._q_target[:] = 0.0
        settle_deadline = time.monotonic() + 3.0
        while time.monotonic() < settle_deadline:
            q_now, _, _ = self.rebotarm.get_state()
            if np.max(np.abs(q_now[: self._n])) < settle_thresh:
                break
            time.sleep(self._dt)
        self._vlim_override = None

    def _require_motion_mapping(self) -> None:
        """Refuse POS_VEL end-pose motion without a joint mapping (P0-7).

        IK works in model coordinates; POS_VEL sends _q_target as-is.
        Without a mapping (SDK set_joint_mapping or the grasp adapter's
        installed mapping) the six model_direction=-1 axes would be
        commanded with flipped signs. MIT mode converts directions
        internally and does not need this guard.
        """
        error = getattr(self.rebotarm, "control_loop_error", None)
        if error is not None:
            raise RuntimeError(
                f"control loop stopped with an error; refusing motion: {error}"
            )
        if self._arm_control_mode == "posvel" and not getattr(
                self.rebotarm, "_rebot_joint_mapping_installed", False):
            raise RuntimeError(
                "POS_VEL end-pose motion requires a joint mapping; call "
                "arm.set_joint_mapping(directions, encoder_zeros, "
                "model_zeros) first (directions=None uses the YAML "
                "model_direction values). Refusing to guess axis signs."
            )

    def move_to_ik(
        self,
        x: float,
        y: float,
        z: float,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
    ) -> bool:
        self._require_motion_mapping()
        if not self._running:
            return False

        q_curr, _, _ = self.rebotarm.get_state()
        q_curr = pad_q_for_model(self._model, self._model_axes(q_curr), self._n)
        T_target = pos_rot_to_se3(
            np.array([x, y, z]), roll=roll, pitch=pitch, yaw=yaw,
        )

        result = solve_ik(
            self._model, self._data, self._end_frame_id,
            T_target, q_curr, self._ik_solver_params,
            controlled_joints=self._n,
        )
        if not result.success:
            print(f"[RebotArmEndPose/IK] IK 未收敛  err={result.error:.3e}")
            return False

        self._q_target = self._model_axes(result.q).copy()
        return True

    def move_to_traj(
        self,
        x: float,
        y: float,
        z: float,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
        duration: float = 2.0,
    ) -> bool:
        self._require_motion_mapping()
        if not self._running:
            return False

        q_start, _, _ = self.rebotarm.get_state()
        q_start = pad_q_for_model(self._model, self._model_axes(q_start), self._n)

        T_target = pos_rot_to_se3(
            np.array([x, y, z]), roll=roll, pitch=pitch, yaw=yaw,
        )

        ik_result = solve_ik(
            self._model, self._data, self._end_frame_id,
            T_target, q_start, self._ik_solver_params,
            controlled_joints=self._n,
        )
        if not ik_result.success:
            print(f"[RebotArmEndPose/Traj] IK 失败  err={ik_result.error:.4f}")
            return False

        q_end = ik_result.q
        q_end_padded = pad_q_for_model(self._model, q_end, self._n)

        T_start = compute_fk(self._model, q_start)[2]
        T_end = compute_fk(self._model, q_end_padded)[2]

        if duration <= 0:
            dist = float(np.linalg.norm(T_target.translation() - T_start.translation()))
            duration = max(1.0, dist / 0.1)

        cart_traj = plan_cartesian_geodesic_trajectory(
            T_start, T_end, duration, self._traj_params,
        )

        joint_traj = track_trajectory(
            self._model, self._end_frame_id,
            cart_traj.trajectory, q_start, self._clik_params,
            null_gain=0.1,
        )
        if not joint_traj:
            print("[RebotArmEndPose/Traj] 轨迹为空")
            return False

        pts = [self._model_axes(pt.q).copy() for pt in joint_traj]
        duration = self._posvel_duration(pts, q_start[: self._n], duration)

        self._stop_send.set()
        if self._send_thread is not None:
            self._send_thread.join(timeout=5.0)

        self._traj = pts
        self._traj_duration = duration
        self._moving = True
        self._stop_send.clear()
        self._send_thread = threading.Thread(
            target=self._send_loop, args=(duration,), daemon=True,
        )
        self._send_thread.start()
        return True

    # ── 控制循环 ───────────────────────────────────────────────────────────

    def _model_axes(self, values: np.ndarray) -> np.ndarray:
        """The zero-offset direction transform is its own inverse."""
        arm = values[:self._n]
        if self._arm_control_mode != "mit" or getattr(self.rebotarm, "_rebot_joint_mapping_installed", False):
            return arm
        return self._motor_directions * arm

    def _gravity_feedforward(self) -> np.ndarray:
        # Drain incoming MIT replies without sending extra requests at control rate.
        self.rebotarm._poll_state(request_feedback=False)
        samples = self._arm_group._read_feedback(request_feedback=False)
        raw = np.array([s.pos for s in samples])
        mapping = getattr(self.rebotarm, "_rebot_joint_mapping", None)
        if mapping is not None:
            # The grasp adapter converts outgoing torque to motor coordinates.
            q = mapping.motor_to_model_positions(raw)
        else:
            q = self._model_axes(raw)
        gravity = compute_generalized_gravity(self._model, q, self._gravity_data)
        if not np.isfinite(gravity).all():
            raise RuntimeError("Invalid MIT gravity torque")
        return self._model_axes(gravity)

    def _loop_cb(self, _: RebotArm, dt: float) -> None:
        if self._arm_group:
            if self._arm_control_mode == "mit":
                tau_ff = np.zeros(self._n)
                if self._use_gravity_ff:
                    tau_ff = self._gravity_feedforward()

                self._arm_group.send_mit(
                    self._q_target,
                    vel=self._qd_target,
                    kp=self._arm_group._mit_kp,
                    kd=self._arm_group._mit_kd,
                    tau=tau_ff,
                )
            else:
                vlim = (
                    self._vlim_override
                    if self._vlim_override is not None
                    else self._arm_group._pv_vlim
                )
                self._arm_group.send_pos_vel(self._q_target, vlim=vlim)
        if self._has_gripper:
            released = self._gripper_released
            kp = np.zeros_like(self._gripper_group._mit_kp) if released else self._gripper_group._mit_kp
            kd = np.zeros_like(self._gripper_group._mit_kd) if released else self._gripper_group._mit_kd
            self._gripper_group.send_mit(
                np.array([self._gripper_target]),
                kp=kp,
                kd=kd,
            )

    # ── 轨迹发送线程 ──────────────────────────────────────────────────────

    def _posvel_duration(self, points, start, duration: float) -> float:
        """Stretch uniformly sampled joint commands to respect POS_VEL limits."""
        if not np.isfinite(duration) or duration <= 0:
            raise ValueError("trajectory duration must be finite and positive")
        if self._arm_control_mode != "posvel":
            return duration
        limits = np.asarray(
            self._vlim_override if self._vlim_override is not None
            else self._arm_group._pv_vlim, dtype=np.float64,
        )
        if np.any(~np.isfinite(limits)) or np.any(limits <= 0):
            raise ValueError("POS_VEL speed limits must be finite and positive")
        deltas = np.diff(np.vstack([start, *points]), axis=0)
        if not np.all(np.isfinite(deltas)):
            raise ValueError("trajectory contains non-finite joint positions")
        # Allow 10% tracking headroom without raising motor speed limits.
        minimum = len(points) * float(np.max(np.abs(deltas) / limits)) * 1.1
        actual = max(float(duration), minimum)
        if actual > duration:
            print(f"[POS_VEL] trajectory duration {duration:.2f}s -> {actual:.2f}s (speed limits)")
        return actual

    def _send_loop(self, duration: float) -> None:
        n = len(self._traj)
        interval = duration / n if n > 0 else self._dt
        for i in range(n):
            if self._stop_send.is_set():
                return
            self._q_target[:] = self._traj[i]
            time.sleep(interval)
        self._moving = False
