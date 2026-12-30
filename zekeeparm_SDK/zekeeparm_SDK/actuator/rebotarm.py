"""reBotArm 分组控制系统 — JointGroup 架构。

配置驱动的硬件抽象层：
  - 所有参数均在 config/rebotarm_dm.yaml 中定义
  - 关节按 groups 分组，每组独立控制模式
  - 统一 loop 中按组顺序同步发送，防止总线争用

使用示例::

    # arm 组 POS_VEL，gripper 组 MIT（解耦混合控制）
    arm = RebotArm()
    arm.connect()
    arm.arm.enable()
    arm.gripper.enable()
    arm.arm.mode_pos_vel()
    arm.gripper.mode_mit()

    def loop(ref, dt):
        ref.arm.send_pos_vel(joint_pos)
        ref.gripper.send_mit(gripper_pos)

    arm.start_control_loop(loop)

    # 全部组 MIT（纯测试）
    arm.arm.mode_mit()
    arm.gripper.mode_mit()

    arm.disconnect()
"""
from __future__ import annotations

import logging
import math
import threading
import time
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Dict, List, Optional

import numpy as np
import yaml

from motorbridge import Controller, Mode, CallError, MotorState

from .._paths import ASSET_ROOT
from .config import (
    JointCfg,
    JointMapping,
    _CFG_DIR,
    _finite_vector,
    _resolve_hw_cfg_path,
    load_cfg,
)
from .joint_group import JointGroup, NoOpGroup, _checked_motor_state

_LOG = logging.getLogger(__name__)


# --------------------------------------------------------------------------
# RebotArm — 分组控制器容器
# --------------------------------------------------------------------------

class RebotArm:
    """reBotArm 分组控制系统。

    持有多个 JointGroup，每组独立控制模式，独立发送命令，
    在同一个控制循环中按组顺序同步发送，防止总线争用。

    按组访问（通过 __getattr__）::

        arm.arm       # 机械臂关节组
        arm.gripper   # 夹爪关节组（如果有）

    也可以通过 groups 字典::

        arm.groups["arm"]
        arm.groups["gripper"]

    手动添加组::

        arm.add_group("custom", ["joint1", "joint2"])
    """

    def __init__(self, hw_yaml: str | None = None) -> None:
        self._hw_yaml = _resolve_hw_cfg_path(hw_yaml).name
        cfg = load_cfg(hw_yaml)

        self._name: str = cfg["name"]
        self._channel: str = cfg["channel"]
        self._rate: float = cfg["rate"]
        self._all_joints: List[JointCfg] = cfg["joints"]
        self._groups_def: dict = cfg["groups"]

        self._ctrl_map: Dict[str, Controller] = {}
        self._motor_map: Dict[str, any] = {}
        self._groups: Dict[str, JointGroup] = {}

        self._running = False
        self._ctrl_thread: Optional[threading.Thread] = None
        self._ctrl_fn: Optional[Callable] = None
        self._ctrl_rate: float = self._rate
        self._connected: bool = False
        self._control_loop_error: Optional[BaseException] = None
        self._estopped: bool = False
        self._gripper_limits = cfg.get("gripper_limits")
        # Joint mapping state. External adapters (grasp) historically set
        # these two attributes after monkey-patching; set_joint_mapping()
        # is the supported in-SDK equivalent.
        self._rebot_joint_mapping: Optional[JointMapping] = None
        self._rebot_joint_mapping_installed: bool = False
        self._joint_mapping_internal: bool = False
        self._joint_mapping_indices: List[int] = []

        self._build_groups()

    def connect(self) -> None:
        """连接总线、注册电机。模式切换需在 connect 后调用。"""
        self._connect()

    def _connect(self, motor_setup_delay: float = 0.0) -> None:
        if self._connected:
            return
        try:
            self._setup_motors(motor_setup_delay)
        except BaseException:
            # No motor output is enabled here. Release partially opened transports.
            for error in self._close_handles():
                _LOG.error("Connection cleanup: %s", error)
            raise
        self._connected = True

    def _close_handles(self) -> list[str]:
        errors = []
        for kind, handles in (("motor", self._motor_map), ("controller", self._ctrl_map)):
            for name, handle in handles.items():
                try:
                    handle.close()
                except Exception as exc:
                    errors.append(f"close {kind} {name}: {exc}")
            handles.clear()
        return errors

    def _make_controller(self, vendor: str) -> Controller:
        if not self._channel.strip():
            raise ValueError("Configure channel in the SDK hardware YAML before connecting")
        windows_port = self._channel.removeprefix("\\\\.\\")
        if (str(Path(self._channel).resolve()).startswith("/dev/tty")
                or re.fullmatch(r"COM[1-9][0-9]*", windows_port, re.IGNORECASE)):
            return Controller.from_dm_serial(self._channel, 921600)
        return Controller(self._channel)

    def _setup_motors(self, motor_setup_delay: float) -> None:
        for jc in self._all_joints:
            vendor = jc.vendor
            if vendor not in self._ctrl_map:
                self._ctrl_map[vendor] = self._make_controller(vendor)
            ctrl = self._ctrl_map[vendor]

            if vendor == "damiao":
                mot = ctrl.add_damiao_motor(jc.motor_id, jc.feedback_id, jc.model)
            elif vendor == "robstride":
                mot = ctrl.add_robstride_motor(jc.motor_id, jc.feedback_id, jc.model)
            elif vendor == "myactuator":
                mot = ctrl.add_myactuator_motor(jc.motor_id, jc.feedback_id, jc.model)
            elif vendor == "hightorque":
                mot = ctrl.add_hightorque_motor(jc.motor_id, jc.feedback_id, jc.model)
            else:
                raise ValueError(f"Unsupported vendor: {vendor}")

            self._motor_map[jc.name] = mot
            if motor_setup_delay:
                time.sleep(motor_setup_delay)

    def _build_groups(self) -> None:
        for gname, gdef in self._groups_def.items():
            joints_def = gdef.get("joints", [])
            limits = None
            if gname == "gripper" and self._gripper_limits is not None:
                limits = {n: self._gripper_limits for n in joints_def}
            g = JointGroup(
                name=gname,
                joint_names=joints_def,
                all_joints=self._all_joints,
                motor_map=self._motor_map,
                ctrl_map=self._ctrl_map,
                position_limits=limits,
            )
            if (getattr(self, "_joint_mapping_internal", False)
                    and tuple(joints_def) == self._rebot_joint_mapping.names):
                g._mapping = self._rebot_joint_mapping
            self._groups[gname] = g
        if "gripper" not in self._groups:
            self._groups["gripper"] = NoOpGroup()

    # ── 属性 ────────────────────────────────────────────────────────────

    @property
    def num_joints(self) -> int:
        return len(self._all_joints)

    @property
    def joint_names(self) -> List[str]:
        return [j.name for j in self._all_joints]

    @property
    def groups(self) -> Dict[str, JointGroup]:
        return self._groups

    @property
    def connected(self) -> bool:
        """Whether this SDK instance has an open transport."""
        return self._connected

    @property
    def control_loop_active(self) -> bool:
        t = getattr(self, "_ctrl_thread", None)
        return t is not None and t.is_alive()

    @property
    def rate(self) -> float:
        return self._ctrl_rate

    @property
    def has_gripper(self) -> bool:
        return not isinstance(self._groups.get("gripper", None), NoOpGroup)

    @property
    def hardware_yaml(self) -> str:
        return self._hw_yaml

    @property
    def control_loop_error(self) -> Optional[BaseException]:
        """Exception that stopped the control loop, if any (P0-6)."""
        return getattr(self, "_control_loop_error", None)

    @property
    def estopped(self) -> bool:
        return bool(getattr(self, "_estopped", False))

    @property
    def joint_mapping_installed(self) -> bool:
        return bool(getattr(self, "_rebot_joint_mapping_installed", False))

    def set_joint_mapping(
        self,
        directions=None,
        encoder_zeros=None,
        model_zeros=None,
        *,
        lower_limits=None,
        upper_limits=None,
        group: str = "arm",
    ) -> JointMapping:
        """Install the model<->motor joint mapping inside the SDK (P0-7).

        After installation the group's send/get methods and
        ``get_state()`` use model (URDF) coordinates; conversion happens
        at the motor boundary. ``directions=None`` uses each joint's
        ``model_direction`` from the hardware YAML; zeros default to 0.
        POS_VEL end-pose motion (move_to_ik/move_to_traj) requires a
        mapping; without one it is refused instead of guessing signs.
        """
        if getattr(self, "_rebot_joint_mapping_installed", False):
            raise RuntimeError("joint mapping is already installed")
        grp = self._groups.get(group)
        if grp is None or isinstance(grp, NoOpGroup):
            raise ValueError(f"joint group {group!r} does not exist")
        n = grp.num_joints
        if directions is None:
            directions = [jc.model_direction for jc in grp._jcfgs]
        directions = _finite_vector("directions", directions, n)
        if not np.all(np.isin(directions, (-1.0, 1.0))):
            raise ValueError("directions must each be -1 or 1")
        encoder = (np.zeros(n) if encoder_zeros is None
                   else _finite_vector("encoder_zeros", encoder_zeros, n))
        model_z = (np.zeros(n) if model_zeros is None
                   else _finite_vector("model_zeros", model_zeros, n))
        lower = (np.full(n, -np.inf) if lower_limits is None
                 else np.asarray(lower_limits, dtype=np.float64).reshape(-1))
        upper = (np.full(n, np.inf) if upper_limits is None
                 else np.asarray(upper_limits, dtype=np.float64).reshape(-1))
        if lower.size != n or upper.size != n or np.any(lower > upper):
            raise ValueError("lower_limits/upper_limits must match the "
                             "group size with lower <= upper")
        mapping = JointMapping(
            names=tuple(grp.joint_names),
            directions=directions,
            encoder_zeros=encoder,
            model_zeros=model_z,
            lower_limits=lower,
            upper_limits=upper,
        )
        grp._mapping = mapping
        self._rebot_joint_mapping = mapping
        self._rebot_joint_mapping_installed = True
        self._joint_mapping_internal = True
        index = {jc.name: i for i, jc in enumerate(self._all_joints)}
        self._joint_mapping_indices = [index[name] for name in mapping.names]
        return mapping

    def __getattr__(self, name: str) -> any:
        if name.startswith("_"):
            raise AttributeError(name)
        if name in self._groups:
            return self._groups[name]
        raise AttributeError(name)

    # ── 手动添加组 ────────────────────────────────────────────────────

    def add_group(self, name: str, joint_names: List[str]) -> JointGroup:
        if name in self._groups:
            raise ValueError(f"组 {name!r} 已存在")
        limits = None
        if self._gripper_limits is not None:
            limits = {n: self._gripper_limits for n in joint_names
                      if n == "gripper"}
        g = JointGroup(
            name=name,
            joint_names=joint_names,
            all_joints=self._all_joints,
            motor_map=self._motor_map,
            ctrl_map=self._ctrl_map,
            position_limits=limits or None,
        )
        self._groups[name] = g
        return g

    # ── 全局使能 / 失能 ────────────────────────────────────────────────

    def enable_all(self) -> None:
        try:
            for group in self._groups.values():
                group.enable()
        except Exception as enable_error:
            try:
                self.disable_all()
            except Exception as disable_error:
                raise CallError(f"enable_all failed: {enable_error}; disable unconfirmed: {disable_error}") from enable_error
            raise

    def disable_all(self) -> None:
        errors: List[str] = []
        for g in self._groups.values():
            try:
                g.disable()
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            raise CallError("disable_all failed: " + "; ".join(errors))

    # ── 零点 ────────────────────────────────────────────────────────────

    def set_zero(
        self,
        confirm: bool = False,
        poll_max: int = 200,
        poll_interval: float = 0.05,
        readback_tol_rad: float = 0.05,
    ) -> None:
        """Set current position as zero for all joints incl. gripper.

        Destructive: clears calibration. Requires confirm=True.
        Aborts if a motor does not confirm disabled (status_code == 0),
        and verifies readback position is ~0 after setting.
        """
        if not confirm:
            raise ValueError(
                "set_zero clears calibration for all joints incl. gripper; "
                "pass confirm=True to proceed"
            )
        self.disable_all()
        time.sleep(0.3)
        for jc in self._all_joints:
            disabled = False
            for _ in range(poll_max):
                for m in self._motor_map.values():
                    try:
                        m.request_feedback()
                    except Exception:
                        pass
                for ctrl in self._ctrl_map.values():
                    try:
                        ctrl.poll_feedback_once()
                    except Exception:
                        pass
                st = self._motor_map[jc.name].get_state()
                if st is not None and st.status_code == 0:
                    disabled = True
                    break
                time.sleep(poll_interval)
            if not disabled:
                raise RuntimeError(
                    f"[set_zero] {jc.name}: disabled state not confirmed; aborted, zero not set"
                )
            self._motor_map[jc.name].set_zero_position()
            time.sleep(0.1)
            verified = False
            last_pos = None
            for _ in range(poll_max):
                try:
                    self._motor_map[jc.name].request_feedback()
                except Exception:
                    pass
                for ctrl in self._ctrl_map.values():
                    try:
                        ctrl.poll_feedback_once()
                    except Exception:
                        pass
                st = self._motor_map[jc.name].get_state()
                if st is not None:
                    last_pos = st.pos
                    if abs(st.pos) <= readback_tol_rad:
                        verified = True
                        break
                time.sleep(poll_interval)
            if not verified:
                raise RuntimeError(
                    f"[set_zero] {jc.name}: readback pos={last_pos} not within "
                    f"{readback_tol_rad} rad of zero"
                )

    # ── 全局状态读取 ───────────────────────────────────────────────────

    def _poll_state(self, request_feedback: bool) -> None:
        if request_feedback:
            for m in self._motor_map.values():
                try:
                    m.request_feedback()
                except Exception:
                    pass
        for ctrl in self._ctrl_map.values():
            try:
                ctrl.poll_feedback_once()
            except Exception:
                pass

    def read_joint_states(self, *, refresh: bool = True) -> dict[str, MotorState | None]:
        """Read the latest per-motor samples. Missing feedback is represented by None."""
        if not self.connected:
            raise RuntimeError("Connect the arm before reading joint states")
        if refresh:
            self._poll_state(request_feedback=True)
        return {
            name: self._motor_map[name].get_state()
            for name in self.joint_names
        }

    def get_state(
        self,
        request_feedback: bool = True,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Read complete, recent feedback or raise if any motor sample is invalid."""
        self._poll_state(request_feedback)
        states = [_checked_motor_state(self._motor_map[jc.name], jc.name)
                  for jc in self._all_joints]
        pos = np.array([state.pos for state in states], dtype=np.float64)
        vel = np.array([state.vel for state in states], dtype=np.float64)
        torq = np.array([state.torq for state in states], dtype=np.float64)
        if getattr(self, "_joint_mapping_internal", False):
            mapping = self._rebot_joint_mapping
            idx = self._joint_mapping_indices
            pos[idx] = mapping.motor_to_model_positions(pos[idx])
            vel[idx] = mapping.motor_to_model_vectors(vel[idx])
            torq[idx] = mapping.motor_to_model_vectors(torq[idx])
        return pos, vel, torq

    def get_positions(self) -> np.ndarray:
        return self.get_state()[0]

    def get_velocities(self) -> np.ndarray:
        return self.get_state()[1]

    def get_torques(self) -> np.ndarray:
        return self.get_state()[2]

    # ── 生命周期 ────────────────────────────────────────────────────────

    def disconnect(self) -> None:
        if not self._connected:
            return
        self.stop_control_loop()
        if self.control_loop_active:
            raise RuntimeError("Cannot disconnect while the control loop is still running")
        errors = []
        try:
            self.disable_all()
        except Exception as exc:
            errors.append(f"disable_all: {exc}")
        try:
            time.sleep(0.5)
            for vendor, ctrl in self._ctrl_map.items():
                try:
                    ctrl.shutdown()
                except Exception as exc:
                    errors.append(f"shutdown {vendor}: {exc}")
                time.sleep(0.1)
        finally:
            errors.extend(self._close_handles())
            self._connected = False
        if errors:
            raise CallError("disconnect failed: " + "; ".join(errors))

    def estop(self) -> None:
        """Stop the control loop first, then disable every motor (P0-6)."""
        self._estopped = True
        self._running = False
        errors: List[str] = []
        t = getattr(self, "_ctrl_thread", None)
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=5.0)
            if t.is_alive():
                errors.append("control loop did not stop within 5 s")
        try:
            self.disable_all()
        except Exception as exc:
            errors.append(f"disable_all: {exc}")
        if errors:
            raise CallError("estop: " + "; ".join(errors))

    def reconnect(
        self,
        init_delay: float = 1.0,
        post_setup_delay: float = 0.5,
    ) -> None:
        self.disconnect()
        time.sleep(init_delay)
        self._connect(motor_setup_delay=0.05)
        self._build_groups()
        time.sleep(post_setup_delay)
        print("[reconnect] 控制器和电机已重新初始化")

    # ── 控制循环 ────────────────────────────────────────────────────────

    def start_control_loop(
        self,
        control_fn: Callable[["RebotArm", float], None],
        rate: Optional[float] = None,
    ) -> None:
        if self.control_loop_active:
            raise RuntimeError("控制循环已在运行，请先调用 stop_control_loop()")
        if not self._connected:
            raise RuntimeError("Connect the arm before starting the control loop")
        effective_rate = rate if rate is not None else self._rate
        if not math.isfinite(float(effective_rate)) or float(effective_rate) <= 0:
            raise ValueError("control loop rate must be finite and positive")
        self._control_loop_error = None
        self._estopped = False
        self._running = True
        self._ctrl_rate = float(effective_rate)
        self._ctrl_fn = control_fn
        self._ctrl_thread = threading.Thread(
            target=self._control_loop_impl,
            name="rebotarm-control-loop",
            daemon=True,
        )
        self._ctrl_thread.start()

    def _control_loop_impl(self) -> None:
        dt = 1.0 / self._ctrl_rate
        while self._running:
            t0 = time.perf_counter()
            try:
                self._ctrl_fn(self, dt)
            except Exception as exc:
                # Never leave motors enabled on a dead loop (P0-6):
                # record the fault, stop, and disable everything.
                self._control_loop_error = exc
                self._running = False
                _LOG.exception("control loop callback failed; disabling all motors")
                try:
                    self.disable_all()
                except Exception as disable_error:
                    self._control_loop_error = CallError(
                        f"{exc}; motor disable unconfirmed: {disable_error}"
                    )
                    _LOG.exception("disable_all after control loop failure also failed")
                return
            elapsed = time.perf_counter() - t0
            sleep_time = dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    def stop_control_loop(self) -> None:
        self._running = False
        t = getattr(self, "_ctrl_thread", None)
        if t is not None and t.is_alive():
            t.join(timeout=5.0)

    # ── 上下文管理器 ───────────────────────────────────────────────────────

    def __enter__(self) -> "RebotArm":
        return self

    def __exit__(self, *args) -> None:
        self.disconnect()

    def __repr__(self) -> str:
        gs = ", ".join(f"{k}({g.num_joints}j)" for k, g in self._groups.items())
        return f"RebotArm({self._name!r}, [{gs}], rate={self._ctrl_rate}Hz)"
