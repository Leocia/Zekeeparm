"""Per-group actuator controllers (JointGroup and NoOpGroup)."""
from __future__ import annotations

import logging
import math
import time
from typing import Dict, List, Optional

import numpy as np
from motorbridge import CallError, Controller, Mode

from .config import JointCfg, JointMapping, _finite_vector

_LOG = logging.getLogger(__name__)

# Same freshness bound used by the ROS MIT feedback guard.
_MAX_FEEDBACK_AGE_S = 0.10


class StaleMotorFeedbackError(RuntimeError):
    def __init__(self, joint_name: str):
        self.joint_name = joint_name
        super().__init__(f"{joint_name}: stale motor feedback")


def _checked_motor_state(motor, name):
    snapshot = motor.get_state_snapshot()
    if snapshot is None or snapshot.state is None:
        raise RuntimeError(f"{name}: no motor feedback")
    state = snapshot.state
    if not 0.0 <= snapshot.feedback_age_s <= _MAX_FEEDBACK_AGE_S:
        raise StaleMotorFeedbackError(name)
    if not all(math.isfinite(value) for value in (state.pos, state.vel, state.torq)):
        raise RuntimeError(f"{name}: invalid motor feedback")
    return state


class NoOpGroup:
    """当配置中不存在 gripper 组时的空实现。

    所有属性和方法与 JointGroup 接口兼容，但不对电机发送任何指令，
    方便用户代码在有/无夹爪时共用同一套逻辑，无需条件判断。
    """

    name: str = "gripper"
    _mode: str = "mit"

    @property
    def num_joints(self) -> int:
        return 0

    @property
    def joint_names(self) -> List[str]:
        return []

    @property
    def mode(self) -> str:
        return self._mode

    def enable(self) -> None:
        pass

    def disable(self) -> None:
        pass

    def mode_mit(self, kp=None, kd=None) -> bool:
        self._mode = "mit"
        return True

    def mode_pos_vel(self, vlim=None, *, reuse_verified_gains: bool = False) -> bool:
        self._mode = "pos_vel"
        return True

    def mode_vel(self) -> bool:
        self._mode = "vel"
        return True

    def send_mit(self, pos, vel=None, kp=None, kd=None, tau=None) -> None:
        pass

    def send_pos_vel(self, pos, vlim=None) -> None:
        pass

    def send_vel(self, vel) -> None:
        pass

    def get_positions(self, request_feedback: bool = True) -> np.ndarray:
        return np.array([], dtype=np.float64)

    def get_velocities(self, request_feedback: bool = True) -> np.ndarray:
        return np.array([], dtype=np.float64)

    def __repr__(self) -> str:
        return "NoOpGroup(gripper, no actuator)"


class JointGroup:
    """一组关节的独立控制器。

    每组拥有独立的控制模式（MIT / POS_VEL）、PID 参数和电机列表，
    可单独使能、切换模式、发送命令。

    由 RebotArm 通过 __getattr__ 代理访问，例如 arm.arm / arm.gripper。
    组内关节数量、顺序由配置决定。
    """

    def __init__(
        self,
        name: str,
        joint_names: List[str],
        all_joints: List[JointCfg],
        motor_map: Dict[str, any],
        ctrl_map: Dict[str, Controller],
        position_limits: Optional[Dict[str, tuple]] = None,
    ) -> None:
        self.name = name
        self._jn: List[str] = joint_names
        self._jcfgs: List[JointCfg] = [
            next(j for j in all_joints if j.name == n) for n in joint_names
        ]
        self._mm: Dict[str, any] = motor_map
        self._cm: Dict[str, Controller] = ctrl_map
        self._mode: str = "mit"
        self._mit_kp: np.ndarray = np.array([j.kp for j in self._jcfgs], dtype=np.float64)
        self._mit_kd: np.ndarray = np.array([j.kd for j in self._jcfgs], dtype=np.float64)
        self._pv_vlim: np.ndarray = np.array([j.vlim for j in self._jcfgs], dtype=np.float64)
        # Hard per-joint position caps in command coordinates (gripper).
        self._position_limits: Dict[str, tuple] = dict(position_limits or {})
        # Installed by RebotArm.set_joint_mapping; None = raw motor coords.
        self._mapping: Optional[JointMapping] = None

    @property
    def num_joints(self) -> int:
        return len(self._jn)

    @property
    def joint_names(self) -> List[str]:
        return list(self._jn)

    @property
    def mode(self) -> str:
        return self._mode

    def _motor(self, jc: JointCfg):
        motor = self._mm.get(jc.name)
        if motor is None:
            raise RuntimeError(
                f"[{self.name}] joint {jc.name} is not connected; "
                "call connect() before enable/disable/send"
            )
        return motor

    def enable(self) -> None:
        """Enable only this group's motors, one by one. Raises on failure."""
        errors: List[str] = []
        for jc in self._jcfgs:
            try:
                self._motor(jc).enable()
            except Exception as e:
                errors.append(f"{jc.name}: {e}")
            time.sleep(0.01)
        if errors:
            try:
                self.disable()
            except Exception as rollback_error:
                errors.append(f"disable unconfirmed: {rollback_error}")
            raise CallError(f"[{self.name}/enable] {'; '.join(errors)}")

    def disable(self) -> None:
        """Disable only this group's motors, one by one. Raises on failure."""
        errors: List[str] = []
        for jc in self._jcfgs:
            try:
                self._motor(jc).disable()
            except Exception as e:
                errors.append(f"{jc.name}: {e}")
            time.sleep(0.01)
        if errors:
            raise CallError(f"[{self.name}/disable] {'; '.join(errors)}")

    def _write_pv_params(self, jc: JointCfg, *, reuse_verified_gains: bool = False) -> bool:
        """Verify the configured POS_VEL gains, writing them when needed."""
        m = self._mm[jc.name]
        if jc.vendor == "robstride":
            params = [
                (0x7017, jc.vlim),
                (0x701F, jc.vel_kp),
                (0x7020, jc.vel_ki),
                (0x701E, jc.pos_kp),
            ]
            write = m.robstride_write_param_f32
            read = m.robstride_get_param_f32
        elif jc.vendor == "damiao":
            # RID 25/26/27/28 = KP_ASR/KI_ASR/KP_APR/KI_APR.
            params = [
                (25, jc.vel_kp),
                (26, jc.vel_ki),
                (27, jc.pos_kp),
                (28, jc.pos_ki),
            ]
            write = m.write_register_f32
            read = m.get_register_f32
        else:
            _LOG.error(
                "[%s/pv_params/%s] vendor %r has no POS_VEL register "
                "interface; refusing to claim success",
                self.name,
                jc.name,
                jc.vendor,
            )
            return False

        def matches(actual, value):
            return (
                isinstance(actual, (int, float))
                and math.isfinite(actual)
                and math.isclose(float(actual), float(value), rel_tol=1e-4, abs_tol=1e-7)
            )

        if reuse_verified_gains:
            try:
                if all(matches(read(rid, 50), value) for rid, value in params):
                    return True
            except CallError:
                # A quick read can time out. Fall back to writing and verifying the gains.
                pass

        try:
            for rid, value in params:
                try:
                    write(rid, float(value))
                except CallError as error:
                    if (
                        not reuse_verified_gains
                        or jc.vendor != "damiao"
                        or f"register {rid} write ack not received" not in str(error)
                    ):
                        raise
                    # A missing ACK does not establish whether the write took effect.
                    try:
                        actual = read(rid, 1000)
                    except CallError as read_error:
                        raise CallError(f"{error}; readback failed: {read_error}") from read_error
                    if not matches(actual, value):
                        raise CallError(f"{error}; readback {actual!r} != configured {value!r}") from error
                    _LOG.warning("[%s/pv_params/%s] %s; verified by readback", self.name, jc.name, error)
            for rid, value in params:
                actual = read(rid, 1000)
                if not matches(actual, value):
                    _LOG.error(
                        "[%s/pv_params/%s] register %s readback %r != "
                        "configured %r",
                        self.name,
                        jc.name,
                        rid,
                        actual,
                        value,
                    )
                    return False
            time.sleep(0.02)
            return True
        except Exception as e:
            _LOG.error("[%s/pv_params/%s] %s", self.name, jc.name, e)
            return False

    def mode_mit(
        self,
        kp: Optional[np.ndarray] = None,
        kd: Optional[np.ndarray] = None,
    ) -> bool:
        n = self.num_joints
        new_kp = self._mit_kp if kp is None else _finite_vector("kp", kp, n)
        new_kd = self._mit_kd if kd is None else _finite_vector("kd", kd, n)
        if np.any(new_kp < 0) or np.any(new_kd < 0):
            raise ValueError("MIT kp/kd must be non-negative")
        ok = True
        for jc in self._jcfgs:
            try:
                self._motor(jc).ensure_mode(Mode.MIT, 1000)
            except Exception as e:
                _LOG.error("[%s/mode_mit/%s] %s", self.name, jc.name, e)
                ok = False
            time.sleep(0.05)
        time.sleep(0.2)
        if ok:
            self._mit_kp, self._mit_kd = new_kp, new_kd
            self._mode = "mit"
        return ok

    def mode_pos_vel(
        self,
        vlim: Optional[np.ndarray] = None,
        *,
        reuse_verified_gains: bool = False,
    ) -> bool:
        new_vlim = (
            self._pv_vlim
            if vlim is None
            else _finite_vector("vlim", vlim, self.num_joints)
        )
        if np.any(new_vlim <= 0):
            raise ValueError("POS_VEL vlim must be positive")
        ok = True
        for jc in self._jcfgs:
            if not self._write_pv_params(jc, reuse_verified_gains=reuse_verified_gains):
                ok = False
                continue
            try:
                self._motor(jc).ensure_mode(Mode.POS_VEL, 1000)
            except Exception as e:
                _LOG.error("[%s/mode_pos_vel/%s] %s", self.name, jc.name, e)
                ok = False
            time.sleep(0.05)
        time.sleep(0.2)
        if ok:
            self._pv_vlim = new_vlim
            self._mode = "pos_vel"
        return ok

    def mode_vel(self) -> bool:
        ok = True
        for jc in self._jcfgs:
            try:
                self._motor(jc).ensure_mode(Mode.VEL, 1000)
            except Exception as e:
                _LOG.error("[%s/mode_vel/%s] %s", self.name, jc.name, e)
                ok = False
            time.sleep(0.05)
        time.sleep(0.2)
        if ok:
            self._mode = "vel"
        return ok

    def _check_position_limits(self, pos: np.ndarray) -> None:
        for i, jc in enumerate(self._jcfgs):
            limits = self._position_limits.get(jc.name)
            if limits is not None and not limits[0] <= pos[i] <= limits[1]:
                raise ValueError(
                    f"{jc.name} target {pos[i]:.4f} outside "
                    f"[{limits[0]:.4f}, {limits[1]:.4f}] rad"
                )

    def _send_all(self, label: str, send_one) -> None:
        errors: List[str] = []
        for i, jc in enumerate(self._jcfgs):
            try:
                send_one(i, self._motor(jc))
            except Exception as e:
                errors.append(f"{jc.name}: {e}")
        if errors:
            raise CallError(f"[{self.name}/{label}] {'; '.join(errors)}")

    def send_mit(
        self,
        pos: np.ndarray,
        vel: Optional[np.ndarray] = None,
        kp: Optional[np.ndarray] = None,
        kd: Optional[np.ndarray] = None,
        tau: Optional[np.ndarray] = None,
    ) -> None:
        n = self.num_joints
        pos = _finite_vector("pos", pos, n)
        vel = np.zeros(n) if vel is None else _finite_vector("vel", vel, n)
        tau = np.zeros(n) if tau is None else _finite_vector("tau", tau, n)
        kp = self._mit_kp if kp is None else _finite_vector("kp", kp, n)
        kd = self._mit_kd if kd is None else _finite_vector("kd", kd, n)
        if np.any(kp < 0) or np.any(kd < 0):
            raise ValueError("MIT kp/kd must be non-negative")
        self._check_position_limits(pos)
        if self._mapping is not None:
            pos = self._mapping.model_to_motor_positions(pos)
            vel = self._mapping.model_to_motor_vectors(vel)
            tau = self._mapping.model_to_motor_vectors(tau)
        self._send_all(
            "send_mit",
            lambda i, m: m.send_mit(
                float(pos[i]),
                float(vel[i]),
                float(kp[i]),
                float(kd[i]),
                float(tau[i]),
            ),
        )

    def send_pos_vel(
        self,
        pos: np.ndarray,
        vlim: Optional[np.ndarray] = None,
    ) -> None:
        n = self.num_joints
        pos = _finite_vector("pos", pos, n)
        vlim = self._pv_vlim if vlim is None else _finite_vector("vlim", vlim, n)
        if np.any(vlim <= 0) or np.any(vlim > self._pv_vlim + 1e-12):
            raise ValueError(
                "POS_VEL vlim must be positive and no greater than the "
                "configured per-joint vlim"
            )
        self._check_position_limits(pos)
        if self._mapping is not None:
            pos = self._mapping.model_to_motor_positions(pos)
            vlim = np.abs(self._mapping.model_to_motor_vectors(vlim))
        self._send_all(
            "send_pos_vel",
            lambda i, m: m.send_pos_vel(float(pos[i]), float(vlim[i])),
        )

    def send_vel(self, vel: np.ndarray) -> None:
        vel = _finite_vector("vel", vel, self.num_joints)
        if np.any(np.abs(vel) > self._pv_vlim + 1e-12):
            raise ValueError(
                "velocity magnitude exceeds the configured per-joint vlim"
            )
        if self._mapping is not None:
            vel = self._mapping.model_to_motor_vectors(vel)
        self._send_all("send_vel", lambda i, m: m.send_vel(float(vel[i])))

    def _request_feedback(self) -> None:
        vendors = set()
        for jc in self._jcfgs:
            try:
                self._motor(jc).request_feedback()
            except Exception:
                pass
            vendors.add(jc.vendor)
        for vendor in vendors:
            try:
                self._cm[vendor].poll_feedback_once()
            except Exception:
                pass

    def _read_feedback(self, request_feedback: bool = True):
        if request_feedback:
            self._request_feedback()
        return [_checked_motor_state(self._motor(jc), jc.name) for jc in self._jcfgs]

    def get_positions(self, request_feedback: bool = True) -> np.ndarray:
        pos = np.array([state.pos for state in self._read_feedback(request_feedback)], dtype=np.float64)
        if self._mapping is not None:
            pos = self._mapping.motor_to_model_positions(pos)
        return pos

    def get_velocities(self, request_feedback: bool = True) -> np.ndarray:
        vel = np.array([state.vel for state in self._read_feedback(request_feedback)], dtype=np.float64)
        if self._mapping is not None:
            vel = self._mapping.motor_to_model_vectors(vel)
        return vel

    def __repr__(self) -> str:
        return f"JointGroup({self.name!r}, joints={self.num_joints}, mode={self._mode})"
