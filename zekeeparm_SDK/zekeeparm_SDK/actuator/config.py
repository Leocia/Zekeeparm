"""Hardware configuration loading and model<->motor coordinate mapping."""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
import yaml

from .._paths import ASSET_ROOT

_CFG_DIR = ASSET_ROOT / "config"


def _resolve_hw_cfg_path(hw_yaml: str | None = None) -> Path:
    if hw_yaml is None:
        hw_yaml = "rebotarm_dm.yaml"

    p = Path(hw_yaml)
    if p.is_absolute():
        return p
    path = _CFG_DIR / hw_yaml
    if path.exists():
        return path
    raise FileNotFoundError(f"hardware config not found: {path}")


@dataclass
class JointCfg:
    name: str
    motor_id: int
    feedback_id: int
    model: str
    vendor: str = "damiao"
    kp: float = 0.0
    kd: float = 0.0
    vel_kp: float = 0.0
    vel_ki: float = 0.0
    pos_kp: float = 0.0
    pos_ki: float = 0.0
    vlim: float = 0.0
    model_direction: float = 1.0


def load_cfg(hw_yaml: str | None = None) -> dict:
    hw_path = _resolve_hw_cfg_path(hw_yaml)

    with open(hw_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    joints = []
    for j in data.get("joints", []):
        mc = j.get("MIT", {})
        pc = j.get("POS_VEL", {})
        direction = float(j.get("model_direction", 1.0))
        if direction not in (-1.0, 1.0):
            raise ValueError(f"{j['name']} model_direction must be -1 or 1")
        joints.append(
            JointCfg(
                name=j["name"],
                model_direction=direction,
                motor_id=int(j["motor_id"]),
                feedback_id=int(j["feedback_id"]),
                model=str(j.get("model", "4340P")),
                vendor=str(j.get("vendor", "damiao")).lower(),
                kp=float(mc.get("kp", 0.0)),
                kd=float(mc.get("kd", 0.0)),
                vel_kp=float(pc.get("vel_kp", 0.0)),
                vel_ki=float(pc.get("vel_ki", 0.0)),
                pos_kp=float(pc.get("pos_kp", 0.0)),
                pos_ki=float(pc.get("pos_ki", 0.0)),
                vlim=float(pc.get("vlim", 2.0)),
            )
        )

    gripper_limits = None
    gripper_cfg = data.get("gripper") or {}
    limits_cfg = gripper_cfg.get("position_limits") or {}
    if limits_cfg:
        close = float(limits_cfg.get("close", 0.0))
        open_ = float(limits_cfg.get("open", 1.30))
        if not (
            math.isfinite(close)
            and math.isfinite(open_)
            and 0.0 <= close < open_ <= 1.30
        ):
            raise ValueError(
                "gripper.position_limits must satisfy 0 <= close < open <= 1.30"
            )
        # Actuator-level hard cap is on magnitude: callers use both sign
        # conventions (end-pose layer 0..open, grasp driver -open..0).
        # The end-pose layer keeps its own [0, open] target check.
        gripper_limits = (-open_, open_)

    return {
        "name": data.get("name", "reBotArm"),
        "channel": data.get("channel", "/dev/ttyACM0"),
        "rate": float(data.get("rate", 500.0)),
        "groups": data.get("groups", {}),
        "joints": joints,
        "gripper_limits": gripper_limits,
    }


def _finite_vector(label: str, values, n: int) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float64).reshape(-1)
    if arr.size != n:
        raise ValueError(f"{label} must contain {n} values, got {arr.size}")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{label} must contain only finite values")
    return arr


@dataclass(frozen=True)
class JointMapping:
    """Model <-> motor coordinate mapping for one joint group.

    model = direction * (motor - encoder_zero) + model_zero
    Installed via :meth:`RebotArm.set_joint_mapping`; once installed, the
    group's send/get methods and ``RebotArm.get_state`` speak model
    coordinates and convert at the motor boundary. ``read_joint_states``
    always returns raw motor feedback.
    """

    names: tuple
    directions: np.ndarray
    encoder_zeros: np.ndarray
    model_zeros: np.ndarray
    lower_limits: np.ndarray
    upper_limits: np.ndarray

    def motor_to_model_positions(self, values) -> np.ndarray:
        motor = _finite_vector("motor positions", values, len(self.names))
        return self.directions * (motor - self.encoder_zeros) + self.model_zeros

    def model_to_motor_positions(self, values) -> np.ndarray:
        model = _finite_vector("model positions", values, len(self.names))
        bad = np.flatnonzero(
            (model < self.lower_limits) | (model > self.upper_limits)
        )
        if bad.size:
            i = int(bad[0])
            raise ValueError(
                f"{self.names[i]} target {model[i]:.4f} outside "
                f"[{self.lower_limits[i]:.4f}, {self.upper_limits[i]:.4f}]"
            )
        return (model - self.model_zeros) / self.directions + self.encoder_zeros

    def motor_to_model_vectors(self, values) -> np.ndarray:
        return self.directions * _finite_vector(
            "motor vectors", values, len(self.names)
        )

    def model_to_motor_vectors(self, values) -> np.ndarray:
        return (
            _finite_vector("model vectors", values, len(self.names))
            / self.directions
        )
