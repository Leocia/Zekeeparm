"""Pure Python SDK controller for Zekeeparm (Damiao motors via zekeeparm_SDK).

Uses raw motor coordinates in radians (`[joint1..joint6, gripper]`), matching the
OpenPI LeRobot v2.1 dataset produced by `examples/zekeeparm/convert_zekeep_to_lerobot.py`.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Iterable

import numpy as np
import yaml

JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")
WORKSPACE_ROOT = Path(__file__).resolve().parents[5]
EMBODIED_SRC_DIR = WORKSPACE_ROOT / "src" / "zekeep_embodied" / "src"
DEFAULT_HARDWARE_YAML = WORKSPACE_ROOT / "src" / "zekeep_bringup" / "config" / "zekeep_hardware.yaml"


def load_motor_limits_rad(hardware_yaml: str | Path | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Load calibrated raw-motor hard limits (radians) from zekeep_hardware.yaml."""
    path = Path(hardware_yaml) if hardware_yaml is not None else DEFAULT_HARDWARE_YAML
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    model = data.get("default_model")
    overrides = ((data.get("models") or {}).get(model) or {}).get("overrides") or {}
    calibration = overrides.get("joint_calibration") or {}

    lowers: list[float] = []
    uppers: list[float] = []
    for name in JOINT_NAMES:
        entry = calibration.get(name)
        if not isinstance(entry, dict):
            raise ValueError(f"Missing joint_calibration entry for {name!r} in {path}")
        direction = float(entry["direction"])
        gear_ratio = float(entry["gear_ratio"])
        encoder_zero = float(entry["encoder_zero"])
        ros_zero = float(entry["ros_zero"])
        hard_lower = float(entry["hard_lower"])
        hard_upper = float(entry["hard_upper"])
        if direction not in (-1.0, 1.0) or gear_ratio <= 0.0 or hard_lower >= hard_upper:
            raise ValueError(f"Invalid joint_calibration for {name!r} in {path}")

        def ros_to_motor(val: float) -> float:
            return (val - ros_zero) / (direction * gear_ratio) + encoder_zero

        b0, b1 = ros_to_motor(hard_lower), ros_to_motor(hard_upper)
        lo, hi = min(b0, b1), max(b0, b1)
        if not (math.isfinite(lo) and math.isfinite(hi)):
            raise ValueError(f"Non-finite motor limits for {name!r} in {path}")
        lowers.append(lo)
        uppers.append(hi)

    return np.asarray(lowers, dtype=np.float64), np.asarray(uppers, dtype=np.float64)


class ZekeepController:
    """Drop-in single-arm controller matching Y1Controller's interface for OpenPI inference."""

    def __init__(
        self,
        name: str = "right_arm",
        *,
        hw_yaml: str | None = None,
        hardware_limits_yaml: str | Path | None = None,
        arm=None,
    ) -> None:
        self.name = name
        self.hw_yaml = hw_yaml
        self.hardware_limits_yaml = hardware_limits_yaml
        self.arm = arm
        self.lower_limits, self.upper_limits = load_motor_limits_rad(hardware_limits_yaml)
        if str(EMBODIED_SRC_DIR) not in sys.path:
            sys.path.insert(0, str(EMBODIED_SRC_DIR))
        from zekeep_embodied.gripper_guard import GripperStallGuard, read_arm_state_fresh

        self._read_arm_state_fresh = read_arm_state_fresh
        self.gripper_guard = GripperStallGuard.from_hardware_yaml(hardware_limits_yaml)
        self._started = False

    def set_up(self, can: str | None = None, *, enable_arm: bool = True, teleop: bool = False) -> None:
        del can, teleop
        if self.arm is None:
            from zekeeparm_SDK.actuator import RebotArm

            self.arm = RebotArm(self.hw_yaml)

        self.arm.connect()
        if not self.arm.arm.mode_pos_vel():
            self.arm.disconnect()
            raise RuntimeError("Failed to switch Zekeeparm arm group to POS_VEL mode")
        if self.arm.has_gripper and not self.gripper_guard.configure_arm(self.arm):
            self.arm.disconnect()
            raise RuntimeError("Failed to switch Zekeeparm gripper group to MIT mode")
        if enable_arm:
            self.arm.enable_all()
        self._started = True

    def get_state(self) -> dict[str, np.ndarray | float]:
        if self.arm is None:
            raise RuntimeError("ZekeepController is not set up")
        if hasattr(self.arm, "get_state"):
            positions, _, _ = self._read_arm_state_fresh(self.arm)
        else:
            positions = np.asarray(self.arm.get_positions(), dtype=np.float64)
        if positions.shape[0] < 7:
            raise RuntimeError(f"Expected 7 joint positions, got shape {positions.shape}")
        return {
            "joint_position": positions[:6].copy(),
            "gripper": float(positions[6]),
        }

    def clip_arm_target(self, joint_position: Iterable[float]) -> np.ndarray:
        target = np.asarray(list(joint_position), dtype=np.float64)
        if target.shape != (6,) or not np.isfinite(target).all():
            raise ValueError(f"Expected 6 finite arm joint targets (rad), got {target}")
        return np.clip(target, self.lower_limits[:6], self.upper_limits[:6])

    def clip_gripper_target(self, gripper: float) -> float:
        value = float(gripper)
        if not math.isfinite(value):
            raise ValueError(f"Expected finite gripper target (rad), got {gripper}")
        return float(np.clip(value, self.lower_limits[6], self.upper_limits[6]))

    def set_joint_position(self, joint_position: Iterable[float]) -> np.ndarray:
        if self.arm is None:
            raise RuntimeError("ZekeepController is not set up")
        clipped = self.clip_arm_target(joint_position)
        self.arm.arm.send_pos_vel(clipped)
        return clipped

    def set_gripper(self, gripper: float) -> float:
        if self.arm is None:
            raise RuntimeError("ZekeepController is not set up")
        clipped = self.clip_gripper_target(gripper)
        if self.arm.has_gripper:
            self.gripper_guard.send(self.arm, clipped)
        return clipped

    def stop(self) -> None:
        if self.arm is None or not self._started:
            return
        try:
            self.arm.disconnect()
        finally:
            self._started = False
