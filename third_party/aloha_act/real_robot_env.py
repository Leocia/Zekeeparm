"""Pure Python SDK RealRobotEnv for Zekeeparm (no ROS 2 required).

Uses `zekeeparm_SDK.actuator.RebotArm` (raw motor radians, 7D) and reuses
`src/zekeep_embodied/configs/record.yaml` dual cameras (wrist Orbbec + global C100).
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import time
from typing import Union

import numpy as np
import yaml

from task_config import TASK_CONFIGS

WORKSPACE_ROOT = Path(__file__).resolve().parents[2]
EMBODIED_SRC_DIR = WORKSPACE_ROOT / "src" / "zekeep_embodied" / "src"
DEFAULT_RECORD_YAML = WORKSPACE_ROOT / "src" / "zekeep_embodied" / "configs" / "record.yaml"
DEFAULT_HARDWARE_YAML = WORKSPACE_ROOT / "src" / "zekeep_bringup" / "config" / "zekeep_hardware.yaml"

JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")
CAMERA_NAME_TO_RECORD_KEY = {
    "cam_high": "global",
    "cam_front": "global",
    "cam_right_wrist": "wrist",
    "global": "global",
    "wrist": "wrist",
}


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


class RealRobotEnv:
    def __init__(
        self,
        args: dict,
        *,
        arm=None,
        cameras: dict | None = None,
        hardware_limits_yaml: str | Path | None = None,
    ):
        self.task_config = TASK_CONFIGS[args["task_name"]]
        if self.task_config["state_dim"] != 7:
            raise ValueError(
                f"Zekeeparm pure-SDK RealRobotEnv supports 7D single arm, got state_dim={self.task_config['state_dim']}"
            )
        self.camera_names = list(self.task_config["camera_names"])
        self.lower_limits, self.upper_limits = load_motor_limits_rad(hardware_limits_yaml)
        if str(EMBODIED_SRC_DIR) not in sys.path:
            sys.path.insert(0, str(EMBODIED_SRC_DIR))
        from zekeep_embodied.gripper_guard import GripperStallGuard, read_arm_state_fresh

        self._read_arm_state_fresh = read_arm_state_fresh
        self.gripper_guard = GripperStallGuard.from_hardware_yaml(hardware_limits_yaml)
        self.arm = arm
        self.cameras: dict = {}
        self._arm_started = False

        if self.arm is None:
            from zekeeparm_SDK.actuator import RebotArm

            self.arm = RebotArm(args.get("hw_yaml"))
        self.arm.connect()
        if not self.arm.arm.mode_pos_vel():
            self.arm.disconnect()
            raise RuntimeError("Failed to switch Zekeeparm arm group to POS_VEL mode")
        if self.arm.has_gripper and not self.gripper_guard.configure_arm(self.arm):
            self.arm.disconnect()
            raise RuntimeError("Failed to switch Zekeeparm gripper group to MIT mode")
        self.arm.enable_all()
        self._arm_started = True

        if cameras is not None:
            self.cameras = dict(cameras)
        else:
            try:
                self._init_cameras(args.get("record_config"))
            except BaseException:
                self.stop()
                raise

    def _init_cameras(self, record_config: str | None) -> None:
        if str(EMBODIED_SRC_DIR) not in sys.path:
            sys.path.insert(0, str(EMBODIED_SRC_DIR))
        from zekeep_embodied.cameras import Camera

        cfg_path = Path(record_config).expanduser().resolve() if record_config else DEFAULT_RECORD_YAML
        data = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
        cameras_cfg = data.get("cameras") or {}

        for cam_name in self.camera_names:
            key = CAMERA_NAME_TO_RECORD_KEY.get(cam_name, cam_name)
            if key not in cameras_cfg:
                self.stop()
                raise KeyError(
                    f"Camera {cam_name!r} (mapped to {key!r}) not found in {cfg_path}; "
                    f"available: {sorted(cameras_cfg)}"
                )
            self.cameras[cam_name] = Camera(cameras_cfg[key], cfg_path.parent)
            print(f"Started Zekeeparm camera: {cam_name} -> {key} ({cameras_cfg[key].get('type')})")

    def get_observation(self):
        import cv2

        if hasattr(self.arm, "get_state"):
            positions, _, _ = self._read_arm_state_fresh(self.arm)
        else:
            positions = np.asarray(self.arm.get_positions(), dtype=np.float64)
        if positions.shape[0] < 7:
            raise RuntimeError(f"Expected 7 joint positions, got shape {positions.shape}")

        image_list = []
        for cam_name in self.camera_names:
            cam = self.cameras[cam_name]
            try:
                bgr, _, _ = cam.snapshot()
            except RuntimeError as exc:
                if "has not produced a frame" in str(exc):
                    print(f"not receive {cam_name} image data")
                    return None
                raise
            image_list.append(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))

        return {
            "state": positions[:7].copy(),
            "images": image_list,
        }

    def clip_action(self, action: Union[list, np.ndarray]) -> np.ndarray:
        arr = np.asarray(action, dtype=np.float64).reshape(-1)
        if arr.shape[0] < 7 or not np.isfinite(arr[:7]).all():
            raise ValueError(f"Expected 7 finite joint targets (rad), got {arr}")
        return np.clip(arr[:7], self.lower_limits, self.upper_limits)

    def step(self, action: Union[list, np.ndarray]):
        clipped = self.clip_action(action)
        self.arm.arm.send_pos_vel(clipped[:6])
        if self.arm.has_gripper:
            self.gripper_guard.send(self.arm, float(clipped[6]))
        return clipped

    def stop(self):
        for cam in self.cameras.values():
            try:
                cam.close()
            except BaseException:
                pass
        self.cameras.clear()

        if self.arm is not None and self._arm_started:
            try:
                self.arm.disconnect()
            finally:
                self._arm_started = False

    def destroy(self):
        self.stop()
