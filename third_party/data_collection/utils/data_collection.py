"""Zekeeparm + IMETA-compatible HDF5 data collectors.

Supports:
  - `zekeep_master_slave`: pure Python SDK (Zhongling leader + Zekeeparm RebotArm + record.yaml dual cameras)
  - `zekeep_ros`: ROS 2 Humble observer for Zekeeparm driver/joystick + record.yaml dual cameras
  - `one_master` / `two_master` / `one_master_slave` / `two_master_slave`: upstream IMETA-Y1 ROS 2 mode
"""

from __future__ import annotations

import collections
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np
import yaml

from dataset.hdf5_dataset import H5Dataset
from utils.data_collection_cfg import DataCollectionCfg
from utils.key_handle import init_keyboard_listener

WORKSPACE_ROOT = Path(__file__).resolve().parents[3]
EMBODIED_SRC_DIR = WORKSPACE_ROOT / "src" / "zekeep_embodied" / "src"
TELEOP_SRC_DIR = WORKSPACE_ROOT / "src" / "zekeep_teleop" / "src"
DEFAULT_RECORD_YAML = WORKSPACE_ROOT / "src" / "zekeep_embodied" / "configs" / "record.yaml"
DEFAULT_HARDWARE_YAML = WORKSPACE_ROOT / "src" / "zekeep_bringup" / "config" / "zekeep_hardware.yaml"
DEFAULT_TELEOP_YAML = WORKSPACE_ROOT / "src" / "zekeep_teleop" / "configs" / "zhongling_b601_teleop.yaml"

JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")
LEADER_JOINT_NAMES = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_yaw",
    "wrist_roll",
    "gripper",
)
CAMERA_NAME_TO_RECORD_KEY = {
    "cam_high": "global",
    "cam_front": "global",
    "cam_right_wrist": "wrist",
    "global": "global",
    "wrist": "wrist",
}


def load_motor_calibration(hardware_yaml: str | Path | None = None) -> tuple[list[dict], np.ndarray, np.ndarray]:
    """Load joint_calibration entries and raw-motor hard limits (rad) from zekeep_hardware.yaml."""
    path = Path(hardware_yaml) if hardware_yaml is not None else DEFAULT_HARDWARE_YAML
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    model = data.get("default_model")
    overrides = ((data.get("models") or {}).get(model) or {}).get("overrides") or {}
    calibration = overrides.get("joint_calibration") or {}

    calibrations: list[dict] = []
    lowers: list[float] = []
    uppers: list[float] = []
    for name in JOINT_NAMES:
        entry = calibration.get(name)
        if not isinstance(entry, dict):
            raise ValueError(f"Missing joint_calibration entry for {name!r} in {path}")
        cal = {
            "direction": float(entry["direction"]),
            "gear_ratio": float(entry["gear_ratio"]),
            "encoder_zero": float(entry["encoder_zero"]),
            "ros_zero": float(entry["ros_zero"]),
            "hard_lower": float(entry["hard_lower"]),
            "hard_upper": float(entry["hard_upper"]),
        }
        if cal["direction"] not in (-1.0, 1.0) or cal["gear_ratio"] <= 0.0 or cal["hard_lower"] >= cal["hard_upper"]:
            raise ValueError(f"Invalid joint_calibration for {name!r} in {path}")

        def ros_to_motor(val: float) -> float:
            return (val - cal["ros_zero"]) / (cal["direction"] * cal["gear_ratio"]) + cal["encoder_zero"]

        b0, b1 = ros_to_motor(cal["hard_lower"]), ros_to_motor(cal["hard_upper"])
        lo, hi = min(b0, b1), max(b0, b1)
        if not (math.isfinite(lo) and math.isfinite(hi)):
            raise ValueError(f"Non-finite motor limits for {name!r} in {path}")
        calibrations.append(cal)
        lowers.append(lo)
        uppers.append(hi)

    return calibrations, np.asarray(lowers, dtype=np.float64), np.asarray(uppers, dtype=np.float64)


def ros_positions_to_motor_rad(values: list[float], calibrations: list[dict]) -> np.ndarray:
    result = []
    for val, cal in zip(values, calibrations):
        motor = (float(val) - cal["ros_zero"]) / (cal["direction"] * cal["gear_ratio"]) + cal["encoder_zero"]
        result.append(motor)
    return np.asarray(result, dtype=np.float64)


def _open_zekeep_cameras(camera_names: list[str], record_config: str | None) -> dict:
    if str(EMBODIED_SRC_DIR) not in sys.path:
        sys.path.insert(0, str(EMBODIED_SRC_DIR))
    from zekeep_embodied.cameras import Camera

    cfg_path = Path(record_config).expanduser().resolve() if record_config else DEFAULT_RECORD_YAML
    data = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
    cameras_cfg = data.get("cameras") or {}
    cameras = {}
    for cam_name in camera_names:
        key = CAMERA_NAME_TO_RECORD_KEY.get(cam_name, cam_name)
        if key not in cameras_cfg:
            for c in cameras.values():
                c.close()
            raise KeyError(f"Camera {cam_name!r} (mapped to {key!r}) not found in {cfg_path}")
        cameras[cam_name] = Camera(cameras_cfg[key], cfg_path.parent)
        print(f"Started Zekeeparm camera: {cam_name} -> {key} ({cameras_cfg[key].get('type')})")
    return cameras


def _encode_jpeg_bytes(bgr: np.ndarray) -> bytes:
    import cv2

    ok, buf = cv2.imencode(".jpg", bgr)
    if not ok:
        raise RuntimeError("Failed to JPEG-encode camera frame")
    return buf.tobytes()


class _BaseCollector:
    """Shared IMETA `[S]/[E]/[R]/[Q]` episode collection loop."""

    def __init__(self, cfg: DataCollectionCfg):
        self.cfg = cfg
        self.last_state = None

    def get_frame(self):
        raise NotImplementedError

    def step_idle(self):
        """Optional hook called while waiting for [S] (e.g. keep teleop following)."""

    def spin_once(self):
        pass

    def close(self):
        pass

    def destroy_node(self):
        self.close()

    def _sleep_until(self, deadline: float, events: dict) -> None:
        while True:
            remaining = deadline - time.perf_counter()
            if remaining <= 0 or events["finish_current_recording"] or events["stop_recording"]:
                return
            self.step_idle()
            time.sleep(min(0.02, max(0.0, deadline - time.perf_counter())))

    def collect(self, events: dict):
        target_period = 1.0 / max(float(self.cfg.save_rate), 1e-6)
        timesteps = []
        actions = []
        first_step = True
        got_first_frame = False

        while True:
            loop_start = time.perf_counter()
            deadline = loop_start + target_period
            self.spin_once()

            if events["finish_current_recording"]:
                events["finish_current_recording"] = False
                break
            if events["stop_recording"]:
                print("Exit program!")
                raise KeyboardInterrupt

            frame = self.get_frame()
            if not frame:
                self._sleep_until(deadline, events)
                continue
            if not got_first_frame:
                print("get frame success!")
                got_first_frame = True

            if self.cfg.skip_static_data:
                if first_step:
                    self.last_state = frame["state"].copy()
                elif np.all(np.abs(self.last_state - frame["state"]) < 1e-4):
                    self._sleep_until(deadline, events)
                    continue
                else:
                    self.last_state = frame["state"].copy()

            obs = collections.OrderedDict()
            obs["state"] = np.asarray(frame["state"], dtype=np.float32)
            if self.cfg.robotic_arm_cfg.use_joint_velocity and "velocity" in frame:
                obs["velocity"] = np.asarray(frame["velocity"], dtype=np.float32)
            if self.cfg.robotic_arm_cfg.use_joint_effort and "effort" in frame:
                obs["effort"] = np.asarray(frame["effort"], dtype=np.float32)
            obs["cameras"] = frame["cameras"]

            ts = SimpleNamespace(observation=obs)
            if first_step:
                first_step = False
                timesteps.append(ts)
            else:
                timesteps.append(ts)
                actions.append(np.asarray(frame["action"], dtype=np.float32))

            self._sleep_until(deadline, events)

        return timesteps, actions

    def run(self):
        if self.cfg.num_episodes < 1:
            raise ValueError("num_episodes must be greater than 0")

        h5_dataset = H5Dataset(self.cfg)
        listener, events = init_keyboard_listener()
        count = 0
        try:
            while count < self.cfg.num_episodes:
                print(f"Press key [S] to start record {count + 1}th episode! (Press [Q] to exit)")
                while not events["start_recording"]:
                    if events["stop_recording"]:
                        print("Exit program!")
                        return
                    self.step_idle()
                    time.sleep(0.02)

                events["start_recording"] = False
                # Clear stale E/R keypresses captured globally by pynput while idle.
                events["finish_current_recording"] = False
                events["rerecord_episode"] = False
                print("Start record data! Press [E] to finish & save, [R] to rerecord, [Q] to exit.")
                timesteps, actions = self.collect(events)

                if len(actions) == 0:
                    print(f"Data is empty, rerecord {count + 1}th episode!")
                    continue
                if events["rerecord_episode"]:
                    print(f"Rerecord {count + 1}th episode!")
                    events["rerecord_episode"] = False
                    continue

                h5_dataset.save_to_hdf5(timesteps, actions)
                count += 1
        except KeyboardInterrupt:
            print("KeyboardInterrupt: stopping data collection cleanly.")
        finally:
            if listener is not None and hasattr(listener, "stop"):
                try:
                    listener.stop()
                except Exception:
                    pass
            self.close()


class ZekeepMasterSlaveCollector(_BaseCollector):
    """Pure Python SDK master-slave collection (Zhongling leader + Zekeeparm RebotArm + record.yaml cameras)."""

    def __init__(self, cfg: DataCollectionCfg, *, arm=None, leader=None, cameras=None):
        super().__init__(cfg)
        _, self.lower_limits, self.upper_limits = load_motor_calibration(cfg.robotic_arm_cfg.hardware_config)
        teleop_path = Path(cfg.robotic_arm_cfg.teleop_config or DEFAULT_TELEOP_YAML).expanduser().resolve()
        teleop_yaml = yaml.safe_load(teleop_path.read_text(encoding="utf-8")) or {}
        robot_cfg = teleop_yaml.get("robot") or {}
        self.joint_directions = np.array(
            [float((robot_cfg.get("joint_directions") or {}).get(name, 1.0)) for name in LEADER_JOINT_NAMES],
            dtype=np.float64,
        )

        self.leader = leader
        if self.leader is None:
            from utils.zhongling_serial import ZhonglingSerialConfig, ZhonglingSerialLeader

            leader_cfg = ZhonglingSerialConfig.from_yaml_dict(dict(teleop_yaml["teleop"]))
            self.leader = ZhonglingSerialLeader(leader_cfg)
            self.leader.connect()

        if str(EMBODIED_SRC_DIR) not in sys.path:
            sys.path.insert(0, str(EMBODIED_SRC_DIR))
        from zekeep_embodied.gripper_guard import GripperStallGuard, read_arm_state_fresh

        self._read_arm_state_fresh = read_arm_state_fresh
        self.gripper_guard = GripperStallGuard.from_hardware_yaml(cfg.robotic_arm_cfg.hardware_config)
        self.arm = arm
        self._arm_started = False
        if self.arm is None:
            from zekeeparm_SDK.actuator import RebotArm

            self.arm = RebotArm(cfg.robotic_arm_cfg.hw_yaml)
        self.arm.connect()
        if not self.arm.arm.mode_pos_vel():
            self.arm.disconnect()
            raise RuntimeError("Failed to switch Zekeeparm arm group to POS_VEL mode")
        if self.arm.has_gripper and not self.gripper_guard.configure_arm(self.arm):
            self.arm.disconnect()
            raise RuntimeError("Failed to switch Zekeeparm gripper group to MIT mode")
        self.arm.enable_all()
        self._arm_started = True

        self.cameras = {}
        try:
            self.cameras = (
                dict(cameras)
                if cameras is not None
                else _open_zekeep_cameras(list(cfg.camera_cfg.camera_names), cfg.camera_cfg.record_config)
            )
        except BaseException:
            self.close()
            raise

    def _read_leader_action_rad(self) -> np.ndarray:
        raw = self.leader.get_action()
        deg = np.array([float(raw[f"{name}.pos"]) for name in LEADER_JOINT_NAMES], dtype=np.float64)
        rad = np.deg2rad(deg * self.joint_directions)
        return np.clip(rad, self.lower_limits, self.upper_limits)

    def _send_follower_rad(
        self,
        target_rad: np.ndarray,
        *,
        gripper_feedback: tuple[float, float, float] | None = None,
    ) -> None:
        self.arm.arm.send_pos_vel(target_rad[:6])
        if self.arm.has_gripper:
            self.gripper_guard.send(self.arm, float(target_rad[6]), feedback=gripper_feedback)

    def step_idle(self):
        target_rad = self._read_leader_action_rad()
        self._send_follower_rad(target_rad)

    def get_frame(self):
        if hasattr(self.arm, "get_state"):
            pos, vel, torq = self._read_arm_state_fresh(self.arm)
            state_rad = pos[:7]
            vel_rad = vel[:7]
            gripper_fb = (float(pos[6]), float(vel[6]), float(torq[6])) if len(pos) >= 7 else None
        else:
            state_rad = np.asarray(self.arm.get_positions(), dtype=np.float64)[:7]
            vel_rad = None
            gripper_fb = None
        action_rad = self._read_leader_action_rad()
        self._send_follower_rad(action_rad, gripper_feedback=gripper_fb)

        cameras_jpg = {}
        for cam_name in self.cfg.camera_cfg.camera_names:
            try:
                bgr, _, _ = self.cameras[cam_name].snapshot()
            except RuntimeError as exc:
                if "has not produced a frame" in str(exc):
                    return False
                raise
            cameras_jpg[cam_name] = _encode_jpeg_bytes(bgr)

        frame = {
            "state": state_rad,
            "action": action_rad,
            "cameras": cameras_jpg,
        }
        if self.cfg.robotic_arm_cfg.use_joint_velocity:
            frame["velocity"] = (
                vel_rad if vel_rad is not None else np.asarray(self.arm.get_velocities(), dtype=np.float64)[:7]
            )
        return frame

    def close(self):
        for cam in self.cameras.values():
            try:
                cam.close()
            except Exception:
                pass
        self.cameras.clear()
        if self.arm is not None and self._arm_started:
            try:
                self.arm.disconnect()
            finally:
                self._arm_started = False
        if self.leader is not None and getattr(self.leader, "is_connected", False):
            try:
                self.leader.disconnect()
            except Exception:
                pass


class ZekeepJoystickCollector(_BaseCollector):
    """Pure Python SDK gamepad teleop + HDF5 collector (no ROS 2 required)."""

    def __init__(self, cfg: DataCollectionCfg, *, arm=None, joystick=None, cameras=None):
        super().__init__(cfg)
        calibrations, self.lower_limits, self.upper_limits = load_motor_calibration(cfg.robotic_arm_cfg.hardware_config)

        if str(EMBODIED_SRC_DIR) not in sys.path:
            sys.path.insert(0, str(EMBODIED_SRC_DIR))
        from utils.joystick_input import (
            JoystickArmMapper,
            JoystickConfig,
            LinuxJoystick,
            load_min_arm_vlim,
            load_preset_poses_ros_rad,
        )
        from zekeep_embodied.gripper_guard import GripperStallGuard, read_arm_state_fresh

        self._read_arm_state_fresh = read_arm_state_fresh
        self.gripper_guard = GripperStallGuard.from_hardware_yaml(cfg.robotic_arm_cfg.hardware_config)
        joy_cfg = JoystickConfig.from_yaml(
            cfg.robotic_arm_cfg.joystick_config,
            device=cfg.robotic_arm_cfg.joystick_device,
        )
        safe_home_ros, ready_pose_ros = load_preset_poses_ros_rad(cfg.robotic_arm_cfg.hardware_config)
        motor_vlim = load_min_arm_vlim(cfg.robotic_arm_cfg.hw_yaml)

        self.joystick = joystick
        if self.joystick is None:
            self.joystick = LinuxJoystick(joy_cfg.device)
            self.joystick.connect()

        self.arm = arm
        self._arm_started = False
        self.cameras = {}
        try:
            if self.arm is None:
                from zekeeparm_SDK.actuator import RebotArm

                self.arm = RebotArm(cfg.robotic_arm_cfg.hw_yaml)
            self.arm.connect()
            if not self.arm.arm.mode_pos_vel():
                raise RuntimeError("Failed to switch Zekeeparm arm group to POS_VEL mode")
            if self.arm.has_gripper and not self.gripper_guard.configure_arm(self.arm):
                raise RuntimeError("Failed to switch Zekeeparm gripper group to MIT mode")
            self.arm.enable_all()
            self._arm_started = True

            if hasattr(self.arm, "get_state"):
                pos0, _, _ = self._read_arm_state_fresh(self.arm, timeout_s=0.5)
            else:
                pos0 = np.asarray(self.arm.get_positions(), dtype=np.float64)
            self.mapper = JoystickArmMapper(
                joy_cfg,
                calibrations,
                self.lower_limits,
                self.upper_limits,
                pos0[:7],
                safe_home_ros=safe_home_ros,
                ready_pose_ros=ready_pose_ros,
                motor_vlim=motor_vlim,
            )
            self.cameras = (
                dict(cameras)
                if cameras is not None
                else _open_zekeep_cameras(list(cfg.camera_cfg.camera_names), cfg.camera_cfg.record_config)
            )
            print(
                f"Pure-SDK joystick collector ready (mode={self.mapper.control_mode}; "
                "LB=deadman, LY/LX/RY=XYZ, D-pad+RX=RPY, LB+Y=joint mode, "
                "LB+A=close, LB+B=open, LB+LT/RT=gripper jog, X=safe_home, RB+X=ready_pose)."
            )
        except BaseException:
            self.close()
            raise

    def _send_target(
        self,
        target_rad: np.ndarray,
        *,
        gripper_feedback: tuple[float, float, float] | None = None,
    ) -> None:
        self.arm.arm.send_pos_vel(target_rad[:6])
        if self.arm.has_gripper:
            self.gripper_guard.send(self.arm, float(target_rad[6]), feedback=gripper_feedback)

    def step_idle(self):
        axes, buttons = self.joystick.read()
        target_rad = self.mapper.update(axes, buttons)
        self._send_target(target_rad)

    def get_frame(self):
        if hasattr(self.arm, "get_state"):
            pos, vel, torq = self._read_arm_state_fresh(self.arm)
            state_rad = pos[:7]
            vel_rad = vel[:7]
            gripper_fb = (float(pos[6]), float(vel[6]), float(torq[6])) if len(pos) >= 7 else None
        else:
            state_rad = np.asarray(self.arm.get_positions(), dtype=np.float64)[:7]
            vel_rad = None
            gripper_fb = None

        axes, buttons = self.joystick.read()
        action_rad = self.mapper.update(axes, buttons, state_rad)
        self._send_target(action_rad, gripper_feedback=gripper_fb)

        cameras_jpg = {}
        for cam_name in self.cfg.camera_cfg.camera_names:
            try:
                bgr, _, _ = self.cameras[cam_name].snapshot()
            except RuntimeError as exc:
                if "has not produced a frame" in str(exc):
                    return False
                raise
            cameras_jpg[cam_name] = _encode_jpeg_bytes(bgr)

        frame = {
            "state": state_rad,
            "action": action_rad,
            "cameras": cameras_jpg,
        }
        if self.cfg.robotic_arm_cfg.use_joint_velocity:
            frame["velocity"] = (
                vel_rad if vel_rad is not None else np.asarray(self.arm.get_velocities(), dtype=np.float64)[:7]
            )
        return frame

    def close(self):
        for cam in self.cameras.values():
            try:
                cam.close()
            except Exception:
                pass
        self.cameras.clear()
        if self.arm is not None and self._arm_started:
            try:
                self.arm.disconnect()
            finally:
                self._arm_started = False
        if self.joystick is not None and getattr(self.joystick, "is_connected", False):
            try:
                self.joystick.disconnect()
            except Exception:
                pass


class ZekeepRosCollector(_BaseCollector):
    """Read-only ROS 2 Humble HDF5 collector for Zekeeparm (driver + joystick/teleop)."""

    def __init__(self, cfg: DataCollectionCfg):
        super().__init__(cfg)
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
        from zekeep_msgs.msg import JointMotorState

        self.rclpy = rclpy
        self.calibrations, _, _ = load_motor_calibration(cfg.robotic_arm_cfg.hardware_config)
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("zekeep_h5_data_collection")
        root = f"/{cfg.robotic_arm_cfg.arm_namespace.strip('/')}"
        self.arm_state = None
        self.gripper_state = None
        self.action_target = None

        self.node.create_subscription(JointState, root + "/joint_states", self._on_joint_state, qos_profile_sensor_data)
        self.node.create_subscription(
            JointMotorState, root + "/gripper/state", self._on_gripper_state, qos_profile_sensor_data
        )
        self.node.create_subscription(JointTrajectory, root + "/servo_joint_trajectory", self._on_trajectory, 10)
        self.cameras = _open_zekeep_cameras(list(cfg.camera_cfg.camera_names), cfg.camera_cfg.record_config)

    def _on_joint_state(self, msg):
        by_name = dict(zip(msg.name, msg.position))
        if all(f"joint{i}" in by_name for i in range(1, 7)):
            self.arm_state = [float(by_name[f"joint{i}"]) for i in range(1, 7)]

    def _on_gripper_state(self, msg):
        self.gripper_state = float(msg.position)

    def _on_trajectory(self, msg):
        if msg.points:
            pts = list(msg.points[-1].positions)
            if len(pts) >= 6:
                self.action_target = pts

    def spin_once(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.001)

    def get_frame(self):
        if self.arm_state is None or self.gripper_state is None:
            return False
        state_ros = list(self.arm_state) + [self.gripper_state]
        if self.action_target is None:
            action_ros = list(state_ros)
        elif len(self.action_target) >= 7:
            action_ros = [float(x) for x in self.action_target[:7]]
        else:
            action_ros = [float(x) for x in self.action_target[:6]] + [self.gripper_state]

        cameras_jpg = {}
        for cam_name in self.cfg.camera_cfg.camera_names:
            try:
                bgr, _, _ = self.cameras[cam_name].snapshot()
            except RuntimeError as exc:
                if "has not produced a frame" in str(exc):
                    return False
                raise
            cameras_jpg[cam_name] = _encode_jpeg_bytes(bgr)

        return {
            "state": ros_positions_to_motor_rad(state_ros, self.calibrations),
            "action": ros_positions_to_motor_rad(action_ros, self.calibrations),
            "cameras": cameras_jpg,
        }

    def close(self):
        for cam in self.cameras.values():
            try:
                cam.close()
            except Exception:
                pass
        self.cameras.clear()
        try:
            self.node.destroy_node()
        finally:
            if self.rclpy.ok():
                self.rclpy.shutdown()


def DataCollection(cfg: DataCollectionCfg):
    """Factory matching upstream `DataCollection(cfg)` entry signature."""
    ctype = cfg.robotic_arm_cfg.collection_type
    if ctype == "zekeep_master_slave":
        return ZekeepMasterSlaveCollector(cfg)
    if ctype == "zekeep_joystick":
        return ZekeepJoystickCollector(cfg)
    if ctype == "zekeep_ros":
        return ZekeepRosCollector(cfg)
    raise ValueError(
        f"Unsupported collection_type={ctype!r} for Zekeeparm; "
        "use 'zekeep_master_slave', 'zekeep_joystick' (pure Python SDK), or 'zekeep_ros' (ROS 2 Humble)."
    )
