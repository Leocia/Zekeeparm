"""Pure Python SDK Linux joystick driver for Zekeeparm teleoperation & data collection.

Reads `/dev/input/js*` via the standard Linux joystick ABI (`struct <IhBB`),
parses `src/zekeep_bringup/description/urdf/sixaxis.urdf` with pure NumPy for
exact `base_link -> link6` FK and damped least-squares IK (zero ROS 2 / MoveIt /
Pinocchio dependencies), and loads `cfg/zikway_cartesian.yaml`:
  - Default Cartesian mode (`base_link -> link6`):
      Hold LB + LY/LX/RY = X/Y/Z (0.15 m/s), D-pad Y/X & RX = Roll/Pitch/Yaw (0.5 rad/s)
  - LB+Y: switch to Joint mode (LX/LY/RY/RX/D-pad X/Y = J1..J6, 1.0 rad/s)
  - LB+A: force-limited grasp (via GripperStallGuard) | LB+B: open gripper
  - LB+LT / LB+RT: continuous proportional gripper open / close (0.575 rad/s)
  - X: smooth ramp to safe_home | RB+X: smooth ramp to ready_pose

Usage:
  - Probe gamepad axes/buttons (no motors):
      python -m utils.joystick_input --probe --device /dev/input/js0
  - Standalone pure-SDK teleoperation (no cameras / no recording):
      python -m utils.joystick_input --teleop --device /dev/input/js0
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import errno
import fcntl
import math
import os
from pathlib import Path
import select
import struct
import sys
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml

DATA_COLLECTION_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = Path(__file__).resolve().parents[3]
EMBODIED_SRC_DIR = WORKSPACE_ROOT / "src" / "zekeep_embodied" / "src"
DEFAULT_JOYSTICK_YAML = DATA_COLLECTION_ROOT / "cfg" / "zikway_cartesian.yaml"
DEFAULT_HARDWARE_YAML = WORKSPACE_ROOT / "src" / "zekeep_bringup" / "config" / "zekeep_hardware.yaml"
DEFAULT_URDF_PATH = WORKSPACE_ROOT / "src" / "zekeep_bringup" / "description" / "urdf" / "sixaxis.urdf"

_JS_EVENT_FMT = "<IhBB"
_JS_EVENT_SIZE = struct.calcsize(_JS_EVENT_FMT)
_JS_EVENT_BUTTON = 0x01
_JS_EVENT_AXIS = 0x02
_JS_EVENT_INIT = 0x80
_JSIOCGAXES = 0x80016A11
_JSIOCGBUTTONS = 0x80016A12


def apply_deadzone(value: float, deadzone: float) -> float:
    if not math.isfinite(value):
        return 0.0
    value = max(-1.0, min(1.0, value))
    if abs(value) <= deadzone:
        return 0.0
    return (value - deadzone if value > 0.0 else value + deadzone) / (1.0 - deadzone)


def shape_stick(value: float, deadzone: float, expo: float = 0.55) -> float:
    """Deadzone + gentle quadratic expo so small stick inputs are precise while full stick hits 100%."""
    u = apply_deadzone(value, deadzone)
    if u == 0.0:
        return 0.0
    return (1.0 - expo) * u + expo * u * abs(u)


def load_min_arm_vlim(hw_yaml: str | Path | None = None) -> float:
    """Read minimum arm joint POS_VEL vlim from RebotArm YAML so IK scaling never desyncs motors."""
    path = (
        Path(hw_yaml).expanduser().resolve()
        if hw_yaml
        else WORKSPACE_ROOT / "zekeeparm_SDK" / "config" / "rebotarm_dm.yaml"
    )
    if not path.is_file():
        return 0.50
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    arm_names = set(((data.get("groups") or {}).get("arm") or {}).get("joints") or [f"joint{i}" for i in range(1, 7)])
    vlims = [
        float((j.get("POS_VEL") or {}).get("vlim", 0.50))
        for j in (data.get("joints") or [])
        if j.get("name") in arm_names
    ]
    positive = [v for v in vlims if math.isfinite(v) and v > 0.0]
    return min(positive) if positive else 0.50


def _rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Intrinsic ZYX / extrinsic XYZ rotation matrix matching URDF and tf_transformations."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _rot_to_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """Extract (roll, pitch, yaw) matching tf_transformations.euler_from_quaternion(sxyz)."""
    sp = max(-1.0, min(1.0, -float(R[2, 0])))
    pitch = math.asin(sp)
    if abs(float(R[2, 0])) < 1.0 - 1e-9:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        roll = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        yaw = 0.0
    return roll, pitch, yaw


def _axis_angle_rot(axis: np.ndarray, angle: float) -> np.ndarray:
    norm = float(np.linalg.norm(axis))
    if norm <= 0.0 or angle == 0.0:
        return np.eye(3, dtype=np.float64)
    ax = axis / norm
    x, y, z = float(ax[0]), float(ax[1]), float(ax[2])
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array(
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ],
        dtype=np.float64,
    )


def _so3_log(R: np.ndarray) -> np.ndarray:
    """Rotation vector omega such that exp([omega]_x) = R."""
    trace = max(-1.0, min(3.0, float(np.trace(R))))
    cos_theta = max(-1.0, min(1.0, 0.5 * (trace - 1.0)))
    theta = math.acos(cos_theta)
    if theta < 1e-7:
        return 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=np.float64)
    if math.pi - theta < 1e-5:
        diag = np.maximum(0.0, 0.5 * (np.diag(R) + 1.0))
        axis = np.sqrt(diag)
        if R[2, 1] - R[1, 2] < 0:
            axis[0] = -axis[0]
        if R[0, 2] - R[2, 0] < 0:
            axis[1] = -axis[1]
        if R[1, 0] - R[0, 1] < 0:
            axis[2] = -axis[2]
        n = float(np.linalg.norm(axis))
        return (axis / n) * theta if n > 1e-9 else np.zeros(3, dtype=np.float64)
    return (theta / (2.0 * math.sin(theta))) * np.array(
        [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]],
        dtype=np.float64,
    )


class UrdfSixAxisKinematics:
    """Pure-NumPy URDF forward kinematics and damped least-squares IK for base_link -> link6."""

    def __init__(
        self,
        urdf_path: str | Path | None = None,
        *,
        base_frame: str = "base_link",
        end_frame: str = "link6",
    ) -> None:
        path = Path(urdf_path).expanduser().resolve() if urdf_path else DEFAULT_URDF_PATH
        tree = ET.parse(path)
        root = tree.getroot()
        by_child: dict[str, ET.Element] = {}
        for joint in root.findall("joint"):
            child_el = joint.find("child")
            if child_el is not None and child_el.attrib.get("link"):
                by_child[child_el.attrib["link"]] = joint

        chain: list[ET.Element] = []
        cur = end_frame
        while cur != base_frame:
            joint = by_child.get(cur)
            if joint is None:
                raise ValueError(f"URDF {path} has no chain from {base_frame!r} to {end_frame!r}")
            chain.append(joint)
            cur = joint.find("parent").attrib["link"]
        chain.reverse()

        self.chain: list[dict] = []
        for joint in chain:
            origin = joint.find("origin")
            xyz = [float(x) for x in origin.attrib.get("xyz", "0 0 0").split()] if origin is not None else [0.0, 0.0, 0.0]
            rpy = [float(x) for x in origin.attrib.get("rpy", "0 0 0").split()] if origin is not None else [0.0, 0.0, 0.0]
            T_orig = np.eye(4, dtype=np.float64)
            T_orig[:3, :3] = _rpy_to_rot(*rpy)
            T_orig[:3, 3] = xyz
            jtype = joint.attrib.get("type", "fixed")
            axis_el = joint.find("axis")
            axis = (
                np.array([float(x) for x in axis_el.attrib.get("xyz", "0 0 1").split()], dtype=np.float64)
                if axis_el is not None
                else np.array([0.0, 0.0, 1.0], dtype=np.float64)
            )
            self.chain.append({"name": joint.attrib["name"], "type": jtype, "T_orig": T_orig, "axis": axis})

        self.n_joints = sum(1 for item in self.chain if item["type"] == "revolute")
        if self.n_joints != 6:
            raise ValueError(f"Expected 6 revolute joints in {path} ({base_frame}->{end_frame}), got {self.n_joints}")

    def fk_and_jacobian(self, q_ros: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return (pos[3], rot[3,3], J[6,6]) in base_frame for 6D ROS joint angles."""
        T = np.eye(4, dtype=np.float64)
        joint_origins: list[np.ndarray] = []
        joint_axes: list[np.ndarray] = []
        j_idx = 0
        for item in self.chain:
            T = T @ item["T_orig"]
            if item["type"] == "revolute":
                joint_origins.append(T[:3, 3].copy())
                joint_axes.append(T[:3, :3] @ item["axis"])
                T_rot = np.eye(4, dtype=np.float64)
                T_rot[:3, :3] = _axis_angle_rot(item["axis"], float(q_ros[j_idx]))
                T = T @ T_rot
                j_idx += 1

        p_e = T[:3, 3].copy()
        R_e = T[:3, :3].copy()
        J = np.zeros((6, 6), dtype=np.float64)
        for i in range(6):
            z_i = joint_axes[i]
            J[:3, i] = np.cross(z_i, p_e - joint_origins[i])
            J[3:, i] = z_i
        return p_e, R_e, J

    def fk_pose6(self, q_ros: np.ndarray) -> list[float]:
        pos, rot, _ = self.fk_and_jacobian(q_ros)
        r, p, y = _rot_to_rpy(rot)
        return [float(pos[0]), float(pos[1]), float(pos[2]), r, p, y]

    def solve_ik(
        self,
        target_pose6: list[float],
        q_seed_ros: np.ndarray,
        lower_ros: np.ndarray,
        upper_ros: np.ndarray,
        *,
        max_joint_step: float = 0.15,
        damping: float = 0.02,
        max_iters: int = 25,
        pos_tol: float = 1e-6,
        rot_tol: float = 1e-5,
    ) -> np.ndarray | None:
        """Damped least-squares IK matching cartesian_node's continuity guard."""
        p_tgt = np.asarray(target_pose6[:3], dtype=np.float64)
        R_tgt = _rpy_to_rot(target_pose6[3], target_pose6[4], target_pose6[5])
        q = np.clip(np.asarray(q_seed_ros, dtype=np.float64).copy(), lower_ros, upper_ros)
        lam2 = damping * damping
        eye6 = np.eye(6, dtype=np.float64)

        for _ in range(max_iters):
            p_cur, R_cur, J = self.fk_and_jacobian(q)
            e_p = p_tgt - p_cur
            e_r = _so3_log(R_tgt @ R_cur.T)
            if float(np.linalg.norm(e_p)) <= pos_tol and float(np.linalg.norm(e_r)) <= rot_tol:
                if float(np.max(np.abs(q - q_seed_ros))) > max_joint_step:
                    return None
                return q
            err = np.concatenate([e_p, e_r])
            dq = J.T @ np.linalg.solve(J @ J.T + lam2 * eye6, err)
            step_norm = float(np.max(np.abs(dq)))
            if step_norm > 0.10:
                dq *= 0.10 / step_norm
            q = np.clip(q + dq, lower_ros, upper_ros)

        p_cur, R_cur, _ = self.fk_and_jacobian(q)
        if (
            float(np.linalg.norm(p_tgt - p_cur)) <= pos_tol * 5.0
            and float(np.linalg.norm(_so3_log(R_tgt @ R_cur.T))) <= rot_tol * 5.0
            and float(np.max(np.abs(q - q_seed_ros))) <= max_joint_step
        ):
            return q
        return None


@dataclass
class JoystickConfig:
    device: str = "/dev/input/js0"
    control_mode: str = "cartesian"  # "cartesian" (default, LB+Y -> joint) or "joint"
    base_frame: str = "base_link"
    end_frame: str = "link6"
    # Cartesian axes: X, Y, Z, roll, pitch, yaw (LY, LX, RY, D-pad Y, D-pad X, RX)
    axis_indices: list[int] = field(default_factory=lambda: [1, 0, 3, 7, 6, 2])
    axis_signs: list[float] = field(default_factory=lambda: [1.0, 1.0, 1.0, -1.0, 1.0, 1.0])
    max_speeds: list[float] = field(default_factory=lambda: [0.15, 0.15, 0.15, 0.5, 0.5, 0.5])
    # Joint axes: J1..J6 (LX, LY, RY, RX, D-pad X, D-pad Y)
    joint_axis_indices: list[int] = field(default_factory=lambda: [0, 1, 3, 2, 6, 7])
    joint_axis_signs: list[float] = field(default_factory=lambda: [-1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    joint_max_speeds: list[float] = field(default_factory=lambda: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    deadman_button: int = 6
    close_button: int = 0
    open_button: int = 1
    joint_mode_button: int = 2
    safe_home_button: int = 3
    return_ready_modifier_button: int = 7
    gripper_open_axis: int = 5
    gripper_close_axis: int = 4
    gripper_speed: float = 0.575
    gripper_open_position: float = 1.30
    gripper_close_position: float = 0.0
    deadzone: float = 0.12
    stick_expo: float = 0.55
    max_joint_step: float = 0.15
    max_joint_speed: float = 1.0
    home_ramp_speed: float = 0.45
    # Acceleration / deceleration caps (m/s^2 for XYZ, rad/s^2 for RPY & joints) for C1 blended corners.
    max_cart_accel: list[float] = field(default_factory=lambda: [0.25, 0.25, 0.25, 1.0, 1.0, 1.0])
    max_joint_accel: float = 1.2
    decel_multiplier: float = 1.5

    @classmethod
    def from_yaml(
        cls,
        path: str | Path | None = None,
        *,
        device: str | None = None,
        control_mode: str | None = None,
    ) -> "JoystickConfig":
        if path:
            p = Path(path).expanduser()
            if not p.is_absolute() and not p.is_file() and (DATA_COLLECTION_ROOT / p).is_file():
                p = DATA_COLLECTION_ROOT / p
            cfg_path = p.resolve()
        else:
            cfg_path = DEFAULT_JOYSTICK_YAML
        params: dict = {}
        inferred_mode = "cartesian"
        if cfg_path.is_file():
            raw = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
            if "zekeep_cartesian_joystick" in raw:
                params = dict((raw["zekeep_cartesian_joystick"] or {}).get("ros__parameters") or {})
                inferred_mode = "cartesian"
            elif "zekeep_joystick" in raw:
                p = dict((raw["zekeep_joystick"] or {}).get("ros__parameters") or {})
                params = dict(p)
                if "axis_indices" in p:
                    params["joint_axis_indices"] = p["axis_indices"]
                if "axis_signs" in p:
                    params["joint_axis_signs"] = p["axis_signs"]
                if "max_speeds" in p:
                    params["joint_max_speeds"] = p["max_speeds"]
                inferred_mode = "joint"
            else:
                params = raw
        valid = set(cls.__dataclass_fields__)
        filtered = {k: v for k, v in params.items() if k in valid}
        filtered["control_mode"] = control_mode or filtered.get("control_mode") or inferred_mode
        if device:
            filtered["device"] = device
        return cls(**filtered)


class LinuxJoystick:
    """Zero-dependency non-blocking reader for `/dev/input/js*` matching ROS `joy_node` signs."""

    def __init__(self, device: str = "/dev/input/js0") -> None:
        self.device = device
        self._fd: int | None = None
        self._axes: list[float] = []
        self._buttons: list[int] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._error: Exception | None = None

    @property
    def is_connected(self) -> bool:
        return self._fd is not None and not self._stop.is_set()

    def connect(self) -> None:
        if self._fd is not None:
            return
        if not os.path.exists(self.device):
            raise FileNotFoundError(
                f"Joystick device {self.device} not found; plug in gamepad and check `ls -la /dev/input/js*`"
            )
        fd = os.open(self.device, os.O_RDONLY | os.O_NONBLOCK)
        try:
            n_axes = struct.unpack("B", fcntl.ioctl(fd, _JSIOCGAXES, b"\x00"))[0]
            n_buttons = struct.unpack("B", fcntl.ioctl(fd, _JSIOCGBUTTONS, b"\x00"))[0]
            self._axes = [0.0] * max(int(n_axes), 8)
            self._buttons = [0] * max(int(n_buttons), 12)
            self._fd = fd
            self._drain_nonblocking()
        except Exception:
            os.close(fd)
            self._fd = None
            raise

        self._stop.clear()
        self._error = None
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

    def _apply_event(self, value: int, etype: int, number: int) -> None:
        kind = etype & ~_JS_EVENT_INIT
        if kind == _JS_EVENT_AXIS:
            if number >= len(self._axes):
                self._axes.extend([0.0] * (number + 1 - len(self._axes)))
            # Match ROS joy_node sign convention: left/up = +1.0, released trigger = +1.0, pressed = -1.0.
            self._axes[number] = max(-1.0, min(1.0, -float(value) / 32767.0))
        elif kind == _JS_EVENT_BUTTON:
            if number >= len(self._buttons):
                self._buttons.extend([0] * (number + 1 - len(self._buttons)))
            self._buttons[number] = 1 if value else 0

    def _drain_nonblocking(self) -> None:
        if self._fd is None:
            return
        while True:
            try:
                data = os.read(self._fd, _JS_EVENT_SIZE)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    return
                raise
            if not data or len(data) < _JS_EVENT_SIZE:
                return
            _, value, etype, number = struct.unpack(_JS_EVENT_FMT, data)
            with self._lock:
                self._apply_event(value, etype, number)

    def _reader_loop(self) -> None:
        while not self._stop.is_set() and self._fd is not None:
            try:
                ready, _, _ = select.select([self._fd], [], [], 0.05)
                if ready:
                    self._drain_nonblocking()
            except Exception as exc:
                if not self._stop.is_set():
                    with self._lock:
                        self._error = ConnectionError(f"Joystick disconnected ({self.device}): {exc}")
                return

    def read(self) -> tuple[list[float], list[int]]:
        with self._lock:
            if self._error is not None:
                raise self._error
            return self._axes.copy(), self._buttons.copy()

    def disconnect(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = None


def load_preset_poses_ros_rad(hardware_yaml: str | Path | None) -> tuple[np.ndarray, np.ndarray]:
    """Load safe_home and ready_pose from zekeep_hardware.yaml in ROS/URDF radians (6D)."""
    path = Path(hardware_yaml) if hardware_yaml is not None else DEFAULT_HARDWARE_YAML
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    model = data.get("default_model")
    overrides = ((data.get("models") or {}).get(model) or {}).get("overrides") or {}
    safe_ros = (overrides.get("safe_home") or {}).get("positions") or [0.0] * 6
    ready_ros = (overrides.get("ready_pose") or {}).get("positions") or [0.0, 0.6981317, 0.6981317, -0.6108652, 0.0, 0.0]
    return np.asarray(safe_ros[:6], dtype=np.float64), np.asarray(ready_ros[:6], dtype=np.float64)


class JoystickArmMapper:
    """Exact pure-SDK port of `zekeep_joystick/cartesian_node.py` + `joystick_node.py`.

    Works internally in calibrated ROS/URDF radians for FK/IK and limits, then converts
    cleanly to raw motor radians (`RebotArm`) for output.
    """

    def __init__(
        self,
        config: JoystickConfig,
        calibrations: list[dict],
        lower_motor: np.ndarray,
        upper_motor: np.ndarray,
        initial_motor_pos: np.ndarray,
        *,
        safe_home_ros: np.ndarray | None = None,
        ready_pose_ros: np.ndarray | None = None,
        urdf_path: str | Path | None = None,
        motor_vlim: float | None = None,
    ) -> None:
        self.config = config
        self.calibrations = calibrations
        self.lower_motor = np.asarray(lower_motor, dtype=np.float64)
        self.upper_motor = np.asarray(upper_motor, dtype=np.float64)
        self.lower_ros = np.array([float(c["hard_lower"]) for c in calibrations[:6]], dtype=np.float64)
        self.upper_ros = np.array([float(c["hard_upper"]) for c in calibrations[:6]], dtype=np.float64)
        # Keep IK joint scaling strictly below individual motor POS_VEL vlim so all 6 joints stay synchronized
        # and straight Cartesian paths never bend due to single-axis motor saturation.
        vlim = load_min_arm_vlim() if motor_vlim is None else float(motor_vlim)
        self.effective_max_joint_speed = min(float(config.max_joint_speed), 0.92 * vlim)
        self.effective_home_speed = min(float(config.home_ramp_speed), 0.90 * vlim)

        self.control_mode = config.control_mode
        self.kinematics = UrdfSixAxisKinematics(
            urdf_path,
            base_frame=config.base_frame,
            end_frame=config.end_frame,
        )
        self.target_ros = np.clip(self._motor_to_ros(initial_motor_pos[:6]), self.lower_ros, self.upper_ros)
        self.target_gripper = float(np.clip(initial_motor_pos[6], self.lower_motor[6], self.upper_motor[6]))
        self.target_pose: list[float] | None = None

        self.safe_home_ros = (
            np.clip(np.asarray(safe_home_ros, dtype=np.float64)[:6], self.lower_ros, self.upper_ros)
            if safe_home_ros is not None
            else np.zeros(6, dtype=np.float64)
        )
        self.ready_pose_ros = (
            np.clip(np.asarray(ready_pose_ros, dtype=np.float64)[:6], self.lower_ros, self.upper_ros)
            if ready_pose_ros is not None
            else self.safe_home_ros.copy()
        )

        self._prev_buttons: list[int] = []
        self._was_deadman = False
        self._require_deadman_release = False
        self._gripper_jog_moving = False
        self._gripper_jog_vel = 0.0
        self._ramp_goal_ros: np.ndarray | None = None
        self._ramp_goal_gripper: float | None = None
        self._ramp_vel_scale: float = 0.0
        self._smoothed_cart_vel = np.zeros(6, dtype=np.float64)
        self._smoothed_joint_vel = np.zeros(6, dtype=np.float64)
        self._last_time: float | None = None

    def _motor_to_ros(self, motor_pos: np.ndarray) -> np.ndarray:
        return np.array(
            [
                (float(m) - float(c["encoder_zero"])) * float(c["direction"]) * float(c["gear_ratio"])
                + float(c["ros_zero"])
                for m, c in zip(motor_pos[:6], self.calibrations[:6])
            ],
            dtype=np.float64,
        )

    def _ros_to_motor(self, ros_pos: np.ndarray) -> np.ndarray:
        raw = np.array(
            [
                (float(r) - float(c["ros_zero"])) / (float(c["direction"]) * float(c["gear_ratio"]))
                + float(c["encoder_zero"])
                for r, c in zip(ros_pos[:6], self.calibrations[:6])
            ],
            dtype=np.float64,
        )
        return np.clip(raw, self.lower_motor[:6], self.upper_motor[:6])

    def current_motor_target(self) -> np.ndarray:
        return np.concatenate([self._ros_to_motor(self.target_ros), [self.target_gripper]])

    @staticmethod
    def _btn(buttons: list[int], idx: int) -> int:
        return int(buttons[idx]) if 0 <= idx < len(buttons) else 0

    def _rising(self, buttons: list[int], idx: int) -> bool:
        return bool(self._btn(buttons, idx)) and not bool(self._btn(self._prev_buttons, idx))

    @staticmethod
    def _axis(axes: list[float], idx: int, default: float = 0.0) -> float:
        return float(axes[idx]) if 0 <= idx < len(axes) else default

    def _update_gripper_triggers(self, axes: list[float], current_gripper_pos: float, dt: float) -> None:
        cfg = self.config
        lt = self._axis(axes, cfg.gripper_open_axis, default=1.0)
        rt = self._axis(axes, cfg.gripper_close_axis, default=1.0)
        opened = apply_deadzone((1.0 - lt) / 2.0, cfg.deadzone)
        closed = apply_deadzone((1.0 - rt) / 2.0, cfg.deadzone)
        direction = 0.0 if (opened and closed) else (opened - closed)
        lo, hi = float(self.lower_motor[6]), float(self.upper_motor[6])
        velocity = direction * cfg.gripper_speed * (1.0 if cfg.gripper_open_position > cfg.gripper_close_position else -1.0)
        if velocity != 0.0:
            start = self.target_gripper if self._gripper_jog_vel * velocity > 0.0 else current_gripper_pos
            lead = cfg.gripper_speed * 0.2
            target = max(current_gripper_pos - lead, min(current_gripper_pos + lead, start + velocity * dt))
            self.target_gripper = float(max(lo, min(hi, target)))
        elif self._gripper_jog_moving:
            # Release trigger -> hold feedback position (identical to GripperJog).
            self.target_gripper = float(max(lo, min(hi, current_gripper_pos)))
        self._gripper_jog_moving = bool(direction)
        self._gripper_jog_vel = velocity if lo < self.target_gripper < hi else 0.0

    @staticmethod
    def _slew_velocity(
        current: np.ndarray,
        desired: np.ndarray,
        accel_limits: np.ndarray,
        decel_multiplier: float,
        dt: float,
    ) -> np.ndarray:
        """Limit per-axis acceleration (and slightly faster deceleration on stick release)."""
        out = current.copy()
        for i in range(len(out)):
            cur, tgt = float(current[i]), float(desired[i])
            diff = tgt - cur
            # Decelerating or reversing uses faster decel_multiplier so stick release doesn't feel floaty.
            slowing = abs(tgt) < abs(cur) or (cur * tgt < 0.0)
            limit = float(accel_limits[i]) * (decel_multiplier if slowing else 1.0) * dt
            if abs(diff) <= limit:
                out[i] = tgt
            else:
                out[i] = cur + math.copysign(limit, diff)
        return out

    def update(
        self,
        axes: list[float],
        buttons: list[int],
        current_motor_pos: np.ndarray | None = None,
        *,
        now: float | None = None,
    ) -> np.ndarray:
        cfg = self.config
        ts = time.monotonic() if now is None else float(now)
        dt = 0.02 if self._last_time is None else max(0.0, min(ts - self._last_time, 0.04))
        self._last_time = ts

        lb = bool(self._btn(buttons, cfg.deadman_button))
        btn_a = bool(self._btn(buttons, cfg.close_button))
        btn_b = bool(self._btn(buttons, cfg.open_button))
        btn_rb = bool(self._btn(buttons, cfg.return_ready_modifier_button))

        if not lb:
            self._require_deadman_release = False

        # Rising-edge X (safe_home) or RB+X (ready_pose); matches cartesian_node.
        if self._rising(buttons, cfg.safe_home_button):
            if self._ramp_goal_ros is not None:
                self._ramp_goal_ros = None
                self._ramp_goal_gripper = None
            elif btn_rb:
                self._ramp_goal_ros = self.ready_pose_ros.copy()
                self._ramp_goal_gripper = self.target_gripper
                self._require_deadman_release = True
                print("[joystick] returning to ready_pose...")
            else:
                self._ramp_goal_ros = self.safe_home_ros.copy()
                self._ramp_goal_gripper = cfg.gripper_close_position
                self._require_deadman_release = True
                print("[joystick] returning to safe_home...")

        # Rising-edge LB+Y switches Cartesian -> Joint (one-way, matching cartesian_node).
        if lb and self.control_mode == "cartesian" and self._rising(buttons, cfg.joint_mode_button):
            self.control_mode = "joint"
            self.target_pose = None
            self._require_deadman_release = True
            print("[joystick] switched to JOINT mode (release and re-hold LB to move J1-J6).")

        # Rising-edge LB+A (force grasp) / LB+B (open gripper).
        if lb and not (btn_a and btn_b):
            if self._rising(buttons, cfg.close_button):
                self.target_gripper = cfg.gripper_close_position
                self._gripper_jog_moving = False
                self._gripper_jog_vel = 0.0
                self._ramp_goal_ros = None
                print("[joystick] gripper closing with stall/torque guard")
            elif self._rising(buttons, cfg.open_button):
                self.target_gripper = cfg.gripper_open_position
                self._gripper_jog_moving = False
                self._gripper_jog_vel = 0.0
                self._ramp_goal_ros = None
                print("[joystick] gripper opening")

        self._prev_buttons = list(buttons)

        # Active deadman motion (requires releasing LB once after mode switch / homing).
        if lb and not self._require_deadman_release:
            self._ramp_goal_ros = None
            self._ramp_goal_gripper = None
            self._ramp_vel_scale = 0.0

            if not self._was_deadman:
                if current_motor_pos is not None:
                    self.target_ros = np.clip(self._motor_to_ros(current_motor_pos[:6]), self.lower_ros, self.upper_ros)
                self.target_pose = self.kinematics.fk_pose6(self.target_ros) if self.control_mode == "cartesian" else None
                self._smoothed_cart_vel.fill(0.0)
                self._smoothed_joint_vel.fill(0.0)
                self._gripper_jog_moving = False
                self._gripper_jog_vel = 0.0
            self._was_deadman = True

            cur_grip = float(current_motor_pos[6]) if current_motor_pos is not None else self.target_gripper
            self._update_gripper_triggers(axes, cur_grip, dt)

            if self.control_mode == "joint":
                desired_vel = np.array(
                    [
                        shape_stick(self._axis(axes, ax), cfg.deadzone, cfg.stick_expo) * sign * min(speed, self.effective_max_joint_speed)
                        for ax, sign, speed in zip(cfg.joint_axis_indices, cfg.joint_axis_signs, cfg.joint_max_speeds)
                    ],
                    dtype=np.float64,
                )
                self._smoothed_joint_vel = self._slew_velocity(
                    self._smoothed_joint_vel,
                    desired_vel,
                    np.full(6, cfg.max_joint_accel, dtype=np.float64),
                    cfg.decel_multiplier,
                    dt,
                )
                self.target_ros = np.clip(self.target_ros + self._smoothed_joint_vel * dt, self.lower_ros, self.upper_ros)
            else:
                if self.target_pose is None:
                    self.target_pose = self.kinematics.fk_pose6(self.target_ros)
                desired_cart = np.array(
                    [
                        shape_stick(self._axis(axes, ax), cfg.deadzone, cfg.stick_expo) * sign * speed
                        for ax, sign, speed in zip(cfg.axis_indices, cfg.axis_signs, cfg.max_speeds)
                    ],
                    dtype=np.float64,
                )
                # Keep diagonal XYZ speed equal to axis max speed (avoid 1.41x diagonal surge).
                xyz_norm = float(np.linalg.norm(desired_cart[:3]))
                xyz_cap = float(max(cfg.max_speeds[:3]))
                if xyz_norm > xyz_cap > 0.0:
                    desired_cart[:3] *= xyz_cap / xyz_norm
                self._smoothed_cart_vel = self._slew_velocity(
                    self._smoothed_cart_vel,
                    desired_cart,
                    np.asarray(cfg.max_cart_accel, dtype=np.float64),
                    cfg.decel_multiplier,
                    dt,
                )
                if np.any(self._smoothed_cart_vel != 0.0):
                    candidate = [p + float(v) * dt for p, v in zip(self.target_pose, self._smoothed_cart_vel)]
                    candidate[3:] = [math.atan2(math.sin(a), math.cos(a)) for a in candidate[3:]]
                    sol = self.kinematics.solve_ik(
                        candidate,
                        self.target_ros,
                        self.lower_ros,
                        self.upper_ros,
                        max_joint_step=cfg.max_joint_step,
                    )
                    if sol is not None:
                        delta = sol - self.target_ros
                        dist = float(np.max(np.abs(delta)))
                        scale = min(1.0, self.effective_max_joint_speed * dt / dist) if dist > 1e-12 else 1.0
                        self.target_ros = np.clip(self.target_ros + delta * scale, self.lower_ros, self.upper_ros)
                        self.target_pose = candidate if scale == 1.0 else self.kinematics.fk_pose6(self.target_ros)
                    else:
                        self._smoothed_cart_vel.fill(0.0)
        else:
            self._was_deadman = False
            self.target_pose = None
            self._smoothed_cart_vel.fill(0.0)
            self._smoothed_joint_vel.fill(0.0)
            if self._ramp_goal_ros is not None:
                diff = self._ramp_goal_ros - self.target_ros
                max_delta = float(np.max(np.abs(diff)))
                self._ramp_vel_scale = min(self.effective_home_speed, self._ramp_vel_scale + cfg.max_joint_accel * dt)
                step = self._ramp_vel_scale * dt
                if max_delta <= step:
                    self.target_ros[:] = self._ramp_goal_ros
                    if self._ramp_goal_gripper is not None:
                        self.target_gripper = self._ramp_goal_gripper
                    self._ramp_goal_ros = None
                    self._ramp_goal_gripper = None
                    self._ramp_vel_scale = 0.0
                else:
                    self.target_ros = np.clip(self.target_ros + diff * (step / max_delta), self.lower_ros, self.upper_ros)
                    if self._ramp_goal_gripper is not None:
                        self.target_gripper = float(
                            np.clip(self._ramp_goal_gripper, self.lower_motor[6], self.upper_motor[6])
                        )
            else:
                self._ramp_vel_scale = 0.0

        return self.current_motor_target()


def _run_probe(device: str) -> None:
    joy = LinuxJoystick(device)
    joy.connect()
    print(f"Probing {device} (Ctrl+C to stop). Move sticks/triggers and press LB/A/B/X/Y/RB:")
    try:
        while True:
            axes, buttons = joy.read()
            active_axes = [f"a{i}={v:+.2f}" for i, v in enumerate(axes) if abs(v) > 0.05]
            active_btns = [f"b{i}" for i, b in enumerate(buttons) if b]
            print(f"\raxes=[{', '.join(active_axes):45s}] btns=[{', '.join(active_btns):15s}]", end="", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        joy.disconnect()


def _run_standalone_teleop(args) -> None:
    if str(EMBODIED_SRC_DIR) not in sys.path:
        sys.path.insert(0, str(EMBODIED_SRC_DIR))
    root_dir = Path(__file__).resolve().parents[1]
    if str(root_dir) not in sys.path:
        sys.path.insert(0, str(root_dir))

    from utils.data_collection import load_motor_calibration
    from zekeep_embodied.gripper_guard import GripperStallGuard, read_arm_state_fresh
    from zekeeparm_SDK.actuator import RebotArm

    calibrations, lower_limits, upper_limits = load_motor_calibration(args.hardware_config)
    safe_home_ros, ready_pose_ros = load_preset_poses_ros_rad(args.hardware_config)
    joy_cfg = JoystickConfig.from_yaml(
        args.joystick_config,
        device=args.device,
        control_mode=args.mode,
    )
    joy = LinuxJoystick(joy_cfg.device)
    joy.connect()

    arm = RebotArm(args.hw_yaml)
    guard = GripperStallGuard.from_hardware_yaml(args.hardware_config)
    arm.connect()
    try:
        if not arm.arm.mode_pos_vel():
            raise RuntimeError("Failed to switch arm group to POS_VEL mode")
        if arm.has_gripper and not guard.configure_arm(arm):
            raise RuntimeError("Failed to switch gripper group to MIT mode")
        arm.enable_all()

        pos0, _, _ = read_arm_state_fresh(arm, timeout_s=0.5)
        mapper = JoystickArmMapper(
            joy_cfg,
            calibrations,
            lower_limits,
            upper_limits,
            pos0,
            safe_home_ros=safe_home_ros,
            ready_pose_ros=ready_pose_ros,
            motor_vlim=load_min_arm_vlim(args.hw_yaml),
        )
        print(
            f"Pure-SDK joystick teleop ready (mode={mapper.control_mode})!\n"
            "  Cartesian: Hold LB + LY/LX/RY=X/Y/Z, D-pad Y/X=Roll/Pitch, RX=Yaw | LB+Y -> Joint mode\n"
            "  Joint:     Hold LB + LX/LY=J1/J2, RY/RX=J3/J4, D-pad X/Y=J5/J6\n"
            "  Gripper:   LB+A=close(stall guard) | LB+B=open | LB+LT/RT=proportional jog\n"
            "  Poses:     X=safe_home | RB+X=ready_pose | Ctrl+C=disable & exit"
        )
        period = 1.0 / max(float(args.rate), 1.0)
        cur_pos = pos0[:7].copy()
        while True:
            t0 = time.perf_counter()
            axes, buttons = joy.read()
            if guard.last_feedback is not None:
                cur_pos[6] = guard.last_feedback[0]
            target = mapper.update(axes, buttons, cur_pos)
            arm.arm.send_pos_vel(target[:6])
            if arm.has_gripper:
                guard.send(arm, float(target[6]))
            cur_pos[:6] = target[:6]
            sleep_s = period - (time.perf_counter() - t0)
            if sleep_s > 0:
                time.sleep(sleep_s)
    except KeyboardInterrupt:
        print("\nKeyboardInterrupt: disabling arm cleanly.")
    finally:
        arm.disconnect()
        joy.disconnect()


def main() -> None:
    parser = argparse.ArgumentParser(description="Pure-SDK Linux joystick probe / teleop for Zekeeparm.")
    parser.add_argument("--device", type=str, default="/dev/input/js0", help="Linux joystick device path.")
    parser.add_argument("--joystick_config", type=str, default=None, help="Path to zikway_cartesian.yaml or zikway.yaml.")
    parser.add_argument("--mode", choices=("cartesian", "joint"), default=None, help="Override control mode.")
    parser.add_argument("--hardware_config", type=str, default=None, help="Path to zekeep_hardware.yaml.")
    parser.add_argument("--hw_yaml", type=str, default=None, help="Optional RebotArm YAML override.")
    parser.add_argument("--rate", type=float, default=50.0, help="Control loop rate (Hz).")
    parser.add_argument("--probe", action="store_true", help="Print live gamepad axes/buttons without motors.")
    parser.add_argument("--teleop", action="store_true", help="Run standalone pure-SDK joystick teleop.")
    args = parser.parse_args()
    if args.teleop:
        _run_standalone_teleop(args)
    else:
        _run_probe(args.device)


if __name__ == "__main__":
    main()
