"""Offline unit tests for Zekeeparm aloha_act and data_collection adapters (no hardware/GPU)."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import tempfile

import numpy as np
import yaml

ALOHA_ROOT = Path(__file__).resolve().parent
WORKSPACE_ROOT = ALOHA_ROOT.parents[1]
DATA_COLL_ROOT = WORKSPACE_ROOT / "third_party" / "data_collection"
OPENPI_EXAMPLES = WORKSPACE_ROOT / "third_party" / "openpi" / "examples" / "zekeeparm"

for p in (ALOHA_ROOT, DATA_COLL_ROOT, OPENPI_EXAMPLES):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from convert_zekeep_to_hdf5 import (
    detect_source_format as detect_act_source,
    map_camera_name,
    resolve_units,
    to_motor_radians,
)
from convert_zekeep_to_lerobot import detect_source_format as detect_openpi_source
from real_robot_env import RealRobotEnv, load_motor_limits_rad
from task_config import TASK_CONFIGS


class _MockGroup:
    def __init__(self, n: int):
        self.n = n
        self.mode = None
        self.enabled = False
        self.kp = None
        self.kd = None
        self.sent: list[np.ndarray] = []
        self.sent_mit_kwargs: list[dict] = []

    def mode_pos_vel(self) -> bool:
        self.mode = "pos_vel"
        return True

    def mode_mit(self, kp=None, kd=None) -> bool:
        self.mode = "mit"
        self.kp = kp
        self.kd = kd
        return True

    def enable(self) -> None:
        self.enabled = True

    def send_pos_vel(self, pos: np.ndarray) -> None:
        arr = np.asarray(pos, dtype=np.float64)
        assert arr.shape == (self.n,)
        self.sent.append(arr.copy())

    def send_mit(self, pos: np.ndarray, vel=None, kp=None, kd=None, tau=None) -> None:
        arr = np.asarray(pos, dtype=np.float64)
        assert arr.shape == (self.n,)
        self.sent.append(arr.copy())
        self.sent_mit_kwargs.append({"vel": vel, "kp": kp, "kd": kd, "tau": tau})


class _MockArm:
    def __init__(self):
        self.connected = False
        self.enabled_all = False
        self.disconnected_count = 0
        self.has_gripper = True
        self.arm = _MockGroup(6)
        self.gripper = _MockGroup(1)
        self.positions = np.array([0.1, -0.6, -0.5, 0.2, 0.0, 0.0, 0.5], dtype=np.float64)
        self.velocities = np.zeros(7, dtype=np.float64)
        self.torques = np.zeros(7, dtype=np.float64)

    def connect(self) -> None:
        self.connected = True

    def enable_all(self) -> None:
        self.enabled_all = True
        self.arm.enable()
        self.gripper.enable()

    def get_positions(self) -> np.ndarray:
        return self.positions.copy()

    def get_state(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        return self.positions.copy(), self.velocities.copy(), self.torques.copy()

    def disconnect(self) -> None:
        self.connected = False
        self.disconnected_count += 1


class _MockCamera:
    def __init__(self):
        self.closed = False

    def snapshot(self):
        return np.zeros((16, 16, 3), dtype=np.uint8), 0.0, 1

    def close(self):
        self.closed = True


def test_task_config_and_converters() -> None:
    assert set(TASK_CONFIGS) == {"zekeep_pick_place"}
    cfg = TASK_CONFIGS["zekeep_pick_place"]
    assert cfg["state_dim"] == 7
    assert cfg["camera_names"] == ["cam_right_wrist", "cam_high"]

    assert resolve_units("auto", "degrees") == "degrees"
    assert resolve_units("auto", "radians") == "radians"
    deg = np.array([0.0, -90.0, -45.0, 30.0, 0.0, 0.0, 45.0], dtype=np.float32)
    rad = to_motor_radians(deg, "degrees")
    assert np.allclose(rad, np.deg2rad(deg), atol=1e-6)
    assert map_camera_name("global") == "cam_high"
    assert map_camera_name("wrist") == "cam_right_wrist"

    with tempfile.TemporaryDirectory() as tmp:
        raw_ep = Path(tmp) / "raw" / "episode_0001"
        raw_ep.mkdir(parents=True)
        (raw_ep / "episode.json").write_text("{}")
        assert detect_act_source(Path(tmp) / "raw") == "raw"

        v3_meta = Path(tmp) / "v3" / "meta"
        v3_meta.mkdir(parents=True)
        (v3_meta / "info.json").write_text("{}")
        assert detect_act_source(Path(tmp) / "v3") == "lerobot_v3"

        h5_dir = Path(tmp) / "h5"
        h5_dir.mkdir(parents=True)
        (h5_dir / "episode_0.hdf5").write_bytes(b"")
        assert detect_openpi_source(h5_dir) == "hdf5"


def test_aloha_real_robot_env() -> None:
    low, high = load_motor_limits_rad()
    assert low.shape == (7,) and high.shape == (7,)
    assert math.isclose(low[1], -3.7, abs_tol=1e-6) and math.isclose(high[1], 0.0, abs_tol=1e-6)
    assert math.isclose(low[6], 0.0, abs_tol=1e-6) and math.isclose(high[6], 1.30, abs_tol=1e-6)

    mock_arm = _MockArm()
    mock_cams = {"cam_right_wrist": _MockCamera(), "cam_high": _MockCamera()}
    env = RealRobotEnv({"task_name": "zekeep_pick_place"}, arm=mock_arm, cameras=mock_cams)
    assert mock_arm.connected and mock_arm.enabled_all
    assert mock_arm.arm.mode == "pos_vel" and mock_arm.gripper.mode == "mit"

    try:
        env.step(np.zeros(14))
    except ValueError:
        assert not mock_arm.arm.sent
    else:
        raise AssertionError("A 14D command must not reach the single arm")

    clipped = env.step([10.0, 5.0, -10.0, 0.0, 0.0, 0.0, 9.0])
    assert np.allclose(clipped, [2.58, 0.0, -3.7, 0.0, 0.0, 0.0, 1.30])
    assert np.allclose(mock_arm.arm.sent[-1], clipped[:6])
    assert math.isclose(mock_arm.gripper.sent[-1][0], 1.30)

    # Verify stall latch ignores initial breakaway tick and locks after >=0.12s sustained contact.
    mock_arm.positions[6] = 0.60
    mock_arm.velocities[6] = 0.0
    mock_arm.torques[6] = -0.20
    env.gripper_guard.send(mock_arm, 0.10, now=1.00)
    assert not env.gripper_guard.is_latched
    env.gripper_guard.send(mock_arm, 0.10, now=1.02)
    env.gripper_guard.send(mock_arm, 0.10, now=1.15)
    assert env.gripper_guard.is_latched
    assert math.isclose(mock_arm.gripper.sent[-1][0], 0.60, abs_tol=1e-6)
    assert math.isclose(float(mock_arm.gripper.sent_mit_kwargs[-1]["tau"][0]), -0.30, abs_tol=1e-6)

    env.stop()
    env.stop()
    assert mock_arm.disconnected_count == 1
    assert all(c.closed for c in mock_cams.values())


def test_data_collection_configs_and_calibration() -> None:
    for cfg_name in ("zekeep_master_slave.yaml", "zekeep_joystick.yaml", "zekeep_ros.yaml"):
        data = yaml.safe_load((DATA_COLL_ROOT / "cfg" / cfg_name).read_text(encoding="utf-8"))
        assert data["camera_cfg"]["camera_names"] == ["cam_right_wrist", "cam_high"]
        assert data["hdf5_cfg"]["task_name"] == "zekeep_pick_place"

    # Verify motor calibration and ROS->motor radian conversion without importing omegaconf/h5py.
    hw_data = yaml.safe_load((WORKSPACE_ROOT / "src/zekeep_bringup/config/zekeep_hardware.yaml").read_text())
    overrides = hw_data["models"][hw_data["default_model"]]["overrides"]
    j2 = overrides["joint_calibration"]["joint2"]
    assert j2["direction"] == -1 and j2["hard_lower"] == 0.0 and j2["hard_upper"] == 3.7


def test_sdk_joystick_mapper() -> None:
    import importlib.util

    spec = importlib.util.spec_from_file_location(
        "dc_joystick_input", DATA_COLL_ROOT / "utils" / "joystick_input.py"
    )
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    JoystickArmMapper = mod.JoystickArmMapper
    JoystickConfig = mod.JoystickConfig
    load_preset_poses_ros_rad = mod.load_preset_poses_ros_rad

    hw_path = WORKSPACE_ROOT / "src/zekeep_bringup/config/zekeep_hardware.yaml"
    hw_data = yaml.safe_load(hw_path.read_text(encoding="utf-8"))
    cal_map = hw_data["models"][hw_data["default_model"]]["overrides"]["joint_calibration"]
    cals = [cal_map[name] for name in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")]
    low, high = load_motor_limits_rad(hw_path)
    safe_home_ros, ready_pose_ros = load_preset_poses_ros_rad(hw_path)
    cfg = JoystickConfig.from_yaml()  # Default: zikway_cartesian.yaml
    assert cfg.control_mode == "cartesian"

    # Start at ready_pose (well inside workspace, away from joint limits) in motor coords.
    init_motor = np.concatenate([-ready_pose_ros, [1.0]])
    mapper = JoystickArmMapper(
        cfg, cals, low, high, init_motor, safe_home_ros=safe_home_ros, ready_pose_ros=ready_pose_ros
    )

    # Deadman released -> zero movement even when stick deflected.
    axes = [0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0]
    btns = [0] * 12
    out = mapper.update(axes, btns, init_motor, now=1.0)
    assert np.allclose(out, init_motor)

    # Hold LB + LY (+1.0 -> +X in base_link): smooth acceleration ramp + vlim-synced joint scaling.
    assert math.isclose(mapper.effective_max_joint_speed, 0.46, abs_tol=1e-6)
    p0 = mapper.kinematics.fk_pose6(mapper.target_ros)
    btns[cfg.deadman_button] = 1
    out = mapper.update(axes, btns, init_motor, now=1.02)
    p1 = mapper.kinematics.fk_pose6(mapper.target_ros)
    dx_first = p1[0] - p0[0]
    assert 0.0 < dx_first < 0.0005  # Accel-limited: 0.25 * 0.02^2 = 0.00010 m, not 0.003 m jump.
    # After 5 ticks of holding full stick, velocity ramps up smoothly without exceeding motor vlim.
    for k in range(2, 7):
        prev = out.copy()
        out = mapper.update(axes, btns, out, now=1.00 + k * 0.02)
        assert float(np.max(np.abs(out[:6] - prev[:6]))) <= mapper.effective_max_joint_speed * 0.02 + 1e-6
    p2 = mapper.kinematics.fk_pose6(mapper.target_ros)
    assert p2[0] > p1[0] + 5e-4 and abs(p2[1] - p0[1]) < 5e-4 and abs(p2[2] - p0[2]) < 5e-4

    # LB+A closes gripper to 0.0; LB+B opens to 1.30.
    btns[cfg.close_button] = 1
    out = mapper.update([0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0], btns, out, now=1.04)
    assert math.isclose(out[6], 0.0)
    btns[cfg.close_button] = 0
    btns[cfg.open_button] = 1
    out = mapper.update([0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0], btns, out, now=1.06)
    assert math.isclose(out[6], 1.30)

    # LB+Y switches to joint mode; requires releasing & re-holding LB (matching cartesian_node).
    btns[cfg.open_button] = 0
    btns[cfg.joint_mode_button] = 1
    out_locked = mapper.update([1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0], btns, out, now=1.08)
    assert mapper.control_mode == "joint" and np.allclose(out_locked[:6], out[:6])
    btns = [0] * 12
    mapper.update([0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0], btns, out_locked, now=1.10)
    btns[cfg.deadman_button] = 1
    out_j = mapper.update([1.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0], btns, out_locked, now=1.12)
    assert out_j[0] > out_locked[0] and out_j[1] < out_locked[1]

    # Release LB and press X -> starts smooth ramp toward safe_home (0.0) and closes gripper.
    btns = [0] * 12
    btns[cfg.safe_home_button] = 1
    before = mapper.target_ros.copy()
    out_home = mapper.update([0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0], btns, out_j, now=1.14)
    assert np.linalg.norm(mapper.target_ros - safe_home_ros) < np.linalg.norm(before - safe_home_ros)
    assert math.isclose(out_home[6], 0.0)


if __name__ == "__main__":
    test_task_config_and_converters()
    test_aloha_real_robot_env()
    test_data_collection_configs_and_calibration()
    test_sdk_joystick_mapper()
    print("test_zekeep_act_and_collection: ALL PASSED")
