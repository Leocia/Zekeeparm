"""Offline unit tests for Zekeeparm OpenPI adapter (no hardware or GPU required)."""

from __future__ import annotations

import ast
import math
from pathlib import Path
import sys
import tempfile

import numpy as np

OPENPI_ROOT = Path(__file__).resolve().parents[2]
INFERENCE_DIR = OPENPI_ROOT / "scripts" / "inference_python"
EXAMPLES_DIR = OPENPI_ROOT / "examples" / "zekeeparm"
for p in (INFERENCE_DIR, EXAMPLES_DIR):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from camera.zekeep_camera import OPENPI_TO_ZEKEEP_CAMERA, load_zekeep_camera_config
from convert_zekeep_to_lerobot import (
    detect_source_format,
    map_camera_name,
    resample_indices,
    resolve_units,
    to_motor_radians,
)
from robot.zekeeparm import ZekeepController, load_motor_limits_rad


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
        self.positions = np.array([0.1, -0.5, -0.4, 0.2, 0.0, 0.0, 0.6], dtype=np.float64)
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


def test_converter_helpers() -> None:
    assert resolve_units("auto", "degrees") == "degrees"
    assert resolve_units("auto", "radians") == "radians"
    assert resolve_units("radians", "degrees") == "radians"

    deg = np.array([0.0, -90.0, 90.0, 45.0, -45.0, 180.0, 60.0], dtype=np.float32)
    rad = to_motor_radians(deg, "degrees")
    assert np.allclose(rad, np.deg2rad(deg), atol=1e-6)
    assert np.allclose(to_motor_radians(rad, "radians"), rad, atol=1e-6)

    assert map_camera_name("global") == "cam_high"
    assert map_camera_name("wrist") == "cam_right_wrist"

    ts = np.linspace(0.0, 1.0, 31)
    idx = resample_indices(ts, 10)
    assert len(idx) == 11 and idx[0] == 0 and idx[-1] == 30

    with tempfile.TemporaryDirectory() as tmp:
        raw_ep = Path(tmp) / "raw" / "episode_0001"
        raw_ep.mkdir(parents=True)
        (raw_ep / "episode.json").write_text("{}")
        assert detect_source_format(Path(tmp) / "raw") == "raw"

        v3_meta = Path(tmp) / "v3" / "meta"
        v3_meta.mkdir(parents=True)
        (v3_meta / "info.json").write_text("{}")
        assert detect_source_format(Path(tmp) / "v3") == "lerobot_v3"


def test_motor_limits_and_controller() -> None:
    low, high = load_motor_limits_rad()
    assert low.shape == (7,) and high.shape == (7,)
    # joint2/3 have direction=-1 and ROS [0, 3.7], so motor space must be [-3.7, 0.0].
    assert math.isclose(low[1], -3.7, abs_tol=1e-6) and math.isclose(high[1], 0.0, abs_tol=1e-6)
    assert math.isclose(low[2], -3.7, abs_tol=1e-6) and math.isclose(high[2], 0.0, abs_tol=1e-6)
    # gripper has direction=+1 and [0.0, 1.30].
    assert math.isclose(low[6], 0.0, abs_tol=1e-6) and math.isclose(high[6], 1.30, abs_tol=1e-6)

    mock_arm = _MockArm()
    ctrl = ZekeepController(arm=mock_arm)
    ctrl.set_up(enable_arm=True)
    assert mock_arm.connected and mock_arm.enabled_all
    assert mock_arm.arm.mode == "pos_vel" and mock_arm.gripper.mode == "mit"

    state = ctrl.get_state()
    assert np.allclose(state["joint_position"], mock_arm.positions[:6])
    assert math.isclose(state["gripper"], 0.6)

    clipped_arm = ctrl.set_joint_position([10.0, 5.0, -10.0, 0.0, 0.0, 0.0])
    assert np.allclose(clipped_arm[:3], [2.58, 0.0, -3.7])
    assert np.allclose(mock_arm.arm.sent[-1], clipped_arm)

    clipped_grip = ctrl.set_gripper(9.0)
    assert math.isclose(clipped_grip, 1.30)
    assert math.isclose(mock_arm.gripper.sent[-1][0], 1.30)
    assert math.isclose(float(mock_arm.gripper.kp[0]), 5.0)
    assert math.isclose(float(mock_arm.gripper.kd[0]), 1.0)

    # Regression: pressing close from rest with resting torque >= 0.10 must NOT false-latch on tick 0.
    mock_arm.positions[6] = 1.30
    mock_arm.velocities[6] = 0.0
    mock_arm.torques[6] = -0.15
    ctrl.gripper_guard.send(mock_arm, 0.0, now=1.00)
    assert not ctrl.gripper_guard.is_latched
    assert math.isclose(mock_arm.gripper.sent[-1][0], 1.10, abs_tol=1e-6)

    # Free closing jump must cap MIT lead to closing_torque / kp_move (1.0 / 5.0 = 0.20 rad).
    mock_arm.positions[6] = 1.0
    mock_arm.velocities[6] = -0.5
    mock_arm.torques[6] = -0.2
    ctrl.gripper_guard.send(mock_arm, 0.0, now=1.02)
    assert not ctrl.gripper_guard.is_latched
    assert math.isclose(mock_arm.gripper.sent[-1][0], 0.80, abs_tol=1e-6)
    assert math.isclose(float(mock_arm.gripper.sent_mit_kwargs[-1]["tau"][0]), 0.0)

    # Stall on object (|vel| <= 0.05, |torq| >= 0.10 for >= 0.12s): latch contact_pos and hold at -0.30 N*m.
    mock_arm.positions[6] = 0.55
    mock_arm.velocities[6] = 0.01
    mock_arm.torques[6] = -0.25
    ctrl.gripper_guard.send(mock_arm, 0.0, now=1.10)
    assert not ctrl.gripper_guard.is_latched  # Not latched on single brief tick.
    ctrl.gripper_guard.send(mock_arm, 0.0, now=1.25)
    assert ctrl.gripper_guard.is_latched
    assert math.isclose(mock_arm.gripper.sent[-1][0], 0.55, abs_tol=1e-6)
    assert math.isclose(float(mock_arm.gripper.sent_mit_kwargs[-1]["tau"][0]), -0.30, abs_tol=1e-6)

    # Continued squeezing must NOT increase force or lower target past contact_pos.
    ctrl.gripper_guard.send(mock_arm, 0.0, now=1.27)
    assert math.isclose(mock_arm.gripper.sent[-1][0], 0.55, abs_tol=1e-6)
    assert math.isclose(float(mock_arm.gripper.sent_mit_kwargs[-1]["tau"][0]), -0.30, abs_tol=1e-6)

    # Opening past contact_pos + release_margin unlatches immediately.
    ctrl.gripper_guard.send(mock_arm, 0.80, now=1.30)
    assert not ctrl.gripper_guard.is_latched
    assert math.isclose(mock_arm.gripper.sent[-1][0], 0.80, abs_tol=1e-6)
    assert math.isclose(float(mock_arm.gripper.sent_mit_kwargs[-1]["tau"][0]), 0.0)

    # Empty closed hard stop with slight negative encoder noise clamps cleanly to 0.0 with tau=0.0.
    mock_arm.positions[6] = -0.005
    mock_arm.velocities[6] = 0.0
    mock_arm.torques[6] = -0.20
    ctrl.gripper_guard.send(mock_arm, 0.0, now=1.40)
    assert math.isclose(mock_arm.gripper.sent[-1][0], 0.0, abs_tol=1e-6)
    assert math.isclose(float(mock_arm.gripper.sent_mit_kwargs[-1]["tau"][0]), 0.0)

    # Transient async stale feedback on gripper must retry and recover cleanly.
    flaky_calls = {"n": 0}
    orig_get_state = mock_arm.get_state

    def flaky_get_state():
        flaky_calls["n"] += 1
        if flaky_calls["n"] <= 2:
            raise RuntimeError("gripper: stale motor feedback")
        return orig_get_state()

    mock_arm.get_state = flaky_get_state
    mock_arm.positions[6] = 0.70
    mock_arm.velocities[6] = 0.0
    mock_arm.torques[6] = 0.0
    ctrl.set_gripper(0.70)
    assert flaky_calls["n"] == 3
    assert math.isclose(mock_arm.gripper.sent[-1][0], 0.70, abs_tol=1e-6)
    mock_arm.get_state = orig_get_state

    # Transient async stale feedback on gripper._read_feedback must drain RX and retry cleanly.
    from types import SimpleNamespace

    fb_state = {"polls": 0, "calls": 0}

    class _DummyCtrl:
        def poll_feedback_once(self):
            fb_state["polls"] += 1

    mock_arm.gripper._cm = {"damiao": _DummyCtrl()}

    def flaky_read_feedback(request_feedback: bool = True):
        fb_state["calls"] += 1
        if fb_state["polls"] < 3:
            raise RuntimeError("gripper: stale motor feedback")
        return [SimpleNamespace(pos=0.70, vel=0.0, torq=0.0)]

    mock_arm.gripper._read_feedback = flaky_read_feedback
    ctrl.set_gripper(0.70)
    assert fb_state["polls"] >= 3
    assert math.isclose(mock_arm.gripper.sent[-1][0], 0.70, abs_tol=1e-6)
    del mock_arm.gripper._read_feedback
    del mock_arm.gripper._cm

    ctrl.stop()
    ctrl.stop()  # Idempotent.
    assert mock_arm.disconnected_count == 1


def test_camera_config_and_openpi_configs() -> None:
    cameras_cfg, _ = load_zekeep_camera_config()
    assert "global" in cameras_cfg and "wrist" in cameras_cfg
    assert OPENPI_TO_ZEKEEP_CAMERA["cam_high"] == "global"
    assert OPENPI_TO_ZEKEEP_CAMERA["cam_right_wrist"] == "wrist"

    config_src = (OPENPI_ROOT / "src" / "openpi" / "training" / "config.py").read_text(encoding="utf-8")
    tree = ast.parse(config_src)
    found: dict[str, dict[str, object]] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "TrainConfig":
            kw = {k.arg: k.value for k in node.keywords if k.arg}
            name_node = kw.get("name")
            if isinstance(name_node, ast.Constant) and isinstance(name_node.value, str):
                if name_node.value.endswith("_zekeep"):
                    data_call = kw.get("data")
                    assert isinstance(data_call, ast.Call)
                    data_kw = {k.arg: k.value for k in data_call.keywords if k.arg}
                    found[name_node.value] = {
                        "use_delta": getattr(data_kw.get("use_delta_joint_actions"), "value", None),
                        "adapt_to_pi": getattr(data_kw.get("adapt_to_pi"), "value", None),
                    }
    expected = {
        "pi0_base_full_zekeep",
        "pi05_base_full_zekeep",
        "pi0_rtc_inference_zekeep",
        "pi05_rtc_inference_zekeep",
    }
    assert set(found) == expected, f"Expected {expected}, found {set(found)}"
    for name, flags in found.items():
        assert flags["use_delta"] is False, f"{name} must set use_delta_joint_actions=False"
        assert flags["adapt_to_pi"] is False, f"{name} must set adapt_to_pi=False"


if __name__ == "__main__":
    test_converter_helpers()
    test_motor_limits_and_controller()
    test_camera_config_and_openpi_configs()
    print("test_zekeep_openpi: ALL PASSED")
