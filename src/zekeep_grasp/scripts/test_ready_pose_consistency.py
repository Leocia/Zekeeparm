"""Offline ready-pose consistency tests. No robot, no camera.

Ready pose single source of truth is ``official_sdk.ready_joints`` in
``config/default.yaml``. This test fails if any of the other copies
drift from it:

1. config/default.yaml  official_sdk.ready_joints   (source)
2. config/default.yaml  robot.ready_pose            (FK of source)
3. drivers/robot/official_sdk_robot.py              (must read config,
                                                     no hardcoded copy)
4. zekeep_moveit_config/config/zekeep.srdf          ready_pose group_state
5. zekeep_bringup/config/zekeep_hardware.yaml       follow ready_pose

Run with the zekeeparm environment (needs numpy, yaml, pinocchio):

    python scripts/test_ready_pose_consistency.py
    python -m pytest scripts/test_ready_pose_consistency.py
"""

from __future__ import annotations

import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pinocchio as pin
import yaml

GRASP_ROOT = Path(__file__).resolve().parents[1]
SRC_ROOT = GRASP_ROOT.parent
DEFAULT_YAML = GRASP_ROOT / "config/default.yaml"
URDF = GRASP_ROOT / "config/sixaxis.urdf"
ROBOT_PY = GRASP_ROOT / "drivers/robot/official_sdk_robot.py"
SRDF = SRC_ROOT / "zekeep_moveit_config/config/zekeep.srdf"
HARDWARE_YAML = SRC_ROOT / "zekeep_bringup/config/zekeep_hardware.yaml"

JOINT_TOL = 1e-9
POSE_TOL = 1e-5  # robot.ready_pose is stored rounded to 6 decimals


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


ready_config = _load_module(
    "ready_config", GRASP_ROOT / "drivers/robot/ready_config.py"
)
transforms = _load_module("transforms", GRASP_ROOT / "utils/transforms.py")


def _cfg():
    return yaml.safe_load(DEFAULT_YAML.read_text(encoding="utf-8"))


def _source_ready_joints():
    return np.asarray(_cfg()["official_sdk"]["ready_joints"], dtype=np.float64)


def _reduced_model():
    model = pin.buildModelFromUrdf(str(URDF))
    finger_ids = [
        model.getJointId(name)
        for name in ("gripper_joint", "right_joint")
        if model.existJointName(name)
    ]
    if finger_ids:
        model = pin.buildReducedModel(model, finger_ids, pin.neutral(model))
    assert model.nq == 6, f"expected 6-joint model, got {model.nq}"
    return model


def _joint_limits():
    model = _reduced_model()
    return np.column_stack(
        [model.lowerPositionLimit, model.upperPositionLimit]
    ).astype(np.float64)


def _find_ready_positions(node):
    """Recursively find ready_pose.positions in the hardware yaml."""
    if isinstance(node, dict):
        ready = node.get("ready_pose")
        if isinstance(ready, dict) and "positions" in ready:
            return ready["positions"]
        for value in node.values():
            found = _find_ready_positions(value)
            if found is not None:
                return found
    elif isinstance(node, list):
        for item in node:
            found = _find_ready_positions(item)
            if found is not None:
                return found
    return None


def test_source_parses_and_within_limits():
    parsed = ready_config.parse_ready_joints(
        _cfg()["official_sdk"], _joint_limits()
    )
    assert np.allclose(parsed, _source_ready_joints(), atol=JOINT_TOL)


def test_robot_ready_pose_is_fk_of_source():
    model = _reduced_model()
    data = model.createData()
    q = _source_ready_joints()
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    frame_id = model.getFrameId("official_tcp")
    pose = np.asarray(
        transforms.mat4_to_pose6d(data.oMf[frame_id].homogeneous),
        dtype=np.float64,
    )
    stored = _cfg()["robot"]["ready_pose"]
    expected = np.array(
        [stored[k] for k in ("x", "y", "z", "roll", "pitch", "yaw")],
        dtype=np.float64,
    )
    assert np.allclose(pose, expected, atol=POSE_TOL), (
        f"robot.ready_pose {expected} != FK(ready_joints) {pose}"
    )


def test_no_hardcoded_copy_in_robot_code():
    text = ROBOT_PY.read_text(encoding="utf-8")
    assert "READY_JOINTS = " not in text, "hardcoded READY_JOINTS is back"
    assert "READY_POSE = " not in text, "hardcoded READY_POSE is back"
    assert "parse_ready_joints" in text, "robot code must read config ready_joints"


def test_srdf_matches_source():
    root = ET.parse(SRDF).getroot()
    state = None
    for group_state in root.iter("group_state"):
        if group_state.get("name") == "ready_pose":
            state = group_state
            break
    assert state is not None, "SRDF ready_pose group_state missing"
    values = {
        joint.get("name"): float(joint.get("value"))
        for joint in state.iter("joint")
    }
    srdf = np.array([values[f"joint{i}"] for i in range(1, 7)])
    assert np.allclose(srdf, _source_ready_joints(), atol=JOINT_TOL), (
        f"SRDF ready_pose {srdf} != ready_joints {_source_ready_joints()}"
    )


def test_hardware_follow_matches_source():
    hardware = yaml.safe_load(HARDWARE_YAML.read_text(encoding="utf-8"))
    positions = _find_ready_positions(hardware)
    assert positions is not None, "hardware ready_pose.positions missing"
    assert np.allclose(
        np.asarray(positions, dtype=np.float64),
        _source_ready_joints(),
        atol=JOINT_TOL,
    ), f"hardware ready_pose {positions} != ready_joints {_source_ready_joints()}"


def _expect_value_error(cfg, limits=None):
    try:
        ready_config.parse_ready_joints(cfg, limits)
    except ValueError:
        return
    raise AssertionError(f"expected ValueError for {cfg!r}")


def test_parse_rejects_missing_and_invalid():
    limits = _joint_limits()
    good = [0.0, 0.698131701, 0.698131701, -0.610865238, 0.0, 0.0]
    _expect_value_error({}, limits)                       # missing: no fallback
    _expect_value_error({"ready_joints": None}, limits)
    _expect_value_error({"ready_joints": good[:5]}, limits)   # wrong count
    _expect_value_error({"ready_joints": good + [0.0]}, limits)
    _expect_value_error(
        {"ready_joints": [0.0, float("nan"), 0.0, 0.0, 0.0, 0.0]}, limits
    )
    _expect_value_error(
        {"ready_joints": [0.0, float("inf"), 0.0, 0.0, 0.0, 0.0]}, limits
    )
    _expect_value_error(
        {"ready_joints": [True, 0.0, 0.0, 0.0, 0.0, 0.0]}, limits
    )
    outside = list(good)
    outside[1] = float(limits[1, 1]) + 0.1               # beyond upper limit
    _expect_value_error({"ready_joints": outside}, limits)
    outside = list(good)
    outside[3] = float(limits[3, 0]) - 0.1               # beyond lower limit
    _expect_value_error({"ready_joints": outside}, limits)


if __name__ == "__main__":
    tests = [
        (name, fn)
        for name, fn in sorted(globals().items())
        if name.startswith("test_") and callable(fn)
    ]
    for name, fn in tests:
        fn()
        print(f"PASS {name}")
    print(f"{len(tests)}/{len(tests)} ready-pose consistency tests passed")
