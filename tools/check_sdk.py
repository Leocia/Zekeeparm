"""Check SDK imports, DM defaults, and model paths without connecting hardware."""

import importlib
from importlib.metadata import version
import inspect
from pathlib import Path
import pkgutil
import sys
from xml.etree import ElementTree as ET
import yaml
import pinocchio

ROOT = Path(__file__).resolve().parents[1]
SDK_ROOT = ROOT / "zekeeparm_SDK"
sys.path.insert(0, str(SDK_ROOT))
sys.path.insert(0, str(ROOT / "src/zekeep_grasp"))

import zekeeparm_SDK
from zekeeparm_SDK.actuator import RebotArm, load_cfg
from zekeeparm_SDK.controllers import RebotArmEndPose
from zekeeparm_SDK.kinematics import get_end_effector_frame, load_robot_model
from zekeeparm_SDK.kinematics.robot_model import _resolve_urdf
from drivers.robot.grasp_driver import (
    GRIPPER_MAX_DISTANCE_M,
    GRIPPER_OPEN_POSITION_RAD,
    gripper_distance_to_motor_position,
    ensure_rebot_sdk_in_syspath,
    selected_arm_config,
    selected_hardware_yaml,
)


def main():
    assert version("numpy") == "1.26.4", "SDK requires NumPy 1.26.4; see docs/SDK_INSTALL.md"
    assert pinocchio.__version__ == "3.9.0", pinocchio.__file__
    assert version("pin") == "3.9.0", "SDK requires Conda Pinocchio 3.9.0; see docs/SDK_INSTALL.md"
    assert version("motorbridge") == "0.6.1", "SDK requires MotorBridge 0.6.1; see docs/SDK_INSTALL.md"
    assert Path(zekeeparm_SDK.__file__).resolve().parent == SDK_ROOT / "zekeeparm_SDK"
    for module in pkgutil.walk_packages(zekeeparm_SDK.__path__, "zekeeparm_SDK."):
        importlib.import_module(module.name)
    assert sorted(p.name for p in (SDK_ROOT / "config").glob("*.yaml")) == [
        "rebotarm_dm.yaml"
    ]
    assert not (SDK_ROOT / "urdf").exists()
    assert ensure_rebot_sdk_in_syspath() == SDK_ROOT
    assert ensure_rebot_sdk_in_syspath("../../zekeeparm_SDK") == SDK_ROOT
    assert selected_hardware_yaml() == SDK_ROOT / "config/rebotarm_dm.yaml"
    assert selected_arm_config().arm_type == "dm"
    assert selected_arm_config().controller_mode == "mit"
    assert selected_arm_config(controller_mode="mit").controller_mode == "mit"
    assert selected_arm_config(controller_mode="posvel").controller_mode == "posvel"
    assert inspect.signature(RebotArmEndPose).parameters["arm_control_mode"].default == "posvel"
    grasp = yaml.safe_load((ROOT / "src/zekeep_grasp/config/default.yaml").read_text())
    assert grasp["official_sdk"]["arm_control_mode"] == "posvel"
    assert GRIPPER_OPEN_POSITION_RAD == 1.30
    sdk_gripper = yaml.safe_load((SDK_ROOT / "config/rebotarm_dm.yaml").read_text())["gripper"]
    assert sdk_gripper["position_limits"]["open"] == GRIPPER_OPEN_POSITION_RAD
    assert sdk_gripper["max_width_m"] == grasp["robot"]["gripper_max_width_m"] == GRIPPER_MAX_DISTANCE_M == 0.062
    urdf = ET.parse(ROOT / "src/zekeep_bringup/description/urdf/sixaxis.urdf")
    srdf = ET.parse(ROOT / "src/zekeep_moveit_config/config/zekeep.srdf")
    for joint in ("gripper_joint", "right_joint"):
        limit = urdf.find(f'joint[@name="{joint}"]/limit')
        assert float(limit.get("upper")) == GRIPPER_MAX_DISTANCE_M / 2, joint
    opened = srdf.find('group_state[@name="open"][@group="gripper"]/joint[@name="gripper_joint"]')
    assert float(opened.get("value")) == GRIPPER_MAX_DISTANCE_M / 2
    assert grasp["robot"]["gripper"]["dm"]["angle_open"] == GRIPPER_OPEN_POSITION_RAD
    assert gripper_distance_to_motor_position(GRIPPER_MAX_DISTANCE_M) == GRIPPER_OPEN_POSITION_RAD
    try:
        gripper_distance_to_motor_position(GRIPPER_MAX_DISTANCE_M, open_position_rad=1.31)
    except ValueError:
        pass
    else:
        raise AssertionError("Vision accepted an out-of-range gripper target")
    for path in (ROOT / "src/zekeep_bringup/config").glob("zekeep_hardware*.yaml"):
        hardware = yaml.safe_load(path.read_text())["models"]["sixaxis"]["overrides"]
        expected = "posvel"
        assert hardware["control"]["arm_control_mode"] == expected, path
        assert hardware["gripper"]["position_limits"]["open"] == GRIPPER_OPEN_POSITION_RAD, path
        assert hardware["joint_calibration"]["gripper"]["hard_upper"] == GRIPPER_OPEN_POSITION_RAD, path
        assert hardware["gripper"]["max_width_m"] == GRIPPER_MAX_DISTANCE_M, path
        assert not hardware["control"]["motion_authorized"], path
    try:
        selected_arm_config(controller_mode="invalid")
    except ValueError:
        pass
    else:
        raise AssertionError("Invalid controller mode was accepted")
    arm = RebotArm()
    assert not arm._connected
    assert arm.hardware_yaml == "rebotarm_dm.yaml"
    assert arm.num_joints == 7 and arm.has_gripper
    assert all(j.vendor == "damiao" for j in load_cfg()["joints"])
    urdf_path, _ = _resolve_urdf()
    assert Path(urdf_path).resolve() == ROOT / "src/zekeep_grasp/config/sixaxis.urdf"
    model = load_robot_model()
    assert model.existFrame(get_end_effector_frame())
    assert model.nq == 6
    assert list(model.names)[1:] == [f"joint{i}" for i in range(1, 7)]
    controller = RebotArmEndPose.__new__(RebotArmEndPose)
    controller.set_gripper_target(1.30)
    for invalid in (-.01, 1.31, 1.35, 1.45, float("nan")):
        try:
            controller.set_gripper_target(invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("SDK accepted an out-of-range gripper target")
    assert controller._gripper_target == 1.30
    print("SDK imports, ROS model loading, and gripper limits: OK")


if __name__ == "__main__":
    main()
