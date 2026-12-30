"""Check ROS/SDK FK and six-axis IK in the vision environment, without hardware."""
from pathlib import Path
import sys
import yaml

import numpy as np
import pinocchio as pin

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/zekeep_grasp'))
from drivers.robot.official_sdk_robot import OfficialKinematics
from drivers.robot.ready_config import parse_ready_joints


def main():
    path = ROOT / 'src/zekeep_grasp/config/sixaxis.urdf'
    model = pin.buildModelFromUrdf(str(ROOT / 'src/zekeep_bringup/description/urdf/sixaxis.urdf'))
    kinematics = OfficialKinematics(path)
    config = yaml.safe_load(path.with_name("default.yaml").read_text(encoding="utf-8"))
    ready_joints = parse_ready_joints(config["official_sdk"], kinematics.joint_limits)
    assert model.nq == 8 and kinematics.model.nq == 6
    q = np.zeros(model.nq)
    q[:6] = ready_joints
    data = model.createData()
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    for frame in ('official_tcp', 'grasp_tcp', 'gripper_base'):
        np.testing.assert_allclose(kinematics.fk_frame(ready_joints, frame),
                                   data.oMf[model.getFrameId(frame)].homogeneous, atol=1e-12)
    target = ready_joints.copy()
    target[0] += .02
    transform = kinematics.fk(target)
    pose = np.r_[transform[:3, 3], pin.rpy.matrixToRpy(transform[:3, :3])]
    solved = kinematics.solve_pose_sequence([pose], ready_joints)[0]
    np.testing.assert_allclose(kinematics.fk(solved), transform, atol=2e-4)
    print('ROS/SDK FK equivalence and six-axis IK: OK')


if __name__ == '__main__':
    main()
