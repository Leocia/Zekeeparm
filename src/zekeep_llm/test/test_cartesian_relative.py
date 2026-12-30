"""Offline tests for XYZ relative Cartesian planning and its tool contract."""

import copy
import json
import math
import unittest
from unittest.mock import Mock

from geometry_msgs.msg import Pose
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetCartesianPath
from trajectory_msgs.msg import JointTrajectoryPoint

from zekeep_llm.motion import JOINT_NAMES, MAX_SPEED, cartesian_joint_segments
from zekeep_llm.planner import LEASED_TOOLS, MUTATING_TOOLS, READ_ONLY_TOOLS, validate_arguments
from zekeep_llm.robot import RobotTools


class CartesianRelativeTest(unittest.TestCase):
    def make_robot(self, delta, fraction=1.0):
        robot = RobotTools.__new__(RobotTools)
        start = [0.1, 0.7, 0.7, 0.1, 0.1, 0.1]
        robot._positions = dict(zip(JOINT_NAMES, start))
        robot._positions['gripper_joint'] = .03
        robot._require_ready_status = Mock()
        robot._wait_for_fresh_telemetry = Mock()
        robot._cartesian = Mock()
        robot._trajectory = Mock()
        robot.collision_check = Mock()
        robot.run_action = Mock()
        origin = Pose()
        origin.position.x, origin.position.y, origin.position.z = .25, .1, .2
        origin.orientation.w = 1.0
        end = copy.deepcopy(origin)
        end.position.x += delta[0]
        end.position.y += delta[1]
        end.position.z += delta[2]
        robot._fk_pose = Mock(side_effect=[origin, end, end])
        response = GetCartesianPath.Response()
        response.error_code.val = MoveItErrorCodes.SUCCESS
        response.fraction = fraction
        response.solution.joint_trajectory.joint_names = JOINT_NAMES
        for joints in (start, [v+.01 for v in start], [v+.02 for v in start]):
            response.solution.joint_trajectory.points.append(JointTrajectoryPoint(positions=joints))
        robot._call_service = Mock(return_value=response)
        return robot, origin

    def test_xyz_use_current_pose_preserve_orientation_and_execute_all_waypoints(self):
        for delta in ([.03, 0, 0], [0, -.03, 0], [0, 0, -.03]):
            with self.subTest(delta=delta):
                robot, origin = self.make_robot(delta)
                result = json.loads(robot.move_cartesian_relative({'delta_m': delta}))
                request = robot._call_service.call_args.args[1]
                self.assertTrue(request.avoid_collisions)
                self.assertEqual(request.link_name, 'link6')
                self.assertEqual(request.header.frame_id, 'base_link')
                target = request.waypoints[0]
                self.assertEqual(target.orientation, origin.orientation)
                for axis, offset in zip(('x', 'y', 'z'), delta):
                    self.assertAlmostEqual(getattr(target.position, axis), getattr(origin.position, axis) + offset)
                robot.collision_check.assert_called_once()
                goal = robot.run_action.call_args.args[1]
                self.assertEqual(len(goal.trajectory.points), 3)
                for measured, expected in zip(result['actual_delta_m'], delta):
                    self.assertAlmostEqual(measured, expected)

    def test_partial_plan_refuses_motion(self):
        robot, _ = self.make_robot([0, 0, -.03], fraction=.5)
        with self.assertRaisesRegex(RuntimeError, '未完整通过'):
            robot.move_cartesian_relative({'delta_m': [0, 0, -.03]})
        robot.run_action.assert_not_called()

    def test_rotation_around_each_axis_holds_position(self):
        angle = math.radians(10)
        for axis in range(3):
            with self.subTest(axis=axis):
                robot, origin = self.make_robot([0, 0, 0])
                delta = [0.0]*3
                delta[axis] = angle
                quaternion = [0.0, 0.0, 0.0, math.cos(angle/2)]
                quaternion[axis] = math.sin(angle/2)
                end = copy.deepcopy(origin)
                end.orientation.x, end.orientation.y, end.orientation.z, end.orientation.w = quaternion
                robot._fk_pose.side_effect = [origin, end, end]
                result = json.loads(robot.rotate_cartesian_relative({'delta_rad': delta}))
                target = robot._call_service.call_args.args[1].waypoints[0]
                self.assertEqual(target.position, origin.position)
                self.assertEqual(target.orientation, end.orientation)
                robot.collision_check.assert_called_once()
                self.assertEqual(robot.run_action.call_args.args[2], 'rotate_cartesian_relative')
                for measured, expected in zip(result['actual_delta_rad'], delta):
                    self.assertAlmostEqual(measured, expected)

    def test_rotation_frame_changes_quaternion_composition(self):
        angle = math.radians(15)
        c = math.sqrt(.5)
        for frame, sign in (('base_link', -1), ('tool', 1)):
            with self.subTest(frame=frame):
                robot, origin = self.make_robot([0, 0, 0])
                origin.orientation.z = origin.orientation.w = c
                end = copy.deepcopy(origin)
                s = math.sin(angle/2)
                t = math.cos(angle/2)
                quaternion = [c*s, sign*c*s, c*t, c*t]
                end.orientation.x, end.orientation.y, end.orientation.z, end.orientation.w = quaternion
                robot._fk_pose.side_effect = [origin, end, end]
                result = json.loads(robot.rotate_cartesian_relative({'delta_rad': [angle, 0, 0], 'frame': frame}))
                target = robot._call_service.call_args.args[1].waypoints[0]
                for actual, expected in zip((target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w), quaternion):
                    self.assertAlmostEqual(actual, expected)
                self.assertAlmostEqual(result['actual_delta_rad'][0], angle)

    def test_rotation_incomplete_path_refuses_motion(self):
        robot, _ = self.make_robot([0, 0, 0], fraction=.7)
        with self.assertRaisesRegex(RuntimeError, '未完整通过'):
            robot.rotate_cartesian_relative({'delta_rad': [.1, 0, 0]})
        robot.run_action.assert_not_called()

    def test_collision_rejects_entire_motion(self):
        robot, _ = self.make_robot([0, 0, -.03])
        robot.collision_check.side_effect = RuntimeError('碰撞检查失败')
        with self.assertRaisesRegex(RuntimeError, '碰撞检查失败'):
            robot.move_cartesian_relative({'delta_m': [0, 0, -.03]})
        robot.run_action.assert_not_called()

    def test_joint_jump_and_speed_limit(self):
        start = [.5]*6
        with self.assertRaisesRegex(RuntimeError, '跳变'):
            cartesian_joint_segments(start, [[.8]*6], 2.0)
        point, duration = cartesian_joint_segments(start, [[.6]*6], .2)[0]
        self.assertLessEqual(1.5 * max(abs(a-b) for a, b in zip(start, point)) / duration, MAX_SPEED)

    def test_schema_preserves_readonly_and_motion_gate(self):
        self.assertIn('get_end_pose', READ_ONLY_TOOLS)
        self.assertIn('move_cartesian_relative', MUTATING_TOOLS)
        self.assertIn('move_cartesian_relative', LEASED_TOOLS)
        self.assertIn('rotate_cartesian_relative', LEASED_TOOLS)
        self.assertIn('rotate_cartesian_relative', MUTATING_TOOLS)
        self.assertEqual(validate_arguments('rotate_cartesian_relative', {'delta_rad': [0, .1, 0], 'frame': 'tool'})['frame'], 'tool')
        with self.assertRaises(ValueError):
            validate_arguments('rotate_cartesian_relative', {'delta_rad': [0, .1, 0], 'frame': 'camera'})
        self.assertEqual(validate_arguments('move_cartesian_relative', {'delta_m': [0, .03, 0]})['delta_m'], [0, .03, 0])
        with self.assertRaises(ValueError):
            validate_arguments('move_cartesian_relative', {'delta_m': [0, .03]})


if __name__ == '__main__':
    unittest.main()
