"""ROS adapter exposing a deliberately small robot tool allowlist."""

from __future__ import annotations

import time
import copy
import json
import math
import threading
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import tempfile
from collections import deque

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from zekeep_msgs.action import GripperGrasp, WebGrasp, WebManipulate
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import Pose
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetStateValidity
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String
from .motion import (JOINT_NAMES, MAX_SPEED, checked_joints, joint_segments, cartesian_joint_segments,
                     rpy_quaternion, quaternion_product, quaternion_rpy)
from .detection_history import recent_observations, WINDOW_S
from .planner import READ_ONLY_TOOLS, validate_arguments
from .startup import RobotStartup
from .vision_mixin import _VisionMixin
from zekeep_msgs.msg import ArmStatus, JointMotorState
from zekeep_msgs.srv import GripperCommand, MoveToPoseIK, SetGripper, WebTeachCommand


class RobotTools(_VisionMixin, Node):
    def __init__(self, namespace: str = "zekeep", *, command_namespace=None, cancel_event=None, autostart=False) -> None:
        super().__init__("zekeep_llm")
        ns = namespace.strip("/")
        self.cancel_event = cancel_event
        self._autostart = autostart
        self._startup = RobotStartup(self, ns)
        self._positions = {}
        self._recording = False
        self._recorded = []
        self._record_started = 0.0
        self._record_lock = threading.Lock()
        self._detections = None
        self._detection_history = deque(maxlen=60)
        self._detection_received = 0.0
        self._vision_namespace = ns
        self._vision_topic = f"/{ns}/web/vision/detections"
        self._vision_process = None
        self._vision_log = None
        self._vision_file_lock = None
        self._vision_lock = threading.Lock()
        self.hold_unconfirmed = False
        self._ai_gravity = False
        self._delegated_busy = False
        self._heartbeat_future = None
        self._last_task_heartbeat = 0.0
        command_ns = (command_namespace or ns).strip("/")
        self._status = None
        self._joint_state_received = 0.0
        self._motor_status = {}
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            ArmStatus, f"/{ns}/arm_status", self._on_status, status_qos
        )
        self.create_subscription(
            JointState,
            f"/{ns}/joint_states",
            self._on_joint_state,
            qos_profile_sensor_data,
        )
        for joint_name in (f"joint{index}" for index in range(1, 7)):
            self.create_subscription(
                JointMotorState,
                f"/{ns}/joints/{joint_name}/state",
                self._on_motor_state,
                qos_profile_sensor_data,
            )
        self._triggers = {
            name: self.create_client(Trigger, endpoint)
            for name, endpoint in {
                "stop": f"/{ns}/stop",
                "enable_robot": f"/{ns}/enable",
                "disable_robot": f"/{ns}/disable",
                "gravity_compensation_start": f"/{command_ns}/gravity_compensation/start",
                "gravity_compensation_stop": f"/{command_ns}/gravity_compensation/stop",
                "gravity_compensation_status": f"/{ns}/gravity_compensation/status",
                "safe_home": f"/{command_ns}/safe_home",
                "return_ready": f"/{command_ns}/return_ready",
            }.items()
        }
        self._open = self.create_client(GripperCommand, f"/{command_ns}/gripper/open")
        self._grasp = ActionClient(self, GripperGrasp, f"/{command_ns}/gripper/grasp")

        self._trajectory = ActionClient(self, FollowJointTrajectory, f"/{command_ns}/follow_joint_trajectory")
        self._pick = ActionClient(self, WebGrasp, f"/{ns}/web/grasp")
        self._pick_only = ActionClient(self, WebGrasp, f"/{ns}/web/pick")
        self._place = ActionClient(self, WebGrasp, f"/{ns}/web/place")
        self._manipulate = ActionClient(self, WebManipulate, f"/{ns}/web/manipulate")
        self._ik = self.create_client(MoveToPoseIK, f"/{ns}/move_to_pose_ik")
        self._set_gripper = self.create_client(SetGripper, f"/{command_ns}/gripper/set")
        self._gripper_parameters = self.create_client(GetParameters, '/ZekeepController/get_parameters')
        self._validity = self.create_client(GetStateValidity, '/check_state_validity')
        self._fk = self.create_client(GetPositionFK, '/compute_fk')
        self._cartesian = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self._task_heartbeat = self.create_client(WebTeachCommand, f"/{ns}/teach/command")
        self._ordinary_gravity_stop = self.create_client(Trigger, f"/{ns}/gravity_compensation/stop")
        self.create_subscription(String, self._vision_topic, self._on_detections, 1)
        self._executor = SingleThreadedExecutor(context=self.context)
        self._executor.add_node(self)
        self._spin_lock = threading.Lock()

    def _spin_once(self, timeout_sec):
        # HTTP execution and cancellation may both wait on this node.
        with self._spin_lock:
            self._executor.spin_once(timeout_sec=timeout_sec)

    def destroy_node(self):
        with self._vision_lock:
            self._stop_vision()
        with self._spin_lock:
            self._executor.remove_node(self)
            self._executor.shutdown()
            return super().destroy_node()

    def shutdown_related_backends(self, progress):
        """Home and disable the arm before stopping this workspace's ROS launchers."""
        backends = self._startup.running_backends()
        if not any(backends.values()):
            return
        self.poll()
        task_ready = bool(backends['web_tasks']) and self._task_heartbeat.wait_for_service(timeout_sec=1.0)
        if task_ready:
            status = self._call_service(
                self._task_heartbeat, WebTeachCommand.Request(command='status'),
                'shutdown_task_status', monitor_motion=False)
            if not status.success:
                raise RuntimeError(status.message or '无法确认视觉任务状态')
            task = json.loads(status.status_json)
            if task.get('busy') or task.get('owner') or task.get('recording') or task.get('held_object'):
                raise RuntimeError('机械臂仍有任务、记录或夹持物，请先结束当前操作')

        if backends['driver']:
            progress('检查机械臂状态')
            self._spin_until(lambda: self._status is not None, 3.0, '无法确认驱动状态，保留 ROS 进程')
            self._wait_for_fresh_telemetry()
            self._require_live_telemetry()
            if self._status.enabled:
                if self.hold_unconfirmed:
                    raise RuntimeError('上一轮运动的停止状态未确认，请先检查机械臂')
                if backends['web_tasks'] and not task_ready:
                    raise RuntimeError('无法确认视觉任务是否结束，保留 ROS 进程')
                if self._status.state_machine == 'GRAVITY_COMP' and self._ai_gravity:
                    self._call_trigger('gravity_compensation_stop')
                    self._ai_gravity = False
                    self._spin_until(
                        lambda: self._status is not None and self._status.state_machine == 'IDLE',
                        2.0, '停止重力补偿后未确认进入 IDLE 状态')
                self._require_ready_status()
                progress('正在安全回零')
                self._call_trigger('safe_home')
                if self.cancel_event is not None and self.cancel_event.is_set():
                    raise RuntimeError('已取消自动关闭，机械臂保持使能')
                progress('正在失能')
                self._call_trigger('disable_robot')
            self._spin_until(
                lambda: (self._status is not None and not self._status.enabled
                         and not self._status.control_loop_active and self._telemetry_is_fresh()
                         and all(sample[0] == 0 for sample in self._motor_status.values())),
                5.0, '未确认机械臂电机全部失能，保留 ROS 进程')
        elif self._triggers['disable_robot'].wait_for_service(timeout_sec=.5):
            raise RuntimeError('存在未归属本工作区的机械臂驱动，保留相关 ROS 进程')

        if self.cancel_event is not None and self.cancel_event.is_set():
            raise RuntimeError('已取消自动关闭，保留 ROS 进程')
        progress('正在关闭视觉感知')
        with self._vision_lock:
            self._stop_vision()
        for name, label in (('web_tasks', '视觉任务'), ('driver', '机械臂驱动'), ('moveit', 'MoveIt')):
            if backends[name]:
                progress(f'正在关闭{label}')
                self._startup.stop_backend(name, backends[name])

    def _on_status(self, message: ArmStatus) -> None:
        self._status = message

    def _on_joint_state(self, message: JointState) -> None:
        values=dict(zip(message.name,message.position))
        try:checked_joints([values[name] for name in JOINT_NAMES])
        except (KeyError,ValueError):return
        now=time.monotonic()
        self._positions=values
        self._joint_state_received=now
        with self._record_lock:
            if self._recording and (not self._recorded or now-self._record_started-self._recorded[-1]['time']>=.05):
                if len(self._recorded)>=10000:
                    self._recording=False
                else:
                    self._recorded.append({'time':now-self._record_started,'positions':[values[name] for name in JOINT_NAMES],
                                           'width_m':2*values['gripper_joint'] if 'gripper_joint' in values else None})

    def _on_motor_state(self, message: JointMotorState) -> None:
        self._motor_status[message.joint_name] = (
            int(message.status_code),
            time.monotonic(),
        )

    def execute(self, tool: str, arguments=None) -> str:
        arguments=validate_arguments(tool,arguments or {})
        if tool not in READ_ONLY_TOOLS | {'stop','disable_robot','gravity_compensation_stop'} and self.cancel_event is not None and self.cancel_event.is_set():
            raise RuntimeError('AI execution cancelled')
        self.prepare(tool)
        if tool=='list_placement_targets':
            response=self._call_service(self._task_heartbeat,WebTeachCommand.Request(command='placement_targets'),tool,monitor_motion=False)
            if not response.success:raise RuntimeError(response.message)
            return response.status_json
        if tool in ('get_status','get_robot_status'):return self.status_text()
        if tool=='get_end_pose':return json.dumps(self.get_end_pose(), ensure_ascii=False)
        if tool=='diagnose_ros':
            return json.dumps({'nodes':self.get_node_names(),'services':dict(self.get_service_names_and_types()),
                               'topics':dict(self.get_topic_names_and_types()),'joint_age_s':self._heartbeat_age()},ensure_ascii=False)
        if tool=='gravity_compensation_status':
            response=self._call_service(self._triggers[tool],Trigger.Request(),tool,monitor_motion=False)
            return ('运行中: ' if response.success else '未运行: ') + response.message
        if tool=='detect_blocks':return json.dumps(self.detect_blocks(),ensure_ascii=False)
        if tool=='ik_check':return json.dumps({'success':True,'positions_rad':self.ik(arguments)},ensure_ascii=False)
        if tool in ('stop','disable_robot','gravity_compensation_stop'):
            if tool=='gravity_compensation_stop' and not self._ai_gravity:
                response=self._call_service(self._ordinary_gravity_stop,Trigger.Request(),tool)
                if not response.success:raise RuntimeError(response.message)
                return response.message
            result=self._call_trigger(tool)
            self._ai_gravity=False
            if tool in ('stop', 'disable_robot'):
                self.hold_unconfirmed = False
            return result
        if tool=='enable_robot':
            self._wait_for_fresh_telemetry()
            return self._call_trigger(tool)
        if tool=='record_clear':
            with self._record_lock:
                if self._recording:raise RuntimeError('先 record_stop，再清除记录')
                self._recorded=[]
            return 'record cleared (memory only)'
        if tool=='record_stop':
            with self._record_lock:self._recording=False
            return f'record stopped: {len(self._recorded)} samples'
        if tool=='record_start':
            self._wait_for_fresh_telemetry()
            with self._record_lock:
                if self._recording or self._recorded:raise RuntimeError('已有记录；停止并明确清除后再录制，不静默覆盖')
                self._record_started=time.monotonic();self._recording=True
            return 'record started: real joint feedback; gravity mode unchanged'
        self._require_ready_status()
        if tool in self._triggers:
            result=self._call_trigger(tool)
            if tool=='gravity_compensation_start':self._ai_gravity=True
            return result
        if tool=='set_gripper_opening_mm':return self.set_opening(arguments['opening_mm'])
        if tool=='move_joints':return self.move_joints(arguments)
        if tool=='move_cartesian_relative':return self.move_cartesian_relative(arguments)
        if tool=='rotate_cartesian_relative':return self.rotate_cartesian_relative(arguments)
        if tool=='move_to_pose':
            q=self.ik(arguments)
            return self.move_joints({'positions_rad':q,'duration_s':arguments.get('duration_s',2)})
        if tool=='pick_color':return self.pick_color(arguments['color'],place_after=arguments.get('place_after',True))
        if tool=='place_object':
            if arguments.get('target_name'):
                return self.run_web_task(self._manipulate,WebManipulate.Goal(target_name=arguments['target_name']),tool)
            return self.run_web_task(self._place,WebGrasp.Goal(),tool)
        if tool in ('pick_and_place','stack_blocks'):return self.manipulate(tool,arguments)
        if tool=='record_replay':return self.replay_record()
        if tool=='open_gripper':
            response=self._call_service(self._open,GripperCommand.Request(position=0.0,timeout=3.0),'gripper/open')
            if not response.success:raise RuntimeError(response.message or '打开夹爪失败')
            return response.message or f'夹爪已打开到 {response.reached_position:.3f} rad'
        if tool=='grasp':return self._call_grasp()
        raise ValueError(f'未知工具: {tool}')

    def _web_tasks_ready(self) -> bool:
        return (
            self._task_heartbeat.service_is_ready()
            and self._manipulate.server_is_ready()
            and self._pick.server_is_ready()
        )

    def prepare(self, tool):
        if not self._autostart or tool in ('diagnose_ros', 'stop', 'disable_robot',
                                           'gravity_compensation_stop', 'record_stop', 'record_clear'):
            return
        if tool == 'list_placement_targets':
            self._startup.ensure('web_tasks', self._task_heartbeat.service_is_ready)
            return
        if tool in ('detect_blocks', 'pick_color', 'pick_and_place', 'stack_blocks'):
            self._start_vision()
        if tool in ('enable_robot', 'ik_check', 'detect_blocks', 'move_joints', 'move_to_pose', 'get_end_pose', 'move_cartesian_relative', 'rotate_cartesian_relative',
                    'safe_home', 'return_ready', 'record_replay', 'pick_color', 'place_object', 'pick_and_place', 'stack_blocks'):
            self._startup.ensure('moveit', self._validity.service_is_ready)
        self._startup.ensure('driver', self._triggers['enable_robot'].service_is_ready)
        self._spin_until(self._telemetry_is_fresh, 10, '驱动已启动但未收到新鲜关节/电机反馈')
        if tool in ('pick_color', 'place_object', 'pick_and_place', 'stack_blocks'):
            self._startup.ensure('web_tasks', self._web_tasks_ready)
            self._wait_web_tasks_synced()

    def _wait_web_tasks_synced(self, timeout_s: float = 10.0) -> None:
        """Wait for a freshly started web_tasks node to discover driver and MoveIt."""
        deadline = time.monotonic() + timeout_s
        last_status = None
        last_error = None
        while rclpy.ok():
            if self.cancel_event is not None and self.cancel_event.is_set():
                raise RuntimeError('AI execution cancelled')
            try:
                resp = self._call_service(
                    self._task_heartbeat,
                    WebTeachCommand.Request(command='status'),
                    'web_tasks status',
                    timeout_s=2.0,
                    monitor_motion=False,
                )
                status = json.loads(resp.status_json)
                last_status = status
                last_error = None
                if status.get('driver_ready') and status.get('moveit_ready'):
                    return
            except Exception as exc:
                last_error = exc
            if time.monotonic() >= deadline:
                if last_status is not None:
                    raise RuntimeError(
                        f"web_tasks 等待驱动/MoveIt 就绪超时（{timeout_s:.0f}s）: "
                        f"driver_ready={last_status.get('driver_ready')}, "
                        f"moveit_ready={last_status.get('moveit_ready')}"
                    )
                detail = f': {last_error}' if last_error is not None else ''
                raise RuntimeError(f'web_tasks 状态查询超时（{timeout_s:.0f}s）{detail}')
            time.sleep(0.1)
        raise RuntimeError('ROS 已停止，web_tasks 未完成就绪同步')

    def poll(self):
        for _ in range(16):self._spin_once(timeout_sec=0)
        if self._recording and self._heartbeat_age()>.5:
            self._recording=False
            raise RuntimeError('记录反馈过期；录制已停止')

    def ik(self,arguments):
        self._wait_for_fresh_telemetry()
        pose=Pose();pose.position.x,pose.position.y,pose.position.z=map(float,arguments['position_m'])
        pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=rpy_quaternion(arguments['rpy_rad'])
        result=self._call_service(self._ik,MoveToPoseIK.Request(target_pose=pose),'ik_check',monitor_motion=False)
        if not result.success:raise RuntimeError(result.message or 'IK 失败；不执行近似解')
        return checked_joints(result.q_solution)

    def _robot_state(self, positions):
        state = RobotState()
        state.is_diff = True
        state.joint_state.name = JOINT_NAMES + ['gripper_joint', 'right_joint']
        finger = float(self._positions.get('gripper_joint', .031))
        state.joint_state.position = list(map(float, positions)) + [finger, finger]
        return state

    def _fk_pose(self, joints):
        request = GetPositionFK.Request()
        request.header.frame_id = 'base_link'
        request.fk_link_names = ['link6']
        request.robot_state = self._robot_state(joints)
        response = self._call_service(self._fk, request, 'get_end_pose', monitor_motion=False)
        if (response.error_code.val != MoveItErrorCodes.SUCCESS or len(response.pose_stamped) != 1
                or response.pose_stamped[0].header.frame_id != 'base_link'):
            raise RuntimeError(f'末端正运动学求解失败: code={response.error_code.val}')
        pose = response.pose_stamped[0].pose
        self._pose_data(pose)
        return pose

    @staticmethod
    def _pose_data(pose):
        position = [pose.position.x, pose.position.y, pose.position.z]
        quaternion = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        if not all(math.isfinite(value) for value in position + quaternion) or abs(math.hypot(*quaternion) - 1.0) > .001:
            raise RuntimeError('末端位姿反馈无效')
        return {'frame_id': 'base_link', 'link_name': 'link6', 'position_m': position,
                'rpy_rad': quaternion_rpy(quaternion), 'quaternion_xyzw': quaternion}

    def get_end_pose(self):
        self._wait_for_fresh_telemetry()
        joints = [float(self._positions[name]) for name in JOINT_NAMES]
        if not all(math.isfinite(value) for value in joints):
            raise RuntimeError('关节反馈无效')
        return self._pose_data(self._fk_pose(joints))

    def move_cartesian_relative(self, arguments):
        self._require_ready_status()
        start = checked_joints([self._positions[name] for name in JOINT_NAMES])
        pose = self._fk_pose(start)
        origin = self._pose_data(pose)
        target = copy.deepcopy(pose)
        position = [value+offset for value, offset in zip(origin['position_m'], arguments['delta_m'])]
        target.position.x, target.position.y, target.position.z = position
        self._execute_cartesian_path(start, target, arguments.get('duration_s', 2.0), 'move_cartesian_relative')
        try:
            observed = self.get_end_pose()
        except (RuntimeError, TimeoutError, ValueError) as exc:
            return f'笛卡尔直线运动已完成；末端反馈查询失败: {exc}'
        actual_delta = [b-a for a,b in zip(origin['position_m'], observed['position_m'])]
        return json.dumps({'requested_delta_m': arguments['delta_m'], 'actual_delta_m': actual_delta,
                           'end_pose': observed}, ensure_ascii=False)

    def rotate_cartesian_relative(self, arguments):
        self._require_ready_status()
        start = checked_joints([self._positions[name] for name in JOINT_NAMES])
        pose = self._fk_pose(start)
        origin = self._pose_data(pose)
        frame = arguments.get('frame', 'base_link')
        delta = rpy_quaternion(arguments['delta_rad'])
        original = origin['quaternion_xyzw']
        orientation = quaternion_product(delta, original) if frame == 'base_link' else quaternion_product(original, delta)
        magnitude = math.hypot(*orientation)
        target = copy.deepcopy(pose)
        target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w = [v/magnitude for v in orientation]
        self._execute_cartesian_path(start, target, arguments.get('duration_s', 2.0), 'rotate_cartesian_relative')
        try:
            observed = self.get_end_pose()
        except (RuntimeError, TimeoutError, ValueError) as exc:
            return f'末端相对旋转已完成；末端反馈查询失败: {exc}'
        inverse = [-original[0], -original[1], -original[2], original[3]]
        actual = observed['quaternion_xyzw']
        difference = quaternion_product(actual, inverse) if frame == 'base_link' else quaternion_product(inverse, actual)
        return json.dumps({'frame': frame, 'requested_delta_rad': arguments['delta_rad'],
                           'actual_delta_rad': quaternion_rpy(difference), 'end_pose': observed}, ensure_ascii=False)

    def _execute_cartesian_path(self, start, target, duration, label):
        expected = self._pose_data(target)
        validate_arguments('move_to_pose', {'position_m': expected['position_m'], 'rpy_rad': expected['rpy_rad']})
        request = GetCartesianPath.Request()
        request.header.frame_id = 'base_link'
        request.start_state = self._robot_state(start)
        request.group_name = 'arm'
        request.link_name = 'link6'
        request.waypoints = [target]
        request.max_step = .003
        request.revolute_jump_threshold = .25
        request.avoid_collisions = True
        response = self._call_service(self._cartesian, request, label)
        if (response.error_code.val != MoveItErrorCodes.SUCCESS or not math.isfinite(response.fraction)
                or response.fraction < 1.0 - 1e-6):
            raise RuntimeError(f'笛卡尔路径规划未完整通过: code={response.error_code.val}, fraction={response.fraction:.3f}')
        trajectory = response.solution.joint_trajectory
        if sorted(trajectory.joint_names) != sorted(JOINT_NAMES):
            raise RuntimeError('笛卡尔轨迹关节名称无效')
        indices = [trajectory.joint_names.index(name) for name in JOINT_NAMES]
        waypoints = [[point.positions[i] for i in indices] for point in trajectory.points]
        segments = cartesian_joint_segments(start, waypoints, duration)
        planned = self._pose_data(self._fk_pose(segments[-1][0]))
        dot = abs(sum(a*b for a,b in zip(planned['quaternion_xyzw'], expected['quaternion_xyzw'])))
        if math.dist(planned['position_m'], expected['position_m']) > .003 or dot < math.cos(.02 / 2):
            raise RuntimeError('笛卡尔轨迹末端未达到目标位置或姿态')
        self.collision_check(start, segments)
        self._require_ready_status()
        if max(abs(self._positions[name]-value) for name,value in zip(JOINT_NAMES,start)) > .003:
            raise RuntimeError('机械臂在笛卡尔规划期间发生位移，请重试')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES
        elapsed = 0.0
        for joints, duration in [(start, 0.0), *segments]:
            elapsed += duration
            point = JointTrajectoryPoint()
            point.positions = joints
            point.velocities = [0.0]*6
            sec, nanosec = divmod(math.ceil(elapsed*1e9), 1_000_000_000)
            point.time_from_start.sec, point.time_from_start.nanosec = sec, nanosec
            goal.trajectory.points.append(point)
        self.run_action(self._trajectory, goal, label, elapsed+10)

    def set_opening(self,millimeters):
        params=self._call_service(self._gripper_parameters,GetParameters.Request(names=['web_gripper_open_rad','web_gripper_close_rad','web_gripper_max_width_m']),
                                  'gripper parameters',monitor_motion=False)
        if len(params.values)!=3 or any(value.type!=3 for value in params.values):raise RuntimeError('夹爪标定参数不可用')
        opened,closed,width=[value.double_value for value in params.values]
        if not all(math.isfinite(value) for value in (opened,closed,width)) or not 0<width<=.062 or opened<=closed or millimeters/1000>width:
            raise RuntimeError('夹爪映射/开口超出实际标定范围')
        result=self._call_service(self._set_gripper,SetGripper.Request(position=closed+(opened-closed)*millimeters/1000/width,max_effort=0.0),'gripper/set')
        if not result.success:raise RuntimeError('设置夹爪失败')
        return f'opening {millimeters} mm completed'

    def collision_check(self,current,segments):
        if not self._validity.wait_for_service(timeout_sec=1):raise RuntimeError('MoveIt /check_state_validity 不可用；拒绝关节/姿态运动')
        previous=current;seen=set()
        for target,_ in segments:
            count=max(1,math.ceil(max(abs(x-y) for x,y in zip(previous,target))/.03))
            for index in range(count+1):
                q=[a+(b-a)*index/count for a,b in zip(previous,target)];key=tuple(round(v,6) for v in q)
                if key in seen:continue
                seen.add(key)
                request=GetStateValidity.Request();request.group_name='arm';request.robot_state=self._robot_state(q)
                result=self._call_service(self._validity,request,'collision_check',monitor_motion=False)
                if not result.valid:raise RuntimeError('碰撞检查失败；整个关节任务未发送')
            previous=target

    def run_action(self,client,goal,label,timeout):
        if self.cancel_event is not None and self.cancel_event.is_set():raise RuntimeError('execution cancelled before Action')
        if not client.wait_for_server(timeout_sec=1):raise RuntimeError(f'Action 不可用: {label}')
        handle=None;terminal=False;sent=None;future=None
        try:
            sent=client.send_goal_async(goal);self._spin_until(sent.done,3,label+' goal timeout',monitor_motion=True)
            handle=sent.result()
            if not handle or not handle.accepted:raise RuntimeError(label+' rejected')
            future=handle.get_result_async();self._spin_until(future.done,timeout,label+' timeout',monitor_motion=True)
            response=future.result();terminal=True
            if not response:raise RuntimeError(label+' Action 无结果')
            result=response.result
            if response.status!=4:
                detail=getattr(result,'message','') or getattr(result,'error_string','') or f'Action status={response.status}'
                raise RuntimeError(f'{label}: {detail}')
            if getattr(result,'success',True) is not True or getattr(result,'error_code',0)!=0:
                detail = getattr(result, 'message', '') or getattr(result, 'error_string', '') or f'{label} failed (error_code={getattr(result, "error_code", "?")})'
                raise RuntimeError(detail)
            return result
        except Exception:
            if sent is not None and handle is None:
                self.hold_unconfirmed=True
                def cancel_late(future):
                    try:
                        late=future.result()
                        if late and late.accepted:late.cancel_goal_async()
                    except Exception:pass
                sent.add_done_callback(cancel_late)
            if handle and handle.accepted and not terminal:
                try:
                    cancellation=handle.cancel_goal_async();self._spin_until(cancellation.done,3,label+' cancel timeout')
                    if not cancellation.result().goals_canceling:raise RuntimeError(label+' cancel unconfirmed')
                    terminal_future=future or handle.get_result_async()
                    self._spin_until(terminal_future.done,8,label+' cancellation result timeout')
                    final=terminal_future.result()
                    message=getattr(final.result,'message','') if final else 'hold unconfirmed'
                    if 'hold unconfirmed' in message or 'ownership retained' in message:raise RuntimeError(message)
                except Exception:
                    self.hold_unconfirmed=True
                    raise
            raise

    def move_joints(self,arguments):
        self._wait_for_fresh_telemetry();current=checked_joints([self._positions[name] for name in JOINT_NAMES])
        segments=joint_segments(current,arguments);self.collision_check(current,segments)
        for target,duration in segments:
            self._require_ready_status()
            self.collision_check([self._positions[name] for name in JOINT_NAMES],[(target,duration)])
            goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=JOINT_NAMES
            point=JointTrajectoryPoint();point.positions=target;point.velocities=[0.0]*6
            sec, nanosec = divmod(round(duration * 1e9), 1_000_000_000)
            point.time_from_start.sec, point.time_from_start.nanosec = sec, nanosec
            goal.trajectory.points=[point];self.run_action(self._trajectory,goal,'move_joints',duration+10)
        return f'{len(segments)} joint segments completed; peak speed <= {MAX_SPEED:.2f} rad/s'

    def replay_record(self):
        with self._record_lock:
            if self._recording:raise RuntimeError('先停止录制')
            points=list(self._recorded)
        if not points:raise RuntimeError('没有记录')
        # Validate all endpoints before the first motion; reuse the same checked action path.
        self.collision_check([self._positions[name] for name in JOINT_NAMES],[(checked_joints(point['positions']),2) for point in points])
        expected=[self._positions[name] for name in JOINT_NAMES];total=0.0;previous=0.0
        for point in points:
            if point['width_m'] is not None and (not math.isfinite(point['width_m']) or not 0<=point['width_m']<=.062):raise RuntimeError('记录夹爪反馈无效')
            segment=joint_segments(expected,{'positions_rad':point['positions'],'duration_s':min(60,max(.2,point['time']-previous))})[0]
            total+=segment[1]+(3 if point['width_m'] is not None else 0)
            expected=point['positions'];previous=point['time']
        if total>1800:raise RuntimeError('回放预计超过1800秒；请录制更短轨迹')
        previous=0.0
        for point in points:
            self.move_joints({'positions_rad':point['positions'],'duration_s':min(60,max(.2,point['time']-previous))})
            if point['width_m'] is not None:self.set_opening(point['width_m']*1000)
            previous=point['time']
        return f'record replay completed: {len(points)} samples (low-speed retiming)'

    def pick_color(self,color,*,place_after=True):
        detected=self.detect_blocks()
        targets=[item for item in detected['detections'] if item.get('class_name', item.get('color')) in (color, f'{color} block')]
        if not targets:raise RuntimeError(f'当前没有可执行的 {color} 物块检测')
        known=[item for item in detected.get('observations', []) if item['class_name'] in (color, f'{color} block')]
        if len(targets)!=1 or len(known)>1:raise RuntimeError('多个同色目标；请分开物块后重新检测，不能任意猜测')
        client=self._pick if place_after else self._pick_only
        return self.run_web_task(client,WebGrasp.Goal(detection_id=targets[0]['id']),'pick_color')

    def manipulate(self,tool,arguments):
        detected=self.detect_blocks()
        def select(name):
            targets=[item for item in detected['detections'] if item.get('class_name')==name]
            known=[item for item in detected.get('observations',[]) if item['class_name']==name]
            if len(targets)!=1 or len(known)>1:
                raise RuntimeError(f'{name} 目标缺失或不唯一；不能任意选择')
            return targets[0]['id']
        if tool=='pick_and_place':
            goal=WebManipulate.Goal(detection_id=select(arguments['object_name']),target_name=arguments['target_name'])
        else:
            goal=WebManipulate.Goal(detection_id=select(arguments['source_color']+' block'),
                support_detection_id=select(arguments['target_color']+' block'))
        return self.run_web_task(self._manipulate,goal,tool)

    def run_web_task(self,client,goal,label):
        self._delegated_busy=True
        try:
            result=self.run_action(client,goal,label,600)
            return result.message
        except RuntimeError as exc:
            if not str(exc).endswith(' rejected'):
                raise
            hints = {
                'WAITING_TARGET': 'web_tasks 没有收到有效视觉检测（检测过期或标定身份无效）',
                'NOT_ENABLED': '机械臂未使能',
                'WAITING_DRIVER': '驱动未就绪',
                'WAITING_MOVEIT': 'MoveIt 未就绪',
                'MOTION_NOT_AUTHORIZED': 'web_tasks 未授权运动',
                'GEOMETRY_NOT_CONFIRMED': '抓取几何未确认',
            }
            try:
                status_resp = self._call_service(
                    self._task_heartbeat,
                    WebTeachCommand.Request(command='status'),
                    'web_tasks status',
                    monitor_motion=False,
                )
                status = json.loads(status_resp.status_json)
                readiness = status.get('grasp_readiness', 'UNKNOWN')
                held = status.get('held_object', False)
            except Exception:
                raise exc
            hint = hints.get(readiness, str(readiness))
            raise RuntimeError(f'{label} 被拒绝: {hint} (readiness={readiness}, held={held})') from exc
        finally:self._delegated_busy=False

    def status_text(self) -> str:
        self._spin_until(lambda: self._status is not None, 3.0, "arm_status 不可用")
        self._wait_for_fresh_telemetry()
        status = self._status
        heartbeat_age = self._heartbeat_age()
        return (
            f"enabled={status.enabled}, control_loop={status.control_loop_active}, "
            f"state={status.state_machine}, errors={list(status.error_codes)}, "
            f"joint_state_age={heartbeat_age:.2f}s"
        )

    def _require_ready_status(self) -> None:
        if getattr(self, 'hold_unconfirmed', False):
            raise RuntimeError("上一轮运动的停止状态未确认，请先执行 stop 或 disable_robot 确认后再继续运动")
        self.poll()
        self._spin_until(lambda: self._status is not None, 3.0, "arm_status 不可用")
        self._wait_for_fresh_telemetry()
        status = self._status
        # Ready-to-move requires every motor enabled, not just the driver.
        self._require_live_telemetry(require_enabled=True)
        if not status.enabled or not status.control_loop_active:
            raise RuntimeError("机械臂未使能或控制循环未运行；LLM 不会自动使能")
        if status.error_codes:
            raise RuntimeError(f"机械臂存在错误: {list(status.error_codes)}")
        if status.state_machine != "IDLE":
            raise RuntimeError(f"机械臂当前非空闲: {status.state_machine}")

    def _wait_for_fresh_telemetry(self) -> None:
        try:
            self._spin_until(
                self._telemetry_is_fresh,
                3.0,
                "未收到新鲜的关节/电机状态",
            )
        except TimeoutError:
            self._require_live_telemetry()
            raise

    def _telemetry_is_fresh(self) -> bool:
        now = time.monotonic()
        if self._joint_state_received <= 0.0 or now - self._joint_state_received > 0.5:
            return False
        return all(
            sample is not None and now - sample[1] <= 0.5
            for sample in (
                self._motor_status.get(f"joint{index}") for index in range(1, 7)
            )
        )

    def _require_live_telemetry(self, *, require_enabled: bool = False) -> None:
        heartbeat_age = self._heartbeat_age()
        if heartbeat_age > 0.5:
            raise RuntimeError(f"joint_states 已过期: {heartbeat_age:.2f}s")
        self._require_healthy_motors(require_enabled=require_enabled)

    def _require_healthy_motors(self, *, require_enabled: bool = False) -> None:
        # Startup/enable and shutdown checks tolerate disabled motors
        # (require_enabled=False); ready-to-move and in-motion monitoring
        # pass True so a single axis dropping to 0 is caught immediately.
        now = time.monotonic()
        missing = []
        stale = []
        faults = []
        disabled = []
        for name in (f"joint{index}" for index in range(1, 7)):
            sample = self._motor_status.get(name)
            if sample is None:
                missing.append(name)
            elif now - sample[1] > 0.5:
                stale.append(name)
            # Damiao status low nibble: 0=disabled, 1=enabled; other values are faults.
            elif sample[0] not in (0, 1):
                faults.append(f"{name}={sample[0]}")
            elif require_enabled and sample[0] != 1:
                disabled.append(name)
        if missing:
            raise RuntimeError(f"缺少电机状态: {missing}")
        if stale:
            raise RuntimeError(f"电机状态已过期: {stale}")
        if faults:
            raise RuntimeError(f"电机故障状态: {faults}")
        if disabled:
            raise RuntimeError(f"电机未使能: {disabled}")

    def _heartbeat_age(self) -> float:
        if self._joint_state_received <= 0.0:
            return float("inf")
        return time.monotonic() - self._joint_state_received

    def _call_trigger(self, name: str) -> str:
        timeout = 60.0 if name in {"safe_home", "return_ready"} else 10.0
        response = self._call_service(
            self._triggers[name], Trigger.Request(), name, timeout
        )
        if not response.success:
            raise RuntimeError(response.message or f"{name} 失败")
        if name == "enable_robot":
            try:
                self._spin_until(
                    lambda: self._telemetry_is_fresh() and self._status is not None
                    and self._status.enabled and self._status.control_loop_active
                    and not self._status.error_codes and self._status.state_machine == "IDLE"
                    and all(self._motor_status[joint][0] == 1 for joint in JOINT_NAMES),
                    3.0, "使能后未确认全部关节电机已使能", check_cancel=True,
                )
                self._require_live_telemetry(require_enabled=True)
            except Exception:
                self.stop_best_effort()
                raise
        return response.message or f"{name} 成功"

    def _call_service(self, client, request, label: str, timeout_s: float = 10.0, *, monitor_motion=True):
        # Stop and disable must finish even when motor telemetry is unavailable.
        monitor_motion = monitor_motion and label not in ('stop', 'disable_robot')
        if monitor_motion and label != 'gravity_compensation_stop' and self.cancel_event is not None and self.cancel_event.is_set():
            raise RuntimeError('execution cancelled before service')
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f"ROS 服务不可用: {label}")
        future = client.call_async(request)
        try:
            self._spin_until(
                future.done,
                timeout_s,
                f"ROS 服务超时: {label}",
                monitor_motion=monitor_motion,
                require_enabled=label not in ("enable_robot", "gravity_compensation_start", "gravity_compensation_stop"),
            )
        except (KeyboardInterrupt, RuntimeError, TimeoutError):
            if monitor_motion:
                self.stop_best_effort()
            raise
        response = future.result()
        if response is None:
            raise RuntimeError(f"ROS 服务无响应: {label}")
        return response

    def _call_grasp(self) -> str:
        goal=GripperGrasp.Goal(closing_torque=0.0,hold_torque=0.0,timeout=0.0)
        result=self.run_action(self._grasp,goal,'gripper/grasp',15)
        return result.message or '已检测并夹持物体'

    def stop_best_effort(self) -> None:
        try:
            client = self._triggers["stop"]
            if not client.wait_for_service(timeout_sec=1.0):
                self.hold_unconfirmed = True
                self.get_logger().error("紧急停止服务不可用，停止状态未确认")
                return
            future = client.call_async(Trigger.Request())
            self._spin_until(future.done, 3.0, "stop 超时")
            response = future.result()
            if response is None or not response.success:
                message = response.message if response is not None else "无响应"
                self.hold_unconfirmed = True
                self.get_logger().error(f"紧急停止请求失败: {message}")
        except Exception as exc:
            self.hold_unconfirmed = True
            self.get_logger().error(f"紧急停止请求失败: {exc}")

    def _spin_until(
        self,
        predicate,
        timeout_s: float,
        message: str,
        *,
        monitor_motion: bool = False,
        check_cancel: bool = False,
        require_enabled: bool = True,
    ) -> None:
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and not predicate():
            if self._delegated_busy and time.monotonic()-self._last_task_heartbeat>.5:
                if self._heartbeat_future is None or self._heartbeat_future.done():
                    self._heartbeat_future=self._task_heartbeat.call_async(WebTeachCommand.Request(command='status'))
                    self._last_task_heartbeat=time.monotonic()
            if time.monotonic() >= deadline:
                raise TimeoutError(message)
            self._spin_once(timeout_sec=0.05)
            if (monitor_motion or check_cancel) and self.cancel_event is not None and self.cancel_event.is_set():
                raise RuntimeError("AI execution cancelled; hold requested" if monitor_motion else "AI execution cancelled")
            if monitor_motion:
                # In-motion watchdog: any axis losing enable aborts the
                # wait, and callers route that into their stop path.
                self._require_live_telemetry(require_enabled=require_enabled)
        if not predicate():
            raise RuntimeError("ROS 已停止")
