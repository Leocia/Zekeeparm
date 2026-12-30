"""ROS-only robot client used by visual grasping.

This client never opens the motor serial port.  The zekeepcontroller process
remains the sole hardware owner.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
import math
import threading
import time
from typing import Any
from uuid import uuid4

import numpy as np

from .ros_moveit_mixin import (
    MoveItGraspPlan,
    _ARM_JOINT_NAMES,
    _RosMoveItPlanningMixin,
)
from .ros_scene_mixin import _RosPlanningSceneMixin


def _joint_state_qos():
    from rclpy.qos import qos_profile_sensor_data

    return qos_profile_sensor_data


@dataclass(frozen=True)
class JointSample:
    positions: np.ndarray
    velocities: np.ndarray
    received_monotonic: float
    sequence: int


class JointStateCache:
    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._sample: JointSample | None = None
        self._sequence = 0

    def update(
        self,
        names,
        positions,
        velocities,
        *,
        received_monotonic: float,
    ) -> None:
        position_by_name = dict(zip(names, positions))
        velocity_by_name = dict(zip(names, velocities))
        missing = [name for name in _ARM_JOINT_NAMES if name not in position_by_name]
        missing_velocities = [
            name for name in _ARM_JOINT_NAMES if name not in velocity_by_name
        ]
        if missing or missing_velocities:
            return
        q = np.array([position_by_name[name] for name in _ARM_JOINT_NAMES], dtype=np.float64)
        qd = np.array(
            [velocity_by_name.get(name, 0.0) for name in _ARM_JOINT_NAMES],
            dtype=np.float64,
        )
        if not np.all(np.isfinite(q)) or not np.all(np.isfinite(qd)):
            return
        with self._condition:
            self._sequence += 1
            self._sample = JointSample(
                q,
                qd,
                float(received_monotonic),
                self._sequence,
            )
            self._condition.notify_all()

    def wait(self, timeout_s: float) -> JointSample:
        deadline = time.monotonic() + float(timeout_s)
        with self._condition:
            while self._sample is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise TimeoutError("joint_states not received")
                self._condition.wait(timeout=remaining)
            return self._sample

    def latest(self, *, max_age_s: float, now: float | None = None) -> JointSample:
        now = time.monotonic() if now is None else float(now)
        with self._condition:
            sample = self._sample
        if sample is None:
            raise RuntimeError("joint_states not received")
        age = now - sample.received_monotonic
        if age < 0.0 or age > float(max_age_s):
            raise RuntimeError(
                f"joint_states stale: age={age:.3f}s limit={float(max_age_s):.3f}s"
            )
        return sample


def _rotation_to_quaternion(rotation: np.ndarray) -> tuple[float, float, float, float]:
    matrix = np.asarray(rotation, dtype=np.float64)
    if matrix.shape != (3, 3):
        raise ValueError("rotation must have shape (3, 3)")
    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * scale
        qx = (matrix[2, 1] - matrix[1, 2]) / scale
        qy = (matrix[0, 2] - matrix[2, 0]) / scale
        qz = (matrix[1, 0] - matrix[0, 1]) / scale
    else:
        index = int(np.argmax(np.diag(matrix)))
        if index == 0:
            scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
            qw = (matrix[2, 1] - matrix[1, 2]) / scale
            qx = 0.25 * scale
            qy = (matrix[0, 1] + matrix[1, 0]) / scale
            qz = (matrix[0, 2] + matrix[2, 0]) / scale
        elif index == 1:
            scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
            qw = (matrix[0, 2] - matrix[2, 0]) / scale
            qx = (matrix[0, 1] + matrix[1, 0]) / scale
            qy = 0.25 * scale
            qz = (matrix[1, 2] + matrix[2, 1]) / scale
        else:
            scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
            qw = (matrix[1, 0] - matrix[0, 1]) / scale
            qx = (matrix[0, 2] + matrix[2, 0]) / scale
            qy = (matrix[1, 2] + matrix[2, 1]) / scale
            qz = 0.25 * scale
    quaternion = np.array([qx, qy, qz, qw], dtype=np.float64)
    quaternion /= np.linalg.norm(quaternion)
    return tuple(float(value) for value in quaternion)


class RosRobotClient(_RosMoveItPlanningMixin, _RosPlanningSceneMixin):
    def __init__(
        self,
        *,
        namespace: str,
        joint_state_topic: str,
        timeout_s: float,
        joint_state_max_age_s: float,
        T_link6_to_end: np.ndarray,
        gripper_open_width_m: float = 0.062,
        safe_home_timeout_s: float = 35.0,
    ) -> None:
        import rclpy
        from action_msgs.msg import GoalStatus
        from action_msgs.srv import CancelGoal
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from geometry_msgs.msg import Pose
        from moveit_msgs.action import ExecuteTrajectory
        from moveit_msgs.msg import (
            AttachedCollisionObject,
            CollisionObject,
            Constraints,
            JointConstraint,
            MoveItErrorCodes,
            PlanningScene,
            RobotState,
            RobotTrajectory,
        )
        from moveit_msgs.srv import (
            ApplyPlanningScene,
            GetCartesianPath,
            GetPlanningScene,
            GetMotionPlan,
            GetPositionIK,
            GetStateValidity,
        )
        from rclpy.action import ActionClient
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from zekeep_msgs.action import GripperGrasp, MoveToPose
        from zekeep_msgs.srv import GripperCommand
        from sensor_msgs.msg import JointState
        from shape_msgs.msg import SolidPrimitive
        from std_srvs.srv import Trigger
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from unique_identifier_msgs.msg import UUID

        gripper_open_width = float(gripper_open_width_m)
        if (
            not math.isfinite(gripper_open_width)
            or gripper_open_width < 0.0
            or gripper_open_width > 0.075
        ):
            raise ValueError("gripper open width must be within [0, 0.075] m")
        self._gripper_open_joint_position_m = gripper_open_width / 2.0

        self._rclpy = rclpy
        self._GoalStatus = GoalStatus
        self._CancelGoal = CancelGoal
        self._UUID = UUID
        self._Duration = Duration
        self._Pose = Pose
        self._ExecuteTrajectory = ExecuteTrajectory
        self._FollowJointTrajectory = FollowJointTrajectory
        self._JointTrajectory = JointTrajectory
        self._JointTrajectoryPoint = JointTrajectoryPoint
        self._ApplyPlanningScene = ApplyPlanningScene
        self._CollisionObject = CollisionObject
        self._AttachedCollisionObject = AttachedCollisionObject
        self._Constraints = Constraints
        self._GetCartesianPath = GetCartesianPath
        self._GetPlanningScene = GetPlanningScene
        self._GetMotionPlan = GetMotionPlan
        self._GetPositionIK = GetPositionIK
        self._GetStateValidity = GetStateValidity
        self._JointConstraint = JointConstraint
        self._MoveItErrorCodes = MoveItErrorCodes
        self._PlanningScene = PlanningScene
        self._RobotState = RobotState
        self._RobotTrajectory = RobotTrajectory
        self._SolidPrimitive = SolidPrimitive
        self._JointState = JointState
        self._MoveToPose = MoveToPose
        self._GripperGrasp = GripperGrasp
        self._GripperCommand = GripperCommand
        self._Trigger = Trigger
        self._owns_rclpy = not rclpy.ok()
        if self._owns_rclpy:
            rclpy.init()
        self._node = Node(f"zekeep_grasp_client_{int(time.time() * 1000) % 100000}")
        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._cache = JointStateCache()
        self._timeout_s = float(timeout_s)
        self._safe_home_timeout_s = float(safe_home_timeout_s)
        if not math.isfinite(self._safe_home_timeout_s) or self._safe_home_timeout_s <= 0.0:
            raise ValueError("safe-home timeout must be finite and positive")
        self._joint_state_max_age_s = float(joint_state_max_age_s)
        self._T_end_to_link6 = np.linalg.inv(np.asarray(T_link6_to_end, dtype=np.float64))
        self._active_goal = None
        self._unconfirmed_goal = None
        self._action_starting = False
        self._closing = False
        self._active_goal_lock = threading.Lock()
        ns = str(namespace).strip("/")
        self._node.create_subscription(
            JointState,
            joint_state_topic,
            self._joint_state_cb,
            _joint_state_qos(),
        )
        self._move_client = ActionClient(self._node, MoveToPose, f"/{ns}/move_to_pose")
        self._execute_trajectory_client = ActionClient(
            self._node,
            ExecuteTrajectory,
            "/execute_trajectory",
        )
        self._follow_joint_trajectory_client = ActionClient(
            self._node,
            FollowJointTrajectory,
            f"/{ns}/follow_joint_trajectory",
        )
        self._cartesian_client = self._node.create_client(
            GetCartesianPath,
            "/compute_cartesian_path",
        )
        self._motion_plan_client = self._node.create_client(
            GetMotionPlan,
            "/plan_kinematic_path",
        )
        self._compute_ik_client = self._node.create_client(
            GetPositionIK,
            "/compute_ik",
        )
        self._state_validity_client = self._node.create_client(
            GetStateValidity, "/check_state_validity"
        )
        self._planning_scene_client = self._node.create_client(
            ApplyPlanningScene,
            "/apply_planning_scene",
        )
        self._get_planning_scene_client = self._node.create_client(GetPlanningScene, '/get_planning_scene')
        self._grasp_client = ActionClient(
            self._node,
            GripperGrasp,
            f"/{ns}/gripper/grasp",
        )
        self._action_endpoints = {
            self._move_client: (f"/{ns}/move_to_pose", MoveToPose),
            self._execute_trajectory_client: ("/execute_trajectory", ExecuteTrajectory),
            self._follow_joint_trajectory_client: (f"/{ns}/follow_joint_trajectory", FollowJointTrajectory),
            self._grasp_client: (f"/{ns}/gripper/grasp", GripperGrasp),
        }
        self._open_client = self._node.create_client(
            GripperCommand,
            f"/{ns}/gripper/open",
        )
        self._gc_start_client = self._node.create_client(
            Trigger,
            f"/{ns}/gravity_compensation/start",
        )
        self._gc_stop_client = self._node.create_client(
            Trigger,
            f"/{ns}/gravity_compensation/stop",
        )
        self._safe_home_client = self._node.create_client(
            Trigger,
            f"/{ns}/safe_home",
        )
        self._disable_client = self._node.create_client(
            Trigger,
            f"/{ns}/disable",
        )
        self._stop_client = self._node.create_client(Trigger, f"/{ns}/stop")

    @property
    def joint_count(self) -> int:
        return len(_ARM_JOINT_NAMES)

    def start(
        self,
        *,
        require_gripper: bool = True,
        require_moveit: bool = False,
        require_direct_joint: bool = False,
    ) -> None:
        self._spin_thread.start()
        self._cache.wait(self._timeout_s)
        if not self._move_client.wait_for_server(timeout_sec=self._timeout_s):
            raise TimeoutError("move_to_pose action not available")
        if require_gripper:
            if not self._grasp_client.wait_for_server(timeout_sec=self._timeout_s):
                raise TimeoutError("gripper/grasp action not available")
            if not self._open_client.wait_for_service(timeout_sec=self._timeout_s):
                raise TimeoutError("gripper/open service not available")
        if require_moveit:
            if not self._cartesian_client.wait_for_service(
                timeout_sec=self._timeout_s
            ):
                raise TimeoutError("MoveIt compute_cartesian_path unavailable")
            if not self._motion_plan_client.wait_for_service(
                timeout_sec=self._timeout_s
            ):
                raise TimeoutError("MoveIt plan_kinematic_path unavailable")
            if not self._compute_ik_client.wait_for_service(
                timeout_sec=self._timeout_s
            ):
                raise TimeoutError("MoveIt compute_ik unavailable")
            if not self._execute_trajectory_client.wait_for_server(
                timeout_sec=self._timeout_s
            ):
                raise TimeoutError("MoveIt execute_trajectory unavailable")
            if not self._planning_scene_client.wait_for_service(
                timeout_sec=self._timeout_s
            ):
                raise TimeoutError("MoveIt apply_planning_scene unavailable")
        if require_direct_joint and not self._follow_joint_trajectory_client.wait_for_server(
            timeout_sec=self._timeout_s
        ):
            raise TimeoutError("follow_joint_trajectory action unavailable")

    def _joint_state_cb(self, message) -> None:
        self._cache.update(
            message.name,
            message.position,
            message.velocity,
            received_monotonic=time.monotonic(),
        )

    def get_state(self, request_feedback: bool = False):
        del request_feedback
        sample = self._cache.latest(max_age_s=self._joint_state_max_age_s)
        return sample.positions.copy(), sample.velocities.copy(), np.zeros(6)

    def latest_sample(self) -> JointSample:
        return self._cache.latest(max_age_s=self._joint_state_max_age_s)

    def is_stationary(self, max_velocity_rad_s: float) -> bool:
        sample = self.latest_sample()
        return bool(
            np.max(np.abs(sample.velocities)) <= float(max_velocity_rad_s)
        )

    def wait_until_stationary(
        self,
        *,
        velocity_tolerance_rad_s: float,
        required_samples: int,
        sample_interval_s: float,
        timeout_s: float,
        cancel_event: threading.Event | None = None,
    ) -> None:
        if required_samples <= 0:
            raise ValueError("required stationary samples must be positive")
        deadline = time.monotonic() + float(timeout_s)
        consecutive = 0
        last_sequence = -1
        peak_velocity = float("inf")
        peak_joint_index = 0
        while time.monotonic() < deadline:
            if cancel_event is not None and cancel_event.is_set():
                raise RuntimeError("stationary wait cancelled")
            sample = self.latest_sample()
            if sample.sequence == last_sequence:
                time.sleep(max(float(sample_interval_s), 0.001))
                continue
            last_sequence = sample.sequence
            absolute_velocities = np.abs(sample.velocities)
            peak_joint_index = int(np.argmax(absolute_velocities))
            peak_velocity = float(absolute_velocities[peak_joint_index])
            if peak_velocity <= float(velocity_tolerance_rad_s):
                consecutive += 1
                if consecutive >= int(required_samples):
                    return
            else:
                consecutive = 0
            time.sleep(max(float(sample_interval_s), 0.0))
        raise TimeoutError(
            "robot joint feedback did not become stationary: "
            f"joint={_ARM_JOINT_NAMES[peak_joint_index]} "
            f"peak_velocity={peak_velocity:.6f}rad/s "
            f"limit={float(velocity_tolerance_rad_s):.6f}rad/s"
        )

    def wait_for_settle(
        self,
        target_positions: np.ndarray,
        *,
        position_tolerance_rad: float,
        velocity_tolerance_rad_s: float,
        required_samples: int,
        sample_interval_s: float,
        timeout_s: float,
        cancel_event: threading.Event | None = None,
    ) -> None:
        target = np.asarray(target_positions, dtype=np.float64).reshape(-1)[:6]
        if target.size != 6 or not np.all(np.isfinite(target)):
            raise ValueError("settle target must contain six finite joint positions")
        if required_samples <= 0:
            raise ValueError("required settle samples must be positive")
        deadline = time.monotonic() + float(timeout_s)
        consecutive = 0
        last_sequence = -1
        while time.monotonic() < deadline:
            if cancel_event is not None and cancel_event.is_set():
                raise RuntimeError("settle wait cancelled")
            sample = self.latest_sample()
            if sample.sequence == last_sequence:
                time.sleep(max(float(sample_interval_s), 0.001))
                continue
            last_sequence = sample.sequence
            position_error = float(np.max(np.abs(sample.positions - target)))
            peak_velocity = float(np.max(np.abs(sample.velocities)))
            if (
                position_error <= float(position_tolerance_rad)
                and peak_velocity <= float(velocity_tolerance_rad_s)
            ):
                consecutive += 1
                if consecutive >= int(required_samples):
                    return
            else:
                consecutive = 0
            time.sleep(max(float(sample_interval_s), 0.0))
        raise TimeoutError("robot joint feedback did not settle at motion target")

    def assert_capture_sync(self, capture_monotonic: float, tolerance_s: float) -> None:
        sample = self.latest_sample()
        delta = abs(float(capture_monotonic) - sample.received_monotonic)
        if delta > float(tolerance_s):
            raise RuntimeError(
                f"RGB-D/joint-state sync error {delta:.3f}s exceeds "
                f"{float(tolerance_s):.3f}s"
            )

    def move_end_pose(self, T_base_to_end: np.ndarray, duration: float) -> bool:
        T_base_to_link6 = (
            np.asarray(T_base_to_end, dtype=np.float64) @ self._T_end_to_link6
        )
        goal = self._MoveToPose.Goal()
        goal.target_pose = self._pose_message(T_base_to_link6)
        goal.duration = float(duration)
        # duration is requested timing; POS_VEL may stretch it. Keep a bounded
        # transport wait while the server enforces planned timing and settling.
        result = self._run_action(self._move_client, goal, max(float(duration) + 10.0, 120.0))
        return bool(result.success)

    def execute_moveit_trajectory(self, trajectory, timeout_s: float, *, cancel_event=None) -> None:
        goal = self._ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        result = self._run_action(
            self._execute_trajectory_client,
            goal,
            max(
                float(timeout_s),
                self.trajectory_duration_s(trajectory) + 5.0,
            ),
            cancel_event=cancel_event,
        )
        if int(result.error_code.val) != int(self._MoveItErrorCodes.SUCCESS):
            raise RuntimeError(
                "MoveIt trajectory execution failed: "
                f"code={int(result.error_code.val)} "
                f"{getattr(result.error_code, 'message', '')}"
            )

    def execute_planned_joint_trajectory(self, trajectory, *, cancel_event=None) -> None:
        """Send a collision-checked MoveIt plan through the controller task endpoint."""
        goal = self._FollowJointTrajectory.Goal()
        goal.trajectory = trajectory.joint_trajectory
        if tuple(goal.trajectory.joint_names) != _ARM_JOINT_NAMES:
            raise ValueError('planned trajectory must contain the six ordered arm joints')
        result = self._run_action(self._follow_joint_trajectory_client, goal,
            self.trajectory_duration_s(trajectory) + 8.0, cancel_event=cancel_event)
        if result.error_code != self._FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(result.error_string or 'planned controller trajectory failed')

    def execute_direct_joint_target(
        self,
        target_positions: np.ndarray,
        *,
        duration_s: float,
        cancel_event: threading.Event | None = None,
    ) -> None:
        target = np.asarray(target_positions, dtype=np.float64).reshape(-1)
        duration = float(duration_s)
        if target.size != len(_ARM_JOINT_NAMES) or not np.all(np.isfinite(target)):
            raise ValueError("direct joint target must contain six finite positions")
        if not math.isfinite(duration) or duration <= 0.0:
            raise ValueError("direct joint duration must be positive")

        trajectory = self._JointTrajectory()
        trajectory.joint_names = list(_ARM_JOINT_NAMES)
        # Explicitly provide the measured start state. A one-point goal makes
        # the controller infer the start asynchronously; after a grasp/lift
        # that can intermittently trigger a start-state/path rejection.
        start = np.asarray(self.latest_sample().positions, dtype=np.float64).reshape(-1)
        if start.size != len(_ARM_JOINT_NAMES) or not np.all(np.isfinite(start)):
            raise RuntimeError("cannot execute direct joint target without joint state")

        start_point = self._JointTrajectoryPoint()
        start_point.positions = [float(value) for value in start]
        start_point.time_from_start = self._Duration()
        start_point.time_from_start.sec = 0
        start_point.time_from_start.nanosec = 0

        target_point = self._JointTrajectoryPoint()
        target_point.positions = [float(value) for value in target]
        target_point.time_from_start = self._Duration()
        target_point.time_from_start.sec = int(duration)
        target_point.time_from_start.nanosec = int((duration - int(duration)) * 1e9)
        trajectory.points = [start_point, target_point]

        goal = self._FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        if cancel_event is None:
            result = self._run_action(
                self._follow_joint_trajectory_client,
                goal,
                duration + 5.0,
            )
        else:
            result = self._run_action(
                self._follow_joint_trajectory_client,
                goal,
                duration + 5.0,
                cancel_event=cancel_event,
            )
        if int(result.error_code) != int(
            self._FollowJointTrajectory.Result.SUCCESSFUL
        ):
            raise RuntimeError(
                "direct joint trajectory failed: "
                f"code={int(result.error_code)} "
                f"{getattr(result, 'error_string', '')}"
            )

    def execute_joint_trajectory(
        self,
        waypoints,
        *,
        cancel_event: threading.Event | None = None,
    ) -> None:
        if len(waypoints) < 2:
            raise ValueError("joint trajectory requires at least two waypoints")
        trajectory = self._JointTrajectory()
        trajectory.joint_names = list(_ARM_JOINT_NAMES)
        previous_time = -1.0
        for index, waypoint in enumerate(waypoints):
            positions = np.asarray(waypoint.positions, dtype=np.float64).reshape(-1)
            velocities = np.asarray(waypoint.velocities, dtype=np.float64).reshape(-1)
            timestamp = float(waypoint.time_from_start_s)
            if (
                positions.size != len(_ARM_JOINT_NAMES)
                or velocities.size != len(_ARM_JOINT_NAMES)
                or not np.all(np.isfinite(positions))
                or not np.all(np.isfinite(velocities))
                or not math.isfinite(timestamp)
                or timestamp < 0.0
                or (index > 0 and timestamp <= previous_time)
            ):
                raise ValueError("joint trajectory contains an invalid waypoint")
            point = self._JointTrajectoryPoint()
            point.positions = [float(value) for value in positions]
            point.velocities = [float(value) for value in velocities]
            seconds = int(timestamp)
            nanoseconds = int(round((timestamp - seconds) * 1_000_000_000))
            if nanoseconds >= 1_000_000_000:
                seconds += 1
                nanoseconds -= 1_000_000_000
            point.time_from_start = self._Duration()
            point.time_from_start.sec = seconds
            point.time_from_start.nanosec = nanoseconds
            trajectory.points.append(point)
            previous_time = timestamp

        goal = self._FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        if cancel_event is None:
            result = self._run_action(
                self._follow_joint_trajectory_client,
                goal,
                previous_time + 5.0,
            )
        else:
            result = self._run_action(
                self._follow_joint_trajectory_client,
                goal,
                previous_time + 5.0,
                cancel_event=cancel_event,
            )
        if int(result.error_code) != int(
            self._FollowJointTrajectory.Result.SUCCESSFUL
        ):
            raise RuntimeError(
                "joint trajectory failed: "
                f"code={int(result.error_code)} "
                f"{getattr(result, 'error_string', '')}"
            )

    def start_gravity_compensation(self) -> None:
        self._call_trigger_service(
            self._gc_start_client,
            "start gravity compensation",
        )

    def stop_gravity_compensation(self) -> None:
        self._call_trigger_service(
            self._gc_stop_client,
            "stop gravity compensation",
        )

    def safe_home(self) -> None:
        self._call_trigger_service(
            self._safe_home_client,
            "safe home",
            timeout_s=self._safe_home_timeout_s,
        )

    def disable(self) -> None:
        self._call_trigger_service(
            self._disable_client,
            "disable",
        )

    def stop_and_hold(self) -> None:
        self._call_trigger_service(self._stop_client, "stop and hold")

    def open_gripper(self) -> None:
        request = self._GripperCommand.Request()
        future = self._open_client.call_async(request)
        result = self._wait_future(future, self._timeout_s)
        if result is None or not result.success:
            message = result.message if result is not None else "no response"
            raise RuntimeError(f"gripper open failed: {message}")

    def grasp(self, *, closing_torque: float = 0.0, hold_torque: float = 0.0, cancel_event=None) -> bool:
        goal = self._GripperGrasp.Goal()
        goal.closing_torque = float(closing_torque)
        goal.hold_torque = float(hold_torque)
        goal.timeout = 0.0
        result = self._run_action(
            self._grasp_client,
            goal,
            self._timeout_s,
            cancel_event=cancel_event,
        )
        return bool(result.object_detected)

    def _run_action(self, client, goal, timeout_s: float, *, cancel_event=None):
        if cancel_event is not None and cancel_event.is_set():
            raise RuntimeError("ROS action cancelled before sending")
        with self._active_goal_lock:
            pending = self._unconfirmed_goal
        if pending is not None:
            self._recover_goal_by_id(pending, self._timeout_s)
        goal_id = self._UUID(uuid=list(uuid4().bytes))
        with self._active_goal_lock:
            if (self._closing or self._active_goal is not None or self._action_starting
                    or self._unconfirmed_goal is not None):
                raise RuntimeError("another ROS action is active or its termination is unconfirmed")
            if cancel_event is not None and cancel_event.is_set():
                raise RuntimeError("ROS action cancelled before sending")
            self._action_starting = True
        send_future = None
        try:
            send_future = client.send_goal_async(goal, goal_uuid=goal_id)
            goal_handle = self._wait_future(send_future, self._timeout_s, cancel_event=cancel_event)
        except BaseException:
            with self._active_goal_lock:
                if send_future is None:
                    self._action_starting = False
                else:
                    pending = (client, goal_id)
                    self._unconfirmed_goal = pending
                    self._action_starting = False
            if send_future is not None:
                send_future.add_done_callback(lambda future: self._cancel_late_goal(future, pending))
            raise
        if goal_handle is None:
            with self._active_goal_lock:
                self._unconfirmed_goal = (client, goal_id)
                self._action_starting = False
            raise RuntimeError("ROS action acceptance unconfirmed")
        with self._active_goal_lock:
            if goal_handle.accepted:
                self._active_goal = goal_handle
            self._action_starting = False
        if not goal_handle.accepted:
            raise RuntimeError("ROS action goal rejected")

        terminal = False
        try:
            wrapped = self._wait_future(
                goal_handle.get_result_async(),
                max(float(timeout_s), self._timeout_s),
                cancel_event=cancel_event,
            )
            terminal = self._result_is_terminal(wrapped)
            if not terminal:
                raise RuntimeError("ROS action returned no confirmed terminal result")
            if cancel_event is not None and cancel_event.is_set():
                raise RuntimeError("ROS action cancelled")
            if wrapped.status != self._GoalStatus.STATUS_SUCCEEDED:
                message = (
                    getattr(wrapped.result, "message", "")
                    or getattr(wrapped.result, "error_string", "")
                    or "action failed"
                )
                raise RuntimeError(message)
            return wrapped.result
        except BaseException as action_error:
            if not terminal:
                try:
                    self._cancel_and_confirm(goal_handle, 2.0)
                    terminal = True
                except Exception as cancel_error:
                    raise RuntimeError(f"{action_error}; Action termination unconfirmed: {cancel_error}") from action_error
            raise
        finally:
            if terminal:
                self._clear_goal_tracking(goal_handle)

    def _result_is_terminal(self, wrapped) -> bool:
        return wrapped is not None and wrapped.status in (
            self._GoalStatus.STATUS_SUCCEEDED,
            self._GoalStatus.STATUS_CANCELED,
            self._GoalStatus.STATUS_ABORTED,
        )

    def _clear_goal_tracking(self, goal) -> None:
        with self._active_goal_lock:
            if self._active_goal is goal:
                self._active_goal = None

    def _cancel_late_goal(self, future, pending) -> None:
        """Keep the original UUID available for recovery if the response fails."""
        try:
            goal = future.result()
        except Exception as exc:
            self._node.get_logger().error(f"ROS action acceptance unconfirmed: {exc}; cancel can retry by UUID")
            return
        if goal is None:
            self._node.get_logger().error("ROS action acceptance unconfirmed; cancel can retry by UUID")
            return
        with self._active_goal_lock:
            if self._unconfirmed_goal is not pending:
                return
            if goal.accepted:
                self._active_goal = goal
            self._unconfirmed_goal = None
            self._action_starting = False
        if goal.accepted:
            threading.Thread(target=self._cancel_late_goal_and_confirm,
                             args=(goal,), daemon=True).start()

    def _recover_goal_by_id(self, pending, timeout_s: float) -> None:
        """Recover without a goal handle using the same goal ID on both services."""
        action_client, goal_id = pending
        action_name, action_type = self._action_endpoints[action_client]
        deadline = time.monotonic() + float(timeout_s)
        cancel_client = self._node.create_client(self._CancelGoal, f"{action_name}/_action/cancel_goal")
        result_client = None
        try:
            result_service = action_type.Impl.GetResultService
            result_client = self._node.create_client(result_service, f"{action_name}/_action/get_result")
            if not cancel_client.wait_for_service(timeout_sec=max(0.0, deadline - time.monotonic())):
                raise TimeoutError("ROS action cancellation service unavailable")
            if not result_client.wait_for_service(timeout_sec=max(0.0, deadline - time.monotonic())):
                raise TimeoutError("ROS action result service unavailable")
            cancel = self._CancelGoal.Request()
            cancel.goal_info.goal_id = goal_id
            cancel_client.call_async(cancel)
            result = result_service.Request()
            result.goal_id = goal_id
            wrapped = self._wait_future(result_client.call_async(result), max(0.0, deadline - time.monotonic()))
            if not self._result_is_terminal(wrapped):
                status = None if wrapped is None else wrapped.status
                raise RuntimeError(
                    f"{action_name} goal {bytes(goal_id.uuid).hex()} termination unconfirmed: "
                    f"status={status}; retry cancellation"
                )
        finally:
            if result_client is not None:
                self._node.destroy_client(result_client)
            self._node.destroy_client(cancel_client)
        with self._active_goal_lock:
            if self._unconfirmed_goal is pending:
                self._unconfirmed_goal = None
                self._action_starting = False
            if self._active_goal is not None and self._active_goal.goal_id == goal_id:
                self._active_goal = None

    def _cancel_late_goal_and_confirm(self, goal) -> None:
        try:
            self._cancel_and_confirm(goal, self._timeout_s)
        except Exception as exc:
            self._node.get_logger().error(f"Late ROS action termination unconfirmed: {exc}")
            return
        self._clear_goal_tracking(goal)

    def _cancel_and_confirm(self, goal, timeout_s: float) -> None:
        deadline = time.monotonic() + float(timeout_s)
        try:
            self._wait_future(goal.cancel_goal_async(), max(0.0, deadline - time.monotonic()))
        except Exception:
            # A goal may have completed while cancellation was in flight.
            # Verify its result before clearing ownership even in that case.
            pass
        wrapped = self._wait_future(goal.get_result_async(), max(0.0, deadline - time.monotonic()))
        if not self._result_is_terminal(wrapped):
            status = None if wrapped is None else wrapped.status
            raise RuntimeError(f"ROS action termination unconfirmed: status={status}")

    def cancel_active(self, timeout_s: float = 2.0) -> None:
        """Wait for an in-flight goal response and confirm its terminal result."""
        deadline = time.monotonic() + float(timeout_s)
        while True:
            with self._active_goal_lock:
                goal = self._active_goal
                pending = self._action_starting
                unconfirmed = self._unconfirmed_goal
            if unconfirmed is not None:
                self._recover_goal_by_id(unconfirmed, max(0.0, deadline - time.monotonic()))
                return
            if goal is not None:
                self._cancel_and_confirm(goal, max(0.0, deadline - time.monotonic()))
                self._clear_goal_tracking(goal)
                return
            if not pending:
                return
            if time.monotonic() >= deadline:
                raise TimeoutError("ROS action acceptance unconfirmed; cancellation pending")
            time.sleep(0.01)

    def _wait_future(self, future, timeout_s: float, *, cancel_event=None):
        deadline = time.monotonic() + float(timeout_s)
        while not future.done():
            if cancel_event is not None and cancel_event.is_set():
                raise RuntimeError('ROS request cancelled')
            if time.monotonic() >= deadline:
                raise TimeoutError("ROS request timed out")
            time.sleep(0.01)
        return future.result()

    def _call_trigger_service(
        self,
        client,
        label: str,
        *,
        timeout_s: float | None = None,
    ) -> None:
        timeout = self._timeout_s if timeout_s is None else float(timeout_s)
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f"{label} service not available")
        result = self._wait_future(
            client.call_async(self._Trigger.Request()),
            timeout,
        )
        if result is None or not result.success:
            message = result.message if result is not None else "no response"
            raise RuntimeError(f"{label} failed: {message}")

    def _pose_message(self, transform: np.ndarray):
        message = self._Pose()
        message.position.x, message.position.y, message.position.z = (
            float(value) for value in transform[:3, 3]
        )
        qx, qy, qz, qw = _rotation_to_quaternion(transform[:3, :3])
        message.orientation.x = qx
        message.orientation.y = qy
        message.orientation.z = qz
        message.orientation.w = qw
        return message

    def close(self) -> None:
        with self._active_goal_lock:
            self._closing = True
        self.cancel_active()
        self._executor.shutdown(timeout_sec=2.0)
        if self._spin_thread.is_alive():
            self._spin_thread.join(timeout=2.0)
        self._node.destroy_node()
        if self._owns_rclpy and self._rclpy.ok():
            self._rclpy.shutdown()
