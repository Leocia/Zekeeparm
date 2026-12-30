"""MoveIt IK, joint/Cartesian planning, and trajectory timing mixin."""
from __future__ import annotations

import copy
from dataclasses import dataclass
import math
import time
from typing import Any

import numpy as np


_ARM_JOINT_NAMES = tuple(f"joint{index}" for index in range(1, 7))


@dataclass(frozen=True)
class MoveItGraspPlan:
    outward_trajectory: Any
    return_trajectory: Any
    outward_final_positions: np.ndarray
    return_final_positions: np.ndarray


class _RosMoveItPlanningMixin:
    """MoveIt IK, OMPL/direct/Cartesian path planning, and timing helpers."""

    def solve_end_pose_ik(
        self,
        T_base_to_end: np.ndarray,
        seed_positions: np.ndarray,
        *,
        timeout_s: float,
        attempts: int,
    ) -> tuple[np.ndarray | None, int]:
        transform = np.asarray(T_base_to_end, dtype=np.float64)
        seed = np.asarray(seed_positions, dtype=np.float64).reshape(-1)
        timeout = float(timeout_s)
        if transform.shape != (4, 4) or not np.all(np.isfinite(transform)):
            raise ValueError("MoveIt IK target must be a finite 4x4 transform")
        if seed.size != len(_ARM_JOINT_NAMES) or not np.all(np.isfinite(seed)):
            raise ValueError("MoveIt IK seed must contain six finite joints")
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError("MoveIt IK timeout must be positive")
        if int(attempts) <= 0:
            raise ValueError("MoveIt IK attempts must be positive")

        request = self._GetPositionIK.Request()
        ik_request = request.ik_request
        ik_request.group_name = "arm"
        ik_request.robot_state = self._robot_state(seed)
        ik_request.avoid_collisions = True
        ik_request.ik_link_name = "link6"
        ik_request.pose_stamped.header.frame_id = "base_link"
        ik_request.pose_stamped.pose = self._pose_message(
            transform @ self._T_end_to_link6
        )
        duration = self._Duration()
        duration.sec = int(timeout)
        duration.nanosec = int(round((timeout - duration.sec) * 1e9))
        if duration.nanosec >= 1_000_000_000:
            duration.sec += 1
            duration.nanosec -= 1_000_000_000
        ik_request.timeout = duration
        if hasattr(ik_request, "attempts"):
            ik_request.attempts = int(attempts)

        response = self._wait_future(
            self._compute_ik_client.call_async(request),
            max(self._timeout_s, timeout + 1.0),
        )
        if response is None:
            raise RuntimeError("MoveIt compute_ik returned no response")
        error_code = int(response.error_code.val)
        if error_code != int(self._MoveItErrorCodes.SUCCESS):
            return None, error_code

        joint_state = response.solution.joint_state
        position_by_name = dict(zip(joint_state.name, joint_state.position))
        missing = [
            name for name in _ARM_JOINT_NAMES if name not in position_by_name
        ]
        if missing:
            raise RuntimeError(
                f"MoveIt IK solution missing joints: {','.join(missing)}"
            )
        solution = np.array(
            [position_by_name[name] for name in _ARM_JOINT_NAMES],
            dtype=np.float64,
        )
        if not np.all(np.isfinite(solution)):
            raise RuntimeError("MoveIt IK returned non-finite joints")
        return solution, error_code

    def plan_joint_goal(
        self,
        start_positions: np.ndarray,
        target_positions: np.ndarray,
        *,
        pipeline_id: str,
        planner_id: str,
        num_planning_attempts: int,
        allowed_planning_time_s: float,
        max_velocity_scaling_factor: float,
        max_acceleration_scaling_factor: float,
        joint_tolerance_rad: float,
        label: str,
        gripper_open: bool = False,
    ):
        start = np.asarray(start_positions, dtype=np.float64).reshape(-1)
        target = np.asarray(target_positions, dtype=np.float64).reshape(-1)
        if (
            start.size != len(_ARM_JOINT_NAMES)
            or target.size != len(_ARM_JOINT_NAMES)
            or not np.all(np.isfinite(start))
            or not np.all(np.isfinite(target))
        ):
            raise ValueError(
                "MoveIt joint plan requires six finite start and target joints"
            )
        attempts = int(num_planning_attempts)
        planning_time = float(allowed_planning_time_s)
        velocity_scale = float(max_velocity_scaling_factor)
        acceleration_scale = float(max_acceleration_scaling_factor)
        tolerance = float(joint_tolerance_rad)
        if attempts <= 0:
            raise ValueError("MoveIt planning attempts must be positive")
        if not math.isfinite(planning_time) or planning_time <= 0.0:
            raise ValueError("MoveIt planning time must be positive")
        if (
            not math.isfinite(velocity_scale)
            or not 0.0 < velocity_scale <= 1.0
            or not math.isfinite(acceleration_scale)
            or not 0.0 < acceleration_scale <= 1.0
        ):
            raise ValueError("MoveIt scaling factors must be in (0, 1]")
        if not math.isfinite(tolerance) or tolerance <= 0.0:
            raise ValueError("MoveIt joint goal tolerance must be positive")

        constraints = self._Constraints()
        constraints.name = f"{label}_joint_goal"
        constraints.joint_constraints = []
        for joint_name, position in zip(_ARM_JOINT_NAMES, target):
            constraint = self._JointConstraint()
            constraint.joint_name = joint_name
            constraint.position = float(position)
            constraint.tolerance_above = tolerance
            constraint.tolerance_below = tolerance
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)

        request = self._GetMotionPlan.Request()
        motion_request = request.motion_plan_request
        motion_request.start_state = self._robot_state(
            start,
            gripper_joint_position_m=(
                self._gripper_open_joint_position_m if gripper_open else None
            ),
        )
        motion_request.goal_constraints = [constraints]
        motion_request.pipeline_id = str(pipeline_id)
        motion_request.planner_id = str(planner_id)
        motion_request.group_name = "arm"
        motion_request.num_planning_attempts = attempts
        motion_request.allowed_planning_time = planning_time
        motion_request.max_velocity_scaling_factor = velocity_scale
        motion_request.max_acceleration_scaling_factor = acceleration_scale

        response = self._wait_future(
            self._motion_plan_client.call_async(request),
            max(self._timeout_s, planning_time + 1.0),
        )
        if response is None:
            raise RuntimeError(f"MoveIt {label} OMPL plan returned no response")
        plan_response = response.motion_plan_response
        error_code = int(plan_response.error_code.val)
        if error_code != int(self._MoveItErrorCodes.SUCCESS):
            raise RuntimeError(
                f"MoveIt {label} OMPL plan failed: "
                f"code={error_code} "
                f"{getattr(plan_response.error_code, 'message', '')}"
            )
        trajectory = plan_response.trajectory
        final_positions = self.trajectory_final_positions(trajectory)
        if np.max(np.abs(final_positions - target)) > tolerance + 1e-6:
            raise RuntimeError(f"MoveIt {label} OMPL trajectory missed joint goal")
        return trajectory

    def plan_direct_joint_path(
        self,
        start_positions: np.ndarray,
        target_positions: np.ndarray,
        *,
        max_joint_velocity_rad_s: float,
        gripper_open: bool = False,
        cancel_event=None,
    ):
        """Return a checked joint-space line, or None to allow MoveIt replanning."""
        start = np.asarray(start_positions, dtype=np.float64).reshape(-1)
        target = np.asarray(target_positions, dtype=np.float64).reshape(-1)
        speed = float(max_joint_velocity_rad_s)
        if (
            start.shape != (6,)
            or target.shape != (6,)
            or not np.all(np.isfinite(start))
            or not np.all(np.isfinite(target))
            or not math.isfinite(speed)
            or speed <= 0.0
        ):
            raise ValueError("invalid direct joint path")
        if not self._state_validity_client.wait_for_service(timeout_sec=1.0):
            return None

        distance = float(np.max(np.abs(target - start)))
        count = max(1, math.ceil(distance / 0.01))
        deadline = time.monotonic() + 30.0
        for positions in np.linspace(start, target, count + 1):
            if cancel_event is not None and cancel_event.is_set():
                raise RuntimeError("direct joint planning cancelled")
            request = self._GetStateValidity.Request()
            request.robot_state = self._robot_state(
                positions,
                gripper_joint_position_m=(
                    self._gripper_open_joint_position_m if gripper_open else None
                ),
            )
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return None
            future = self._state_validity_client.call_async(request)
            try:
                response = self._wait_future(
                    future,
                    min(self._timeout_s, remaining),
                    cancel_event=cancel_event,
                )
            except TimeoutError:
                future.cancel()
                return None
            if response is None or not response.valid:
                return None

        trajectory = self._RobotTrajectory()
        trajectory.joint_trajectory.joint_names = list(_ARM_JOINT_NAMES)
        # Zero endpoint velocities make the controller's cubic stay on the checked line.
        duration = max(0.02, 1.5 * distance / speed)
        for positions, timestamp in ((start, 0.0), (target, duration)):
            point = self._JointTrajectoryPoint()
            point.positions = positions.tolist()
            point.velocities = [0.0] * 6
            secs, nanosecs = divmod(math.ceil(timestamp * 1e9), 1_000_000_000)
            point.time_from_start.sec = secs
            point.time_from_start.nanosec = nanosecs
            trajectory.joint_trajectory.points.append(point)
        return trajectory

    def plan_cartesian_grasp_path(
        self,
        waypoint_transforms_base_to_end,
        *,
        grasp_index: int,
        start_positions: np.ndarray,
        max_step_m: float,
        revolute_jump_threshold_rad: float,
        max_joint_velocity_rad_s: float = 0.25,
    ) -> MoveItGraspPlan:
        transforms = tuple(
            np.asarray(transform, dtype=np.float64)
            for transform in waypoint_transforms_base_to_end
        )
        if len(transforms) < 3:
            raise ValueError("grasp path requires at least three waypoints")
        if not 0 < int(grasp_index) < len(transforms) - 1:
            raise ValueError("grasp_index must split outward and return paths")
        if any(transform.shape != (4, 4) for transform in transforms):
            raise ValueError("waypoint transforms must have shape (4, 4)")

        outward_trajectory = self.plan_cartesian_end_path(
            np.asarray(start_positions, dtype=np.float64),
            transforms[1 : int(grasp_index) + 1],
            max_step_m=max_step_m,
            revolute_jump_threshold_rad=revolute_jump_threshold_rad,
            max_joint_velocity_rad_s=max_joint_velocity_rad_s,
            label="outward",
        )
        outward_final = self.trajectory_final_positions(outward_trajectory)
        return_trajectory = self.plan_cartesian_end_path(
            outward_final,
            transforms[int(grasp_index) + 1 :],
            max_step_m=max_step_m,
            revolute_jump_threshold_rad=revolute_jump_threshold_rad,
            max_joint_velocity_rad_s=max_joint_velocity_rad_s,
            label="return",
        )
        return MoveItGraspPlan(
            outward_trajectory=outward_trajectory,
            return_trajectory=return_trajectory,
            outward_final_positions=outward_final,
            return_final_positions=self.trajectory_final_positions(return_trajectory),
        )

    def plan_cartesian_end_path(
        self,
        start_positions: np.ndarray,
        waypoint_transforms_base_to_end,
        *,
        max_step_m: float,
        revolute_jump_threshold_rad: float,
        max_joint_velocity_rad_s: float = 0.25,
        gripper_open: bool = False,
        label: str,
    ):
        link6_transforms = tuple(
            np.asarray(transform, dtype=np.float64) @ self._T_end_to_link6
            for transform in waypoint_transforms_base_to_end
        )
        if not link6_transforms:
            raise ValueError("MoveIt Cartesian path requires a waypoint")
        return self._compute_cartesian_path(
            start_positions,
            link6_transforms,
            max_step_m=max_step_m,
            revolute_jump_threshold_rad=revolute_jump_threshold_rad,
            max_joint_velocity_rad_s=max_joint_velocity_rad_s,
            gripper_open=bool(gripper_open),
            label=label,
        )

    def diagnose_cartesian_end_path(
        self,
        start_positions: np.ndarray,
        waypoint_transforms_base_to_end,
        *,
        max_step_m: float,
        revolute_jump_threshold_rad: float,
    ) -> dict[str, tuple[int, float]]:
        """Probe partial Cartesian failures without returning executable paths."""
        link6_transforms = tuple(
            np.asarray(transform, dtype=np.float64) @ self._T_end_to_link6
            for transform in waypoint_transforms_base_to_end
        )
        probes = (
            ("no_jump", 0.0, True),
            ("no_collision", float(revolute_jump_threshold_rad), False),
            ("no_jump_no_collision", 0.0, False),
        )
        diagnostics: dict[str, tuple[int, float]] = {}
        for name, jump_threshold, avoid_collisions in probes:
            response = self._request_cartesian_path(
                start_positions,
                link6_transforms,
                max_step_m=max_step_m,
                revolute_jump_threshold_rad=jump_threshold,
                avoid_collisions=avoid_collisions,
                gripper_open=True,
                label=f"diagnostic_{name}",
            )
            diagnostics[name] = (
                int(response.error_code.val),
                float(response.fraction),
            )
        return diagnostics

    def _request_cartesian_path(
        self,
        start_positions: np.ndarray,
        waypoint_transforms_base_to_link6,
        *,
        max_step_m: float,
        revolute_jump_threshold_rad: float,
        avoid_collisions: bool,
        gripper_open: bool,
        label: str,
    ):
        request = self._GetCartesianPath.Request()
        request.header.frame_id = "base_link"
        request.start_state = self._robot_state(
            start_positions,
            gripper_joint_position_m=(
                self._gripper_open_joint_position_m if gripper_open else None
            ),
        )
        request.group_name = "arm"
        request.link_name = "link6"
        request.waypoints = [
            self._pose_message(transform)
            for transform in waypoint_transforms_base_to_link6
        ]
        request.max_step = float(max_step_m)
        request.jump_threshold = 0.0
        request.prismatic_jump_threshold = 0.0
        request.revolute_jump_threshold = float(revolute_jump_threshold_rad)
        request.avoid_collisions = bool(avoid_collisions)
        response = self._wait_future(
            self._cartesian_client.call_async(request),
            self._timeout_s,
        )
        if response is None:
            raise RuntimeError(f"MoveIt {label} Cartesian plan returned no response")
        return response

    def _compute_cartesian_path(
        self,
        start_positions: np.ndarray,
        waypoint_transforms_base_to_link6,
        *,
        max_step_m: float,
        revolute_jump_threshold_rad: float,
        max_joint_velocity_rad_s: float,
        gripper_open: bool,
        label: str,
    ):
        response = self._request_cartesian_path(
            start_positions,
            waypoint_transforms_base_to_link6,
            max_step_m=max_step_m,
            revolute_jump_threshold_rad=revolute_jump_threshold_rad,
            avoid_collisions=True,
            gripper_open=gripper_open,
            label=label,
        )
        error_code = int(response.error_code.val)
        fraction = float(response.fraction)
        if (
            error_code != int(self._MoveItErrorCodes.SUCCESS)
            or not math.isfinite(fraction)
            or fraction < 1.0 - 1e-6
        ):
            message = getattr(response.error_code, "message", "")
            raise RuntimeError(
                f"MoveIt {label} Cartesian plan failed: "
                f"code={error_code} fraction={fraction:.3f} {message}"
            )
        self.time_parameterize_trajectory(
            response.solution,
            start_positions=start_positions,
            max_joint_velocity_rad_s=max_joint_velocity_rad_s,
        )
        self.trajectory_final_positions(response.solution)
        return response.solution

    def _robot_state(
        self,
        positions: np.ndarray,
        *,
        gripper_joint_position_m: float | None = None,
    ):
        values = np.asarray(positions, dtype=np.float64).reshape(-1)
        if values.size != len(_ARM_JOINT_NAMES) or not np.all(np.isfinite(values)):
            raise ValueError("MoveIt start state must contain six finite joints")
        names = list(_ARM_JOINT_NAMES)
        state_positions = [float(value) for value in values]
        if gripper_joint_position_m is not None:
            gripper_position = float(gripper_joint_position_m)
            if (
                not math.isfinite(gripper_position)
                or gripper_position < 0.0
                or gripper_position > 0.031
            ):
                raise ValueError(
                    "MoveIt gripper joint position must be within [0, 0.031] m"
                )
            names.extend(("gripper_joint", "right_joint"))
            state_positions.extend((gripper_position, gripper_position))
        joint_state = self._JointState()
        joint_state.name = names
        joint_state.position = state_positions
        state = self._RobotState()
        state.is_diff = True  # Preserve attached payloads and unspecified joints from the scene.
        state.joint_state = joint_state
        return state

    @staticmethod
    def trajectory_final_positions(trajectory) -> np.ndarray:
        joint_trajectory = trajectory.joint_trajectory
        if not joint_trajectory.points:
            raise RuntimeError("MoveIt returned an empty joint trajectory")
        final_by_name = dict(
            zip(
                joint_trajectory.joint_names,
                joint_trajectory.points[-1].positions,
            )
        )
        missing = [name for name in _ARM_JOINT_NAMES if name not in final_by_name]
        if missing:
            raise RuntimeError(
                f"MoveIt trajectory missing joints: {','.join(missing)}"
            )
        return np.array(
            [final_by_name[name] for name in _ARM_JOINT_NAMES],
            dtype=np.float64,
        )

    def reverse_trajectory(
        self,
        trajectory,
        *,
        start_positions: np.ndarray,
        target_positions: np.ndarray,
        max_joint_velocity_rad_s: float,
    ):
        start = np.asarray(start_positions, dtype=np.float64).reshape(-1)
        target = np.asarray(target_positions, dtype=np.float64).reshape(-1)
        if (
            start.size != len(_ARM_JOINT_NAMES)
            or target.size != len(_ARM_JOINT_NAMES)
            or not np.all(np.isfinite(start))
            or not np.all(np.isfinite(target))
        ):
            raise ValueError(
                "reversed trajectory requires six finite start and target joints"
            )
        reversed_trajectory = copy.deepcopy(trajectory)
        joint_trajectory = reversed_trajectory.joint_trajectory
        if not joint_trajectory.points:
            raise RuntimeError("cannot reverse an empty trajectory")
        joint_names = tuple(joint_trajectory.joint_names)
        missing = [name for name in _ARM_JOINT_NAMES if name not in joint_names]
        if missing:
            raise RuntimeError(
                f"MoveIt trajectory missing joints: {','.join(missing)}"
            )

        points = list(reversed(joint_trajectory.points))
        target_by_name = dict(zip(_ARM_JOINT_NAMES, target))
        target_in_trajectory_order = [
            float(target_by_name[name]) for name in joint_names
        ]
        final_positions = np.asarray(points[-1].positions, dtype=np.float64)
        if final_positions.shape != (len(joint_names),) or not np.all(
            np.isfinite(final_positions)
        ):
            raise RuntimeError("MoveIt trajectory point has invalid joint positions")
        if np.max(np.abs(final_positions - target_in_trajectory_order)) > 1e-9:
            target_point = copy.deepcopy(points[-1])
            target_point.positions = target_in_trajectory_order
            points.append(target_point)
        else:
            points[-1].positions = target_in_trajectory_order

        for point in points:
            if hasattr(point, "velocities"):
                point.velocities = []
            if hasattr(point, "accelerations"):
                point.accelerations = []
            if hasattr(point, "effort"):
                point.effort = []
        joint_trajectory.points = points
        self.time_parameterize_trajectory(
            reversed_trajectory,
            start_positions=start,
            max_joint_velocity_rad_s=max_joint_velocity_rad_s,
        )
        reversed_final = self.trajectory_final_positions(reversed_trajectory)
        if np.max(np.abs(reversed_final - target)) > 1e-9:
            raise RuntimeError("reversed trajectory missed its target")
        return reversed_trajectory

    def time_parameterize_trajectory(
        self,
        trajectory,
        *,
        start_positions: np.ndarray,
        max_joint_velocity_rad_s: float,
    ) -> None:
        max_velocity = float(max_joint_velocity_rad_s)
        if not math.isfinite(max_velocity) or max_velocity <= 0.0:
            raise ValueError("MoveIt trajectory velocity must be positive")
        joint_trajectory = trajectory.joint_trajectory
        start = np.asarray(start_positions, dtype=np.float64).reshape(-1)
        if start.size != len(_ARM_JOINT_NAMES):
            raise ValueError("MoveIt start state must contain six joints")
        start_by_name = dict(zip(_ARM_JOINT_NAMES, start))
        previous = np.array(
            [start_by_name[name] for name in joint_trajectory.joint_names],
            dtype=np.float64,
        )
        positions_by_time = [previous.copy()]
        segment_durations = []
        elapsed = 0.0
        for point in joint_trajectory.points:
            positions = np.asarray(point.positions, dtype=np.float64)
            if positions.shape != previous.shape or not np.all(np.isfinite(positions)):
                raise RuntimeError(
                    "MoveIt trajectory point has invalid joint positions"
                )
            step_duration = max(
                0.02,
                float(np.max(np.abs(positions - previous))) / max_velocity,
            )
            segment_durations.append(step_duration)
            elapsed += step_duration
            seconds = int(elapsed)
            nanoseconds = int(round((elapsed - seconds) * 1_000_000_000))
            if nanoseconds >= 1_000_000_000:
                seconds += 1
                nanoseconds -= 1_000_000_000
            duration = self._Duration()
            duration.sec = seconds
            duration.nanosec = nanoseconds
            point.time_from_start = duration
            positions_by_time.append(positions.copy())
            previous = positions

        if not joint_trajectory.points:
            return

        positions_array = np.stack(positions_by_time)
        durations = np.asarray(segment_durations, dtype=np.float64)
        secants = np.diff(positions_array, axis=0) / durations[:, None]
        waypoint_velocities = np.zeros_like(positions_array)

        # Monotone cubic slopes keep velocity continuous through waypoints while
        # avoiding overshoot. A direction change intentionally gets zero speed;
        # ordinary points on the same path no longer force stop-and-go motion.
        for index in range(1, len(positions_array) - 1):
            before = secants[index - 1]
            after = secants[index]
            same_direction = before * after > 0.0
            before_duration = durations[index - 1]
            after_duration = durations[index]
            weight_before = 2.0 * after_duration + before_duration
            weight_after = after_duration + 2.0 * before_duration
            denominator = np.ones_like(before)
            denominator[same_direction] = (
                weight_before / before[same_direction]
                + weight_after / after[same_direction]
            )
            waypoint_velocities[index, same_direction] = (
                weight_before + weight_after
            ) / denominator[same_direction]

        waypoint_velocities = np.clip(
            waypoint_velocities,
            -max_velocity,
            max_velocity,
        )
        for index, point in enumerate(joint_trajectory.points, start=1):
            point.velocities = [
                float(value) for value in waypoint_velocities[index]
            ]
            if hasattr(point, "accelerations"):
                point.accelerations = []

    @staticmethod
    def trajectory_duration_s(trajectory) -> float:
        points = trajectory.joint_trajectory.points
        if not points:
            return 0.0
        duration = points[-1].time_from_start
        return float(duration.sec) + float(duration.nanosec) * 1e-9
