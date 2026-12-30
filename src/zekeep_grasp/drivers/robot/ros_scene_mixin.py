"""MoveIt planning-scene collision object management mixin."""
from __future__ import annotations

import math


class _RosPlanningSceneMixin:
    """Worktable, attached payload, world collision box, and ACM updates."""

    def apply_worktable_top(
        self,
        table_z_m: float,
        *,
        width_m: float,
        length_m: float,
        mount_inset_m: float,
        thickness_m: float,
    ) -> None:
        table_z = float(table_z_m)
        width = float(width_m)
        length = float(length_m)
        mount_inset = float(mount_inset_m)
        thickness = float(thickness_m)
        if not math.isfinite(table_z):
            raise ValueError("MoveIt worktable Z must be finite")
        if (
            not math.isfinite(width)
            or width <= 0.0
            or not math.isfinite(length)
            or length <= 0.0
            or not math.isfinite(mount_inset)
            or mount_inset < 0.0
            or mount_inset >= width / 2.0
            or not math.isfinite(thickness)
            or thickness <= 0.0
        ):
            raise ValueError("MoveIt worktable geometry is invalid")

        table = self._CollisionObject()
        table.header.frame_id = "base_link"
        table.id = "fixed_worktable"
        table.operation = self._CollisionObject.ADD

        box = self._SolidPrimitive()
        box.type = self._SolidPrimitive.BOX
        box.dimensions = [width, length, thickness]

        pose = self._Pose()
        pose.position.x = width / 2.0 - mount_inset
        pose.position.y = 0.0
        pose.position.z = table_z - thickness / 2.0
        pose.orientation.w = 1.0
        table.primitives = [box]
        table.primitive_poses = [pose]

        scene = self._PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [table]
        request = self._ApplyPlanningScene.Request()
        request.scene = scene
        response = self._wait_future(
            self._planning_scene_client.call_async(request),
            self._timeout_s,
        )
        if response is None or not bool(response.success):
            raise RuntimeError("MoveIt rejected measured worktable update")

    def _apply_planning_scene_diff(self, scene) -> None:
        scene.is_diff = True
        request = self._ApplyPlanningScene.Request()
        request.scene = scene
        response = self._wait_future(
            self._planning_scene_client.call_async(request),
            self._timeout_s,
        )
        if response is None or not bool(response.success):
            raise RuntimeError("MoveIt rejected planning-scene update")

    def apply_attached_collision_box(
        self,
        object_id: str,
        *,
        link_name: str,
        dimensions_m: tuple[float, float, float] | list[float],
        touch_links: tuple[str, ...] = (),
    ) -> None:
        """Attach a padded box to the TCP for subsequent MoveIt planning."""
        dimensions = [float(value) for value in dimensions_m]
        if len(dimensions) != 3 or not all(
            math.isfinite(value) and value > 0.0 for value in dimensions
        ):
            raise ValueError("attached collision box dimensions are invalid")
        attached = self._AttachedCollisionObject()
        attached.link_name = str(link_name)
        attached.touch_links = list(touch_links)
        obj = self._CollisionObject()
        obj.id = str(object_id)
        obj.header.frame_id = str(link_name)
        obj.operation = self._CollisionObject.ADD
        primitive = self._SolidPrimitive()
        primitive.type = self._SolidPrimitive.BOX
        primitive.dimensions = dimensions
        pose = self._Pose()
        pose.orientation.w = 1.0
        obj.primitives = [primitive]
        obj.primitive_poses = [pose]
        attached.object = obj
        scene = self._PlanningScene()
        scene.robot_state = self._RobotState()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        self._apply_planning_scene_diff(scene)

    def set_payload_table_contact(self, object_id: str, allowed: bool) -> None:
        """Allow the picked object's initial table contact, preserving other pairs."""
        from moveit_msgs.msg import AllowedCollisionEntry, PlanningSceneComponents

        if not self._get_planning_scene_client.wait_for_service(
            timeout_sec=self._timeout_s
        ):
            raise RuntimeError("MoveIt get_planning_scene unavailable")
        request = self._GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        )
        response = self._wait_future(
            self._get_planning_scene_client.call_async(request),
            self._timeout_s,
        )
        if response is None:
            raise RuntimeError("no collision matrix received")
        matrix = response.scene.allowed_collision_matrix
        for name in (str(object_id), "fixed_worktable"):
            if name not in matrix.entry_names:
                matrix.entry_names.append(name)
                for row in matrix.entry_values:
                    row.enabled.append(False)
                matrix.entry_values.append(
                    AllowedCollisionEntry(enabled=[False] * len(matrix.entry_names))
                )
        object_index = matrix.entry_names.index(str(object_id))
        table_index = matrix.entry_names.index("fixed_worktable")
        matrix.entry_values[object_index].enabled[table_index] = bool(allowed)
        matrix.entry_values[table_index].enabled[object_index] = bool(allowed)
        scene = self._PlanningScene()
        scene.allowed_collision_matrix = matrix
        scene.robot_state.is_diff = True
        self._apply_planning_scene_diff(scene)

    def remove_attached_collision_box(self, object_id: str, *, link_name: str) -> None:
        attached = self._AttachedCollisionObject()
        attached.link_name = str(link_name)
        obj = self._CollisionObject()
        obj.id = str(object_id)
        obj.operation = getattr(self._CollisionObject, "REMOVE", 1)
        attached.object = obj
        scene = self._PlanningScene()
        scene.robot_state = self._RobotState()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        # MoveIt detaches an AttachedCollisionObject(REMOVE) into the world scene;
        # follow with a second diff to delete the detached world collision object.
        self._apply_planning_scene_diff(scene)
        self.remove_world_collision_object(object_id)

    def apply_world_collision_box(
        self,
        object_id: str,
        *,
        center_xyz_m: tuple[float, float, float] | list[float],
        dimensions_m: tuple[float, float, float] | list[float],
    ) -> None:
        center = [float(value) for value in center_xyz_m]
        dimensions = [float(value) for value in dimensions_m]
        if len(center) != 3 or len(dimensions) != 3:
            raise ValueError("world collision box requires xyz and dimensions")
        if not all(math.isfinite(value) for value in center) or not all(
            math.isfinite(value) and value > 0.0 for value in dimensions
        ):
            raise ValueError("world collision box values are invalid")
        obj = self._CollisionObject()
        obj.header.frame_id = "base_link"
        obj.id = str(object_id)
        obj.operation = self._CollisionObject.ADD
        primitive = self._SolidPrimitive()
        primitive.type = self._SolidPrimitive.BOX
        primitive.dimensions = dimensions
        pose = self._Pose()
        pose.position.x, pose.position.y, pose.position.z = center
        pose.orientation.w = 1.0
        obj.primitives = [primitive]
        obj.primitive_poses = [pose]
        scene = self._PlanningScene()
        scene.world.collision_objects = [obj]
        self._apply_planning_scene_diff(scene)

    def remove_world_collision_object(self, object_id: str) -> None:
        obj = self._CollisionObject()
        obj.header.frame_id = "base_link"
        obj.id = str(object_id)
        obj.operation = getattr(self._CollisionObject, "REMOVE", 1)
        scene = self._PlanningScene()
        scene.world.collision_objects = [obj]
        self._apply_planning_scene_diff(scene)
