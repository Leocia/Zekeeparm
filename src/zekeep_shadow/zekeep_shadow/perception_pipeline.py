"""Reuse the validated CLI perception route; this module never connects motors."""
from __future__ import annotations

import importlib.util
from itertools import product
from pathlib import Path
import threading
import time
from types import SimpleNamespace

import cv2
import numpy as np


def _target_sample_mask(image_shape: tuple[int, int], detection) -> np.ndarray:
    """Lightweight equivalent of graspnet_utils.build_target_sample_mask(margin=0, expand=1)."""
    h, w = image_shape
    if detection.mask is not None:
        mask = np.asarray(detection.mask, dtype=np.uint8)
        if mask.shape != (h, w):
            mask = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST)
        mask = (mask > 0).astype(np.uint8)
        if np.any(mask):
            return mask
    x1, y1, x2, y2 = [int(round(v)) for v in detection.bbox_xyxy]
    x1, x2 = int(np.clip(x1, 0, max(0, w - 1))), int(np.clip(x2, 0, max(0, w - 1)))
    y1, y2 = int(np.clip(y1, 0, max(0, h - 1))), int(np.clip(y2, 0, max(0, h - 1)))
    mask = np.zeros((h, w), dtype=np.uint8)
    if x2 >= x1 and y2 >= y1:
        mask[y1 : y2 + 1, x1 : x2 + 1] = 1
    return mask


def draw_detections_overlay(frame, detections, selected=None, target_class=None):
    """Pure-OpenCV detection overlay without importing Open3D/GraspNet."""
    display = frame.copy()
    selected_key = (selected.result_index, selected.detection_index) if selected is not None else None
    for target in detections:
        is_selected = selected_key == (target.result_index, target.detection_index)
        color = (0, 255, 80) if is_selected else (0, 185, 255)
        thickness = 3 if is_selected else 2
        x1, y1, x2, y2 = target.bbox_xyxy
        cv2.rectangle(display, (x1, y1), (x2, y2), color, thickness)
        label = f"{target.class_name} {target.conf:.2f}"
        if target_class and is_selected:
            label = f"TARGET {label}"
        label_size, _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
        bg_y1 = max(0, y1 - label_size[1] - 8)
        cv2.rectangle(display, (x1, bg_y1), (x1 + label_size[0] + 8, y1), (0, 0, 0), -1)
        cv2.putText(display, label, (x1 + 4, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)
    return display


class PerceptionPipeline:
    """Fast-start perception pipeline.

    Loads YOLO synchronously so RGB-D detections begin publishing immediately,
    while deferring heavy grasp-planning components (Open3D, GraspNet,
    Pinocchio URDF collision model) to a background thread.
    """

    def __init__(self, root, cfg, *, preload_planner: bool = True, warmup_yolo: bool = True):
        t0 = time.monotonic()
        self.root, self.cfg = Path(root), cfg
        self.lock = threading.Lock()

        from utils.cube_perception import assess_cube_geometry, clean_target_mask
        from utils.shape_orientation import masked_depth_points_base
        from utils.yolo_utils import detect_objects, load_yolo

        self._detect_objects = detect_objects
        self._masked_depth_points_base = masked_depth_points_base
        self._assess_cube_geometry = assess_cube_geometry
        self._clean_target_mask = clean_target_mask
        self.yolo, self.yolo_opts = load_yolo(cfg, project_root=self.root)
        t_yolo = time.monotonic() - t0

        t_warm = 0.0
        if warmup_yolo and self.yolo is not None:
            cam_cfg = cfg.get('camera') or {}
            w = int(cam_cfg.get('color_width', 1280))
            h = int(cam_cfg.get('color_height', 800))
            t_w0 = time.monotonic()
            self.detect(np.zeros((h, w, 3), dtype=np.uint8))
            t_warm = time.monotonic() - t_w0

        self.route = None
        self.net = None
        self.kinematics = None
        self.collision_model = None
        self._planner_lock = threading.Lock()
        self._planner_ready = threading.Event()
        self._planner_error: Exception | None = None
        self._planner_started = False
        self.startup_timings = {'yolo_s': t_yolo, 'warmup_s': t_warm}

        if preload_planner:
            self._start_planner_loader()

    def _start_planner_loader(self) -> None:
        with self._planner_lock:
            if self._planner_started:
                return
            self._planner_started = True
        thread = threading.Thread(target=self._load_planner_components, name='grasp-planner-loader', daemon=True)
        thread.start()

    def _load_planner_components(self) -> None:
        t0 = time.monotonic()
        try:
            spec = importlib.util.spec_from_file_location(
                'zekeep_grasp_pipeline', self.root / 'scripts/main.py')
            route = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(route)
            gp = self.cfg.get('graspnet') or {}
            checkpoint = route.resolve_checkpoint_path(
                str(gp.get('checkpoint', 'checkpoint-rs.tar')), project_root=self.root)
            net = route.build_net(checkpoint, num_view=int(gp.get('num_view', 300)))
            from drivers.robot.official_sdk_robot import OfficialKinematics
            sdk_urdf = Path(self.cfg['official_sdk']['urdf'])
            kinematics = OfficialKinematics(
                sdk_urdf if sdk_urdf.is_absolute() else self.root / sdk_urdf,
                multistart_retries=int(self.cfg.get('grasp_pipeline', {}).get('ik', {}).get('multistart_retries', 0)))
            col_urdf = Path(self.cfg['robot']['urdf_path'])
            collision_model = None
            if self.cfg.get('safety', {}).get('table_collision_enabled', True):
                collision_model = route.UrdfGripperCollisionModel(
                    col_urdf if col_urdf.is_absolute() else (self.root / col_urdf).resolve(),
                    open_width_m=float(self.cfg['robot'].get('gripper_max_width_m', 0.062)), end_frame='grasp_tcp')
            self.route = route
            self.net = net
            self.kinematics = kinematics
            self.collision_model = collision_model
            self.startup_timings['planner_bg_s'] = time.monotonic() - t0
            print(f"[PerceptionPipeline] Grasp planner ready in {self.startup_timings['planner_bg_s']:.2f}s (background)", flush=True)
        except Exception as exc:
            self._planner_error = exc
            print(f"[PerceptionPipeline] Grasp planner background load failed: {exc}", flush=True)
        finally:
            self._planner_ready.set()

    def _ensure_planner_ready(self) -> None:
        if not self._planner_ready.is_set():
            self._start_planner_loader()
            self._planner_ready.wait()
        if self._planner_error is not None:
            raise RuntimeError(f'YOLO/GraspNet planner unavailable: {self._planner_error}') from self._planner_error

    @staticmethod
    def draw_detections_overlay(frame, detections, selected=None, target_class=None):
        return draw_detections_overlay(frame, detections, selected, target_class)

    def detect(self, color):
        with self.lock:
            return self._detect_objects(self.yolo, color, self.yolo_opts)[1]

    def measure_position(self, detection, depth, K, camera_to_base):
        measured = self.measure_object(detection, depth, K, camera_to_base)
        return np.asarray(measured['position']) if measured is not None else None

    def measure_object(self, detection, depth, K, camera_to_base):
        mask = _target_sample_mask(depth.shape, detection)
        safety = self.cfg.get('safety') or {}
        depth_tol_mm = float(safety.get('target_depth_tolerance_m', 0.040)) * 1000.0
        cleaned = self._clean_target_mask(
            mask,
            depth,
            bbox_xyxy=detection.bbox_xyxy,
            depth_tolerance_mm=depth_tol_mm,
        )
        if np.any(cleaned):
            eroded = cv2.erode(cleaned, np.ones((3, 3), np.uint8), iterations=1)
            mask = eroded if int(np.count_nonzero(eroded)) >= 20 else cleaned
        settings = self.cfg.get('graspnet') or {}
        points = self._masked_depth_points_base(depth, mask, K, camera_to_base,
            min_depth_m=float(settings.get('min_depth', 0.05)),
            max_depth_m=float(settings.get('max_depth', 1.0)))
        table_z = float(safety.get('table_z_m', 0.0))
        above_table = points[points[:, 2] > table_z + 0.004] if len(points) else points
        if len(above_table) >= 20:
            points = above_table
        geometry = self._assess_cube_geometry(points,
            table_z_m=table_z, enforce_size_bounds=False)
        if not geometry.valid:
            return None
        rectangle = cv2.minAreaRect(np.asarray(points[:, :2], dtype=np.float32))
        yaw = np.deg2rad(rectangle[2] + (90 if rectangle[1][0] < rectangle[1][1] else 0))
        return dict(position=geometry.center_base.tolist(), geometry=dict(
            size_m=[geometry.length_m, geometry.width_m, geometry.height_m],
            yaw_rad=float(yaw), top_z_m=table_z + geometry.height_m))

    def plan(self, capture, detection):
        self._ensure_planner_ready()
        cfg, route = self.cfg, self.route
        q = np.asarray(capture['joints'], dtype=float)
        transform = capture['camera_to_base']
        # The selected capture bypasses YOLO; GraspNet must not block live detection.
        result = route.infer_configured_frame(
            self.net, capture['color'], capture['depth'], capture['K'], cfg,
            None, None, detection.class_name, detection)
        min_z, pre, retreat, insertion, _, _ = route._simple_cfg(cfg)
        if result.best is None:
            raise RuntimeError('GraspNet: ' + result.status)
        if not route._anchor_grasps_to_measured_center(
                result, capture['depth'], capture['K'], transform, cfg, min_z=min_z):
            raise RuntimeError('no reliable measured grasp center')
        # Only FK/IK are reused from the SDK route. No OfficialSdkRobot exists here.
        robot = SimpleNamespace(kinematics=self.kinematics, current_joints=lambda: q.copy())
        candidate = route._choose_candidate(
            result, robot, transform, min_z=min_z, pre_offset=pre, retreat_offset=retreat,
            insertion_depth=insertion, config=cfg, collision_model=self.collision_model)
        if candidate is None:
            raise RuntimeError('no candidate passed the original pose, IK and collision filters')
        _, poses, solutions = candidate
        reference = self.kinematics.fk(q)
        end = self.kinematics.fk_frame(q, cfg['robot']['end_effector_frame'])
        grasp_frame = self.kinematics.fk_frame(q, cfg['robot']['grasp_reference_frame'])
        official_to_end = np.linalg.inv(reference) @ end
        end_poses = [route.pose6d_to_mat4(*pose) @ official_to_end for pose in poses]
        # Bound the visible target plus its table-to-top volume in the actual tool frame.
        points = result.target_points_base
        low, high = np.quantile(points, [0.01, 0.99], axis=0)
        low[2] = float(cfg['safety']['table_z_m'])
        high[2] = low[2] + result.geometry.height_m
        corners = np.array(list(product(*zip(low, high))))
        grasp_pose = end_poses[1] @ np.linalg.inv(end) @ grasp_frame
        local = route.transform_points(corners, np.linalg.inv(grasp_pose))
        padding = float(cfg.get('place', {}).get('object_padding_m', 0.005))
        if not np.isfinite(padding) or padding < 0:
            raise ValueError('invalid payload collision padding')
        dimensions = 2 * np.max(np.abs(local), axis=0) + 2 * padding
        if not np.all(np.isfinite(dimensions)) or np.any(dimensions <= 0):
            raise RuntimeError('invalid measured payload geometry')
        return dict(version=1, backend='yolo-graspnet', joints=q.tolist(),
                    end_frame=cfg['robot']['end_effector_frame'],
                    end_poses=[pose.tolist() for pose in end_poses],
                    joint_solutions=[np.asarray(item).tolist() for item in solutions[-3:]],
                    object_size_m=[result.geometry.length_m, result.geometry.width_m, result.geometry.height_m],
                    payload_size_m=dimensions.tolist())
