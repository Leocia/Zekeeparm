"""Read-only RGB-D publisher for the web console; never opens a motor port."""
from __future__ import annotations

import json
import ctypes
from pathlib import Path
import sys
import threading
import time
import uuid
from types import SimpleNamespace

# Select the visual environment's C++ ABI before ROS/OpenCV load a system copy.
runtime_library = Path(sys.prefix) / 'lib/libstdc++.so.6'
if runtime_library.is_file():
    ctypes.CDLL(str(runtime_library), mode=ctypes.RTLD_GLOBAL)

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from zekeep_msgs.srv import WebTeachCommand

from .tracking import detect_red_blocks, estimate_camera_point

def _default_perception_root():
    """Locate src/zekeep_grasp (drivers/utils live there, not in install).

    Order: $ZKEEP_WS/src/zekeep_grasp, then walk up from this file looking
    for a workspace containing src/zekeep_grasp/drivers (source-tree run).
    """
    import os
    ws = os.environ.get("ZKEEP_WS")
    if ws:
        return str(Path(ws).expanduser() / "src" / "zekeep_grasp")
    for parent in Path(__file__).resolve().parents:
        cand = parent / "src" / "zekeep_grasp"
        if (cand / "drivers").is_dir():
            return str(cand)
        cand = parent / "zekeep_grasp"
        if (cand / "drivers").is_dir():
            return str(cand)
    return str(Path(__file__).resolve().parents[2] / "zekeep_grasp")


def _resolve_perception_root(value):
    root = Path(value).expanduser().resolve()
    if not (root / "drivers").is_dir():
        raise RuntimeError(
            f"perception_root {root} has no drivers/; set ZKEEP_WS to the "
            "workspace root or pass perception_root:=<ws>/src/zekeep_grasp")
    return root



def _validate_live_camera_intrinsics(camera_matrix, dist_coeffs, resolution):
    """Validate runtime K/D directly from the camera driver without an intrinsics file."""
    K = np.asarray(camera_matrix, dtype=np.float64)
    D = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    width, height = int(resolution[0]), int(resolution[1])
    if K.shape != (3, 3) or not np.all(np.isfinite(K)):
        raise ValueError('runtime camera matrix must be a finite 3x3 matrix')
    if K[0, 0] <= 0.0 or K[1, 1] <= 0.0:
        raise ValueError('runtime camera focal length must be positive')
    if width <= 0 or height <= 0 or not (
        0.3 * width <= K[0, 2] <= 0.7 * width
        and 0.3 * height <= K[1, 2] <= 0.7 * height
    ):
        raise ValueError(
            f'runtime camera principal point ({K[0, 2]:.1f}, {K[1, 2]:.1f}) '
            f'does not match frame {width}x{height}'
        )
    if D.size == 0 or not np.all(np.isfinite(D)):
        raise ValueError('runtime camera distortion must be finite and non-empty')


class WebVision(Node):
    def __init__(self):
        super().__init__('zekeep_web_vision')
        self.declare_parameter('perception_root', _default_perception_root())
        self.declare_parameter('config', 'config/default.yaml')
        self.declare_parameter('namespace', 'zekeep')
        self.declare_parameter('grasp_backend', 'fixed')
        self.root = _resolve_perception_root(self.get_parameter('perception_root').value)
        sys.path.insert(0, str(self.root))
        from drivers.camera import make_camera
        from utils.camera_utils import load_config
        from drivers.robot.ros_robot_client import JointStateCache
        config = Path(self.get_parameter('config').value)
        self.cfg = load_config(config if config.is_absolute() else self.root / config)
        self.namespace = str(self.get_parameter('namespace').value).strip('/')
        self.cache = JointStateCache()
        self.create_subscription(JointState, f'/{self.namespace}/joint_states', self.joints, qos_profile_sensor_data)
        self.images = self.create_publisher(Image, f'/{self.namespace}/web/camera/image_raw', 1)
        self.detections = self.create_publisher(String, f'/{self.namespace}/web/vision/detections', 1)
        self.backend = str(self.get_parameter('grasp_backend').value)
        if self.backend not in ('fixed', 'yolo-graspnet'):
            raise ValueError('unknown grasp backend')
        t_init = time.monotonic()
        self.captures = {}
        self.capture_lock = threading.Lock()
        self.plan_lock = threading.Lock()
        self.pipeline = None
        self.perception_error = ''
        self._hand_eye_cache = None

        # Open camera in parallel with YOLO pipeline initialization.
        self.camera = make_camera(self.cfg)
        camera_error: list[Exception] = []
        camera_elapsed: list[float] = [0.0]

        def _open_camera():
            t_cam = time.monotonic()
            try:
                self.camera.open()
                self.camera.warm_up(10)
            except Exception as exc:
                camera_error.append(exc)
            finally:
                camera_elapsed[0] = time.monotonic() - t_cam

        camera_thread = threading.Thread(target=_open_camera, name='camera-open', daemon=True)
        camera_thread.start()

        if self.backend == 'yolo-graspnet':
            self.detections.publish(String(data=json.dumps(dict(version=1, detections=[],
                calibration_status='LOADING_YOLO_GRASPNET', backend=self.backend))))
            try:
                from .perception_pipeline import PerceptionPipeline
                self.pipeline = PerceptionPipeline(self.root, self.cfg)
            except Exception as exc:
                self.perception_error = 'YOLO/GraspNet unavailable: ' + str(exc)
                self.get_logger().error(self.perception_error)
            self.create_service(WebTeachCommand, f'/{self.namespace}/web/vision/plan', self.plan,
                                callback_group=ReentrantCallbackGroup())
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        camera_thread.join()
        if camera_error:
            raise camera_error[0]
        self.sequence = 0
        timings = getattr(self.pipeline, 'startup_timings', {})
        self.get_logger().info(
            f"web_vision ready in {time.monotonic() - t_init:.2f}s "
            f"(camera={camera_elapsed[0]:.2f}s, yolo={timings.get('yolo_s', 0.0):.2f}s, "
            f"warmup={timings.get('warmup_s', 0.0):.2f}s)"
        )

    def plan(self, request, response):
        if not self.plan_lock.acquire(blocking=False):
            response.message = 'perception planning already in progress'
            return response
        try:
            if request.command != 'plan' or self.pipeline is None:
                raise RuntimeError(self.perception_error or 'invalid perception command')
            with self.capture_lock:
                captured_at, capture, detection = self.captures[request.name]
            if time.monotonic() - captured_at > 1.0:
                raise RuntimeError('RGB-D target snapshot is stale')
            sample = self.cache.latest(max_age_s=0.5)
            if np.max(np.abs(sample.positions - capture['joints'])) > 0.003 or np.max(np.abs(sample.velocities)) > 0.02:
                raise RuntimeError('robot moved since the selected RGB-D capture')
            plan = self.pipeline.plan(capture, detection)
            plan.update(detection_id=request.name, calibration_identity=capture['calibration_identity'])
            response.status_json = json.dumps(plan, allow_nan=False)
            response.success, response.message = True, 'original perception filters passed'
        except Exception as exc:
            response.message = str(exc)
        finally:
            self.plan_lock.release()
        return response

    def joints(self, msg):
        self.cache.update(msg.name, msg.position, msg.velocity, received_monotonic=time.monotonic())

    def _cached_hand_eye(self, reference):
        from utils.camera_utils import load_hand_eye
        hand_eye_path = self.root / 'config/calibration' / str(self.cfg['camera']['type']).lower() / 'hand_eye.npz'
        mtime_ns = hand_eye_path.stat().st_mtime_ns if hand_eye_path.is_file() else None
        if self._hand_eye_cache is None or self._hand_eye_cache[0] != (mtime_ns, reference):
            hand_eye, mode = load_hand_eye(self.root, self.cfg['camera']['type'], expected_reference_frame=reference)
            self._hand_eye_cache = ((mtime_ns, reference), hand_eye, mode)
        return self._hand_eye_cache[1:]

    def camera_transform(self, stamp):
        from utils.camera_utils import compose_cam_to_base_transform
        from utils.transforms import quat_to_mat4
        self.calibration_identity = "none"
        reference = self.cfg['robot']['end_effector_frame']
        hand_eye, mode = self._cached_hand_eye(reference)
        if hand_eye is None or mode != 'eye_in_hand':
            raise RuntimeError('valid eye-in-hand calibration is required')
        tf = self.tf_buffer.lookup_transform('base_link', reference, rclpy.time.Time.from_msg(stamp), timeout=Duration(seconds=0.2)).transform
        p, q = tf.translation, tf.rotation
        return compose_cam_to_base_transform(quat_to_mat4(p.x, p.y, p.z, q.x, q.y, q.z, q.w), hand_eye, self.cfg)

    def frame(self):
        started = time.monotonic()
        before = None
        try:
            before = self.cache.latest(max_age_s=0.5)
        except RuntimeError:
            pass  # Preview remains available without robot feedback.
        color, depth = self.camera.get_frame()
        capture_done = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        if color is None or depth is None:
            raise RuntimeError('no aligned RGB-D frame')
        display = color.copy()
        if self.backend == 'yolo-graspnet':
            detections = self.pipeline.detect(color) if self.pipeline is not None else []
            if self.pipeline is not None:
                display = self.pipeline.draw_detections_overlay(color, detections, None, None)
            raw = [SimpleNamespace(mask=item.mask, bbox=item.bbox_xyxy, confidence=item.conf,
                                   class_name=item.class_name, detection=item) for item in detections]
        else:
            raw = detect_red_blocks(color)
        status = 'PREVIEW_ONLY'
        targets = []
        try:
            if self.perception_error:
                raise RuntimeError(self.perception_error)
            _validate_live_camera_intrinsics(
                self.camera.K,
                self.camera.D,
                (color.shape[1], color.shape[0]),
            )
            if before is None:
                raise RuntimeError('capture requires stationary, fresh joint feedback')
            transform = self.camera_transform(stamp)
            after = self.cache.latest(max_age_s=0.5)
            if capture_done - started > 0.25 or np.max(np.abs(before.positions-after.positions)) > 0.003 or max(np.max(np.abs(before.velocities)), np.max(np.abs(after.velocities))) > 0.02:
                raise RuntimeError('capture requires stationary, fresh joint feedback')
            status = 'CALIBRATED_STATIONARY'
            workspace = (self.cfg.get('robot') or {}).get('workspace') or (self.cfg.get('official_sdk') or {}).get('workspace') or {}
            x_bounds = workspace.get('x')
            y_bounds = workspace.get('y')
            z_bounds = workspace.get('z')
            capture = dict(color=color.copy(), depth=depth.copy(), K=self.camera.K.copy(),
                           camera_to_base=transform.copy(), joints=after.positions.copy(),
                           calibration_identity=self.calibration_identity)
            for item in raw:
                if len(targets) >= 10:
                    break
                if self.backend == 'yolo-graspnet':
                    measured = self.pipeline.measure_object(item.detection, depth, self.camera.K, transform)
                    if measured is None:
                        continue
                    base = np.asarray(measured['position'])
                else:
                    camera_point = estimate_camera_point(item, depth, self.camera.K)
                    if camera_point is None:
                        continue
                    K = self.camera.K
                    uv = np.array([[[camera_point[0] / camera_point[2] * K[0,0] + K[0,2], camera_point[1] / camera_point[2] * K[1,1] + K[1,2]]]])
                    normalized = cv2.undistortPoints(uv, K, self.camera.D).reshape(2)
                    camera_point[:2] = normalized * camera_point[2]
                    base = transform[:3, :3] @ camera_point + transform[:3, 3]
                if x_bounds and not (float(x_bounds[0]) - 0.03 <= float(base[0]) <= float(x_bounds[1]) + 0.03):
                    continue
                if y_bounds and not (float(y_bounds[0]) - 0.03 <= float(base[1]) <= float(y_bounds[1]) + 0.03):
                    continue
                if z_bounds and not (-0.02 <= float(base[2]) <= float(z_bounds[1]) + 0.05):
                    continue
                target = dict(id=uuid.uuid4().hex, color=getattr(item, 'class_name', 'red'),
                              position=base.tolist(), confidence=item.confidence, bbox=list(item.bbox))
                if self.backend == 'yolo-graspnet':
                    target.update(backend=self.backend, class_name=item.class_name,
                                  position_reference='measured_object_center', geometry=measured['geometry'])
                    with self.capture_lock:
                        self.captures[target['id']] = (capture_done, capture, item.detection)
                targets.append(target)
        except Exception as exc:
            status = 'PREVIEW_ONLY: ' + str(exc)
        for item in raw:
            if self.backend == 'fixed':
                x1,y1,x2,y2 = item.bbox
                cv2.rectangle(display, (x1,y1), (x2,y2), (0,180,255), 2)
        with self.capture_lock:
            self.captures = {key: value for key, value in self.captures.items() if time.monotonic()-value[0] <= 1.0}
        scale = min(1.0, 640 / display.shape[1])
        display = cv2.resize(display, (int(display.shape[1]*scale), int(display.shape[0]*scale)))
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera_color_optical_frame'
        msg.height, msg.width = display.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = display.tobytes()
        self.images.publish(msg)
        self.sequence += 1
        body = dict(version=1, sequence=self.sequence, frame_id='base_link', stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec),
                    calibration_status=status, calibration_identity=getattr(self, 'calibration_identity', None), source='hardware-rgbd', capture_timing='receipt-stationary', detections=targets, backend=self.backend)
        self.detections.publish(String(data=json.dumps(body, allow_nan=False)))

    def close(self):
        self.camera.close()
        self.tf_listener.unregister()


def main(args=None):
    rclpy.init(args=args)
    node = WebVision()
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    import threading
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        while rclpy.ok():
            try:
                node.frame()
            except Exception as exc:
                node.detections.publish(String(data=json.dumps(dict(version=1, detections=[], calibration_status='NO_FRAME: ' + str(exc)))))
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        executor.shutdown()
        thread.join(timeout=2)
        node.destroy_node()
        rclpy.try_shutdown()
