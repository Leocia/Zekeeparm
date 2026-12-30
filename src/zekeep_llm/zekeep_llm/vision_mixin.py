"""Vision subprocess lifecycle and detection observation mixin for RobotTools."""
from __future__ import annotations

import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import PackageNotFoundError, get_package_prefix

from .detection_history import WINDOW_S, recent_observations


class _VisionMixin:
    """Manages on-demand camera/YOLO startup and stationary detection observations."""

    def _on_detections(self, message) -> None:
        try:
            body = json.loads(message.data)
            if not isinstance(body, dict):
                return
            self._detections = body
            self._detection_received = time.monotonic()
            if body.get("calibration_status") != "CALIBRATED_STATIONARY":
                self._detection_history.clear()
            elif isinstance(body.get("detections"), list):
                self._detection_history.append(body)
        except (ValueError, TypeError):
            pass

    def prewarm_vision(self) -> None:
        """Best-effort non-blocking vision startup so first detect_blocks is fast."""
        try:
            self._start_vision()
        except Exception as exc:
            self.get_logger().warning(f"视觉后台预热跳过: {exc}")

    def _start_vision(self) -> None:
        with self._vision_lock:
            if self.count_publishers(self._vision_topic) or self._vision_process is not None:
                return
            try:
                prefix = Path(get_package_prefix("zekeep_shadow"))
            except PackageNotFoundError as exc:
                raise RuntimeError("自动感知需要已构建并 source 的 zekeep_shadow 包") from exc

            workspace = os.environ.get("ZKEEP_WS")
            if not workspace:
                workspace = next(
                    (
                        p
                        for p in prefix.parents
                        if (p / "src/zekeep_grasp/config/default.yaml").is_file()
                    ),
                    None,
                )
            if workspace is None:
                raise RuntimeError("无法定位感知工作区；请设置 ZKEEP_WS")
            workspace = Path(workspace).expanduser().resolve()

            python = self._startup._resolve_web_tasks_python(workspace)
            entry = prefix / "lib/zekeep_shadow/web_vision"
            if not python.is_file() or not os.access(python, os.X_OK) or not entry.is_file():
                raise RuntimeError(
                    "视觉 Python 或 web_vision 不可用；检查 ZKEEP_VISION_PYTHON 和 zekeep_shadow 构建"
                )

            directory = Path.home() / ".local/share/zekeep"
            directory.mkdir(parents=True, exist_ok=True)
            lock = (directory / "llm_vision.lock").open("a+b")
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                lock.close()
                return  # Another assistant is already starting the same camera.

            self._vision_file_lock = lock
            try:
                self._vision_log_path = directory / "llm_vision.log"
                self._vision_log = self._vision_log_path.open("ab", buffering=0)
                # Reset SDK ABI paths, then load only ROS and this workspace for vision.
                command = (
                    "set -e; unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH PYTHONNOUSERSITE; "
                    'source /opt/ros/humble/setup.bash; source "$1/install/setup.bash"; '
                    'exec "$2" "$3" --ros-args -p "perception_root:=$1/src/zekeep_grasp" '
                    '-p "namespace:=$4" -p grasp_backend:=yolo-graspnet'
                )
                env = os.environ.copy()
                for name in ("ZKEEP_LLM_API_KEY", "ZKEEP_VLM_API_KEY"):
                    env.pop(name, None)
                self._vision_process = subprocess.Popen(
                    [
                        "/bin/bash",
                        "-c",
                        command,
                        "zekeep-vision",
                        str(workspace),
                        str(python),
                        str(entry),
                        self._vision_namespace,
                    ],
                    cwd=str(workspace),
                    env=env,
                    stdout=self._vision_log,
                    stderr=subprocess.STDOUT,
                )
                self.get_logger().info(f"正在自动启动相机/YOLO 感知；日志 {self._vision_log_path}")
            except Exception:
                self._stop_vision()
                raise

    def _stop_vision(self) -> None:
        if self._vision_process is not None:
            if self._vision_process.poll() is None:
                self._vision_process.send_signal(signal.SIGINT)
                try:
                    self._vision_process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self._vision_process.kill()
                    self._vision_process.wait(timeout=3)
            self._vision_process = None
        for name in ("_vision_log", "_vision_file_lock"):
            value = getattr(self, name)
            if value is not None:
                value.close()
                setattr(self, name, None)

    def _vision_ready(self) -> bool:
        with self._vision_lock:
            if self._vision_process is not None and self._vision_process.poll() is not None:
                detail = ""
                log_path = getattr(self, "_vision_log_path", None)
                if log_path is not None and log_path.is_file():
                    with log_path.open("rb") as log:
                        log.seek(0, os.SEEK_END)
                        log.seek(max(0, log.tell() - 4096))
                        detail = log.read().decode(errors="replace").strip()
                self._stop_vision()
                raise RuntimeError(f"相机/感知启动失败: {detail}")
            return (
                self._detections is not None
                and time.monotonic() - self._detection_received <= 1
                and self._detections.get("calibration_status") != "LOADING_YOLO_GRASPNET"
            )

    def _has_enough_observations(self, min_frames: int = 3) -> bool:
        if not self._vision_ready():
            return False
        with self._spin_lock:
            body = self._detections
            frames = tuple(self._detection_history)
        if not body or body.get("calibration_status") != "CALIBRATED_STATIONARY":
            return False
        now_ros = self.get_clock().now().nanoseconds / 1e9
        identity = body.get("calibration_identity")
        stamps = set()
        for frame in frames:
            if (
                frame.get("calibration_status") != "CALIBRATED_STATIONARY"
                or frame.get("calibration_identity") != identity
            ):
                continue
            stamp = frame.get("stamp") or {}
            captured = stamp.get("sec", 0) + stamp.get("nanosec", 0) / 1e9
            if 0 <= now_ros - captured <= WINDOW_S:
                stamps.add(captured)
        return len(stamps) >= min_frames

    def detect_blocks(self) -> dict:
        # Drain any already-queued messages; only wait briefly if a publisher already exists.
        for _ in range(8):
            self._spin_once(timeout_sec=0.0)
        if not self._vision_ready() and self.count_publishers(self._vision_topic) > 0:
            quick_deadline = time.monotonic() + 0.25
            self._spin_until(
                lambda: self._vision_ready() or time.monotonic() >= quick_deadline,
                0.5,
                "检测状态查询超时",
                check_cancel=True,
            )
        if not self._vision_ready():
            self._start_vision()
            self._spin_until(
                self._vision_ready,
                45,
                "相机/感知未在 45 秒内产生检测；检查相机占用和视觉环境",
                check_cancel=True,
            )
        deadline = time.monotonic() + WINDOW_S
        self._spin_until(
            lambda: self._has_enough_observations() or time.monotonic() >= deadline,
            WINDOW_S + 1,
            "检测观测窗口超时",
            check_cancel=True,
        )
        with self._spin_lock:
            body = self._detections
            received = self._detection_received
            frames = tuple(self._detection_history)
        if not body or time.monotonic() - received > 1:
            raise RuntimeError("没有新鲜物块检测；需启动相机/感知后端")
        stamp = body.get("stamp") or {}
        age = self.get_clock().now().nanoseconds / 1e9 - (
            stamp.get("sec", 0) + stamp.get("nanosec", 0) / 1e9
        )
        if not 0 <= age <= 1 or body.get("calibration_status") != "CALIBRATED_STATIONARY":
            raise RuntimeError(
                f"检测过期或标定/静止状态无效: {body.get('calibration_status')}；检测年龄 {age:.2f} 秒"
            )
        targets = body.get("detections", [])
        if not isinstance(targets, list):
            raise RuntimeError("检测数据格式无效")
        observations = recent_observations(
            frames, self.get_clock().now().nanoseconds / 1e9, body.get("calibration_identity")
        )
        return {
            "frame_id": body.get("frame_id"),
            "detections": targets,
            "calibration_status": body["calibration_status"],
            "observations": observations,
            "observation_window_s": WINDOW_S,
        }
