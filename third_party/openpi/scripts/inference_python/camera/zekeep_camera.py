"""Camera adapter reusing Zekeeparm's record.yaml dual-camera stack (Orbbec + C100)."""

from __future__ import annotations

from pathlib import Path
import sys
import time

import numpy as np
import yaml

try:
    from camera.base_camera import BaseCamera
except ModuleNotFoundError:
    from base_camera import BaseCamera

WORKSPACE_ROOT = Path(__file__).resolve().parents[5]
EMBODIED_SRC_DIR = WORKSPACE_ROOT / "src" / "zekeep_embodied" / "src"
DEFAULT_RECORD_CONFIG = WORKSPACE_ROOT / "src" / "zekeep_embodied" / "configs" / "record.yaml"

OPENPI_TO_ZEKEEP_CAMERA = {
    "cam_high": "global",
    "cam_right_wrist": "wrist",
    "global": "global",
    "wrist": "wrist",
}


def load_zekeep_camera_config(record_yaml: str | Path | None = None) -> tuple[dict, Path]:
    path = Path(record_yaml).expanduser().resolve() if record_yaml is not None else DEFAULT_RECORD_CONFIG
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    cameras = data.get("cameras") or {}
    if not cameras:
        raise ValueError(f"No `cameras` section found in {path}")
    return cameras, path.parent


class ZekeepCamera(BaseCamera):
    """Wraps `zekeep_embodied.cameras.Camera` and outputs RGB uint8 frames for OpenPI."""

    def __init__(
        self,
        name: str,
        *,
        record_yaml: str | Path | None = None,
        visual: bool = False,
    ) -> None:
        super().__init__(name, visual)
        self.record_yaml = record_yaml
        self._camera = None

    def set_up(self, device_id: str | None = None) -> None:
        src_dir = str(EMBODIED_SRC_DIR)
        if src_dir not in sys.path:
            sys.path.insert(0, src_dir)
        from zekeep_embodied.cameras import Camera

        cameras_cfg, config_dir = load_zekeep_camera_config(self.record_yaml)
        key = device_id or OPENPI_TO_ZEKEEP_CAMERA.get(self.name, self.name)
        if key not in cameras_cfg:
            raise KeyError(
                f"Camera {self.name!r} (mapped to {key!r}) not found in {config_dir / 'record.yaml'}; "
                f"available: {sorted(cameras_cfg)}"
            )
        self._camera = Camera(cameras_cfg[key], config_dir)
        print(f"Started ZekeepCamera: {self.name} -> {key} ({cameras_cfg[key].get('type')})")

    def get_image(self, timeout: float = 2.0) -> np.ndarray | None:
        if self._camera is None:
            raise RuntimeError(f"Camera {self.name} is not set up")
        import cv2

        deadline = time.monotonic() + max(float(timeout), 0.0)
        while True:
            try:
                bgr, _, _ = self._camera.snapshot()
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                if self.visual:
                    self.show_rgb_image(rgb)
                return rgb
            except RuntimeError as exc:
                if "has not produced a frame" not in str(exc):
                    raise
                if time.monotonic() >= deadline:
                    return None
                time.sleep(0.005)

    def stop(self) -> None:
        if self._camera is not None:
            try:
                self._camera.close()
            finally:
                self._camera = None
