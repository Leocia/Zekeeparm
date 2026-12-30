"""Convert Zekeeparm demonstrations to OpenPI LeRobot v2.1 format.

Supports:
  1. HDF5 directories from `./tools/collect.sh record-h5`, `record-h5-joy` or `record-h5-ros`:
     `episode_*.hdf5` with motor positions in radians by default.
  2. Legacy Zekeeparm raw capture directories:
     `episode_*/episode.json`, `frames.jsonl`, `global/*.png`, `wrist/*.png`
  3. Existing Zekeeparm LeRobot v3 dataset directories:
     `meta/info.json`, `data/**/*.parquet`, `videos/**/*.mp4`, optional `capture_provenance.json`

Units & coordinate convention:
  - Zekeeparm raw/v3 captures store 7D raw motor targets/states in degrees (`[joint1..joint6, gripper]`).
  - OpenPI v2.1 & `zekeeparm_SDK.actuator.RebotArm` use raw motor radians.
  - With `input_units="auto"` (default), degrees are converted to radians via `np.deg2rad`.

Camera mapping (matching `ZekeepInputs`):
  - `global` -> `cam_high` (`base_0_rgb`)
  - `wrist`  -> `cam_right_wrist` (`right_wrist_0_rgb`)

Example usage:
  uv run examples/zekeeparm/convert_zekeep_to_lerobot.py \
      --config.source-dir /path/to/zekeep_pick_place \
      --config.repo-id openpi/zekeep_pick_place
"""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
import shutil
from typing import Literal

import numpy as np

ZEKEEP_MOTORS = [
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "gripper",
]

CAMERA_NAME_MAP = {
    "global": "cam_high",
    "wrist": "cam_right_wrist",
    "cam_high": "cam_high",
    "cam_right_wrist": "cam_right_wrist",
}


@dataclass(frozen=True)
class DatasetConfig:
    source_dir: Path
    repo_id: str
    # Target FPS. Defaults to 10 for HDF5 and the source metadata FPS for raw or LeRobot v3.
    fps: int | None = None
    # Override task prompt for all frames; if None, uses per-episode task description.
    task: str | None = None
    # Source state/action units. "auto" reads source metadata and defaults to radians for HDF5.
    input_units: Literal["auto", "degrees", "radians"] = "auto"
    # Allow converting simulated raw episodes.
    allow_simulated: bool = False
    # Overwrite existing repo_id directory under HF_LEROBOT_HOME.
    overwrite: bool = True
    robot_type: str = "ZEKEEPARM"
    use_videos: bool = True
    push_to_hub: bool = False
    tolerance_s: float = 0.0001
    image_writer_processes: int = 4
    image_writer_threads: int = 4
    video_backend: str | None = None


def detect_source_format(source_dir: Path) -> Literal["raw", "lerobot_v3", "hdf5"]:
    if (source_dir / "meta" / "info.json").is_file():
        return "lerobot_v3"
    if any(source_dir.glob("episode_*/episode.json")):
        return "raw"
    if any(source_dir.glob("episode_*.hdf5")):
        return "hdf5"
    raise ValueError(
        f"Unrecognized Zekeeparm dataset at {source_dir}: "
        "expected raw `episode_*/episode.json`, LeRobot v3 `meta/info.json`, or HDF5 `episode_*.hdf5`."
    )


def resolve_units(input_units: str, detected_units: str | None) -> Literal["degrees", "radians"]:
    if input_units in ("degrees", "radians"):
        return input_units  # type: ignore[return-value]
    if detected_units in ("degrees", "deg"):
        return "degrees"
    if detected_units in ("radians", "rad"):
        return "radians"
    raise ValueError(
        f"Cannot auto-detect joint units (got {detected_units!r}); "
        "pass --config.input-units degrees or radians explicitly."
    )


def to_motor_radians(values: np.ndarray, units: Literal["degrees", "radians"]) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float32)
    if arr.shape[-1] != 7:
        raise ValueError(f"Expected 7D Zekeeparm state/action, got shape {arr.shape}")
    if not np.isfinite(arr).all():
        raise ValueError("Non-finite state/action values in source dataset")
    return np.deg2rad(arr).astype(np.float32) if units == "degrees" else arr


def map_camera_name(src_name: str) -> str:
    if src_name not in CAMERA_NAME_MAP:
        raise ValueError(f"Unsupported camera key {src_name!r}; expected one of {sorted(CAMERA_NAME_MAP)}")
    return CAMERA_NAME_MAP[src_name]


def resample_indices(timestamps: np.ndarray, fps: int) -> np.ndarray:
    if len(timestamps) == 0:
        raise ValueError("Empty episode")
    if len(timestamps) == 1:
        return np.array([0], dtype=np.int64)
    grid = np.arange(int(np.floor((timestamps[-1] - timestamps[0]) * fps + 1e-6)) + 1) / fps + timestamps[0]
    right = np.minimum(np.searchsorted(timestamps, grid), len(timestamps) - 1)
    left = np.maximum(right - 1, 0)
    indices = np.where(np.abs(timestamps[left] - grid) <= np.abs(timestamps[right] - grid), left, right)
    return indices.astype(np.int64)


def _create_empty_dataset(
    config: DatasetConfig,
    fps: int,
    cam_shapes_hwc: dict[str, tuple[int, int, int]],
):
    from lerobot.common.datasets.lerobot_dataset import LeRobotDataset

    features: dict[str, dict] = {
        "observation.state": {
            "dtype": "float32",
            "shape": (len(ZEKEEP_MOTORS),),
            "names": [ZEKEEP_MOTORS],
        },
        "action": {
            "dtype": "float32",
            "shape": (len(ZEKEEP_MOTORS),),
            "names": [ZEKEEP_MOTORS],
        },
    }
    for cam_name, (h, w, c) in cam_shapes_hwc.items():
        features[f"observation.images.{cam_name}"] = {
            "dtype": "video" if config.use_videos else "image",
            "shape": (c, h, w),
            "names": ["channels", "height", "width"],
        }

    return LeRobotDataset.create(
        repo_id=config.repo_id,
        fps=fps,
        robot_type=config.robot_type,
        features=features,
        use_videos=config.use_videos,
        tolerance_s=config.tolerance_s,
        image_writer_processes=config.image_writer_processes,
        image_writer_threads=config.image_writer_threads,
        video_backend=config.video_backend,
    )


def _load_raw_episodes(source_dir: Path, *, allow_simulated: bool) -> list[tuple[Path, dict, list[dict]]]:
    selected = []
    for ep_json in sorted(source_dir.glob("episode_*/episode.json")):
        ep_dir = ep_json.parent
        if ep_dir.name.endswith(".partial"):
            continue
        meta = json.loads(ep_json.read_text(encoding="utf-8"))
        if meta.get("status") != "success":
            continue
        if meta.get("simulated") and not allow_simulated:
            continue
        rows = [json.loads(line) for line in (ep_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines() if line]
        if not rows:
            continue
        selected.append((ep_dir, meta, rows))
    if not selected:
        raise ValueError(f"No successful raw episodes found under {source_dir}")
    return selected


def _convert_raw(config: DatasetConfig):
    import cv2
    import tqdm

    episodes = _load_raw_episodes(config.source_dir, allow_simulated=config.allow_simulated)
    first_dir, first_meta, first_rows = episodes[0]
    src_cameras = list(first_meta["cameras"].keys())
    units = resolve_units(config.input_units, first_meta.get("units"))
    fps = int(config.fps or first_meta["fps"])

    cam_shapes: dict[str, tuple[int, int, int]] = {}
    for src_cam in src_cameras:
        sample_img = cv2.imread(str(first_dir / src_cam / f"{first_rows[0]['index']:06d}.png"))
        if sample_img is None:
            raise ValueError(f"Failed to read sample image for camera {src_cam} in {first_dir}")
        cam_shapes[map_camera_name(src_cam)] = tuple(sample_img.shape)  # (H, W, 3)

    dataset = _create_empty_dataset(config, fps=fps, cam_shapes_hwc=cam_shapes)
    total_frames = 0
    for ep_dir, meta, rows in tqdm.tqdm(episodes, desc="Converting raw episodes"):
        ep_units = resolve_units(config.input_units, meta.get("units"))
        src_fps = int(meta["fps"])
        if config.fps is not None and config.fps != src_fps:
            timestamps = np.array([float(r["observation_time"]) for r in rows], dtype=np.float64)
            indices = resample_indices(timestamps, fps)
        else:
            indices = np.arange(len(rows), dtype=np.int64)

        task_text = config.task or str(meta.get("task", "")).strip()
        if not task_text:
            raise ValueError(f"Empty task description in {ep_dir}; pass --config.task")

        for idx in indices:
            row = rows[int(idx)]
            frame: dict = {
                "observation.state": to_motor_radians(np.asarray(row["state"], dtype=np.float32), ep_units),
                "action": to_motor_radians(np.asarray(row["action"], dtype=np.float32), ep_units),
                "task": task_text,
            }
            for src_cam in src_cameras:
                img_path = ep_dir / src_cam / f"{row['index']:06d}.png"
                bgr = cv2.imread(str(img_path))
                if bgr is None:
                    raise ValueError(f"Missing or corrupt image: {img_path}")
                frame[f"observation.images.{map_camera_name(src_cam)}"] = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            dataset.add_frame(frame)
            total_frames += 1
        dataset.save_episode()

    return dataset, len(episodes), total_frames, fps, units


def _read_video_frames_rgb(video_path: Path) -> list[np.ndarray]:
    import cv2

    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open video file: {video_path}")
    frames = []
    try:
        while True:
            ok, bgr = cap.read()
            if not ok:
                break
            frames.append(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
    finally:
        cap.release()
    return frames


def _convert_lerobot_v3(config: DatasetConfig):
    import pyarrow.parquet as pq
    import tqdm

    info = json.loads((config.source_dir / "meta" / "info.json").read_text(encoding="utf-8"))
    prov_path = config.source_dir / "capture_provenance.json"
    provenance = json.loads(prov_path.read_text(encoding="utf-8")) if prov_path.is_file() else {}
    units = resolve_units(config.input_units, provenance.get("units", "degrees"))
    fps = int(config.fps or info["fps"])

    tasks_by_index: dict[int, str] = {}
    tasks_parquet = config.source_dir / "meta" / "tasks.parquet"
    if tasks_parquet.is_file():
        tbl = pq.read_table(tasks_parquet)
        cols = tbl.to_pydict()
        # LeRobot v3 stores tasks either as index column or "task" + "task_index".
        if "task_index" in cols and "task" in cols:
            for ti, t in zip(cols["task_index"], cols["task"]):
                tasks_by_index[int(ti)] = str(t)
        elif "task_index" in cols and "__index_level_0__" in cols:
            for ti, t in zip(cols["task_index"], cols["__index_level_0__"]):
                tasks_by_index[int(ti)] = str(t)

    default_task = (
        config.task
        or (provenance.get("capture_metadata") or {}).get("task")
        or (next(iter(tasks_by_index.values())) if tasks_by_index else None)
    )

    video_keys = [
        key for key, feat in info.get("features", {}).items()
        if key.startswith("observation.images.") and feat.get("dtype") in ("video", "image")
    ]
    if not video_keys:
        raise ValueError(f"No camera features found in {config.source_dir / 'meta/info.json'}")

    cam_shapes: dict[str, tuple[int, int, int]] = {}
    src_to_dst_cam: dict[str, str] = {}
    for key in video_keys:
        src_cam = key[len("observation.images."):]
        dst_cam = map_camera_name(src_cam)
        src_to_dst_cam[key] = dst_cam
        shape = tuple(info["features"][key]["shape"])
        if len(shape) != 3:
            raise ValueError(f"Unexpected image shape for {key}: {shape}")
        # v3 features may be [H, W, C] or [C, H, W]
        if shape[0] == 3 and shape[2] != 3:
            cam_shapes[dst_cam] = (shape[1], shape[2], shape[0])
        else:
            cam_shapes[dst_cam] = (shape[0], shape[1], shape[2])

    # Load all tabular rows from data/**/*.parquet sorted by global index.
    parquet_files = sorted((config.source_dir / "data").rglob("*.parquet"))
    if not parquet_files:
        raise ValueError(f"No parquet files found under {config.source_dir / 'data'}")
    rows_by_ep: dict[int, list[dict]] = {}
    for pf in parquet_files:
        table = pq.read_table(pf)
        for row in table.to_pylist():
            ep_idx = int(row["episode_index"])
            rows_by_ep.setdefault(ep_idx, []).append(row)
    for ep_idx in rows_by_ep:
        rows_by_ep[ep_idx].sort(key=lambda r: int(r["frame_index"]))

    # Decode video streams per camera key in chunk/file order.
    frames_by_key: dict[str, list[np.ndarray]] = {}
    for key in video_keys:
        video_files = sorted((config.source_dir / "videos" / key).rglob("*.mp4"))
        if not video_files:
            raise ValueError(f"No video files found for {key} under {config.source_dir / 'videos' / key}")
        all_frames: list[np.ndarray] = []
        for vf in video_files:
            all_frames.extend(_read_video_frames_rgb(vf))
        frames_by_key[key] = all_frames

    dataset = _create_empty_dataset(config, fps=fps, cam_shapes_hwc=cam_shapes)
    total_frames = 0
    for ep_idx in tqdm.tqdm(sorted(rows_by_ep), desc="Converting LeRobot v3 episodes"):
        ep_rows = rows_by_ep[ep_idx]
        for row in ep_rows:
            gidx = int(row["index"])
            task_idx = int(row.get("task_index", 0))
            task_text = config.task or tasks_by_index.get(task_idx) or default_task
            if not task_text:
                raise ValueError("Task description missing; pass --config.task")
            frame: dict = {
                "observation.state": to_motor_radians(np.asarray(row["observation.state"], dtype=np.float32), units),
                "action": to_motor_radians(np.asarray(row["action"], dtype=np.float32), units),
                "task": str(task_text),
            }
            for key, dst_cam in src_to_dst_cam.items():
                frame[f"observation.images.{dst_cam}"] = frames_by_key[key][gidx]
            dataset.add_frame(frame)
            total_frames += 1
        dataset.save_episode()

    return dataset, len(rows_by_ep), total_frames, fps, units


def _convert_hdf5(config: DatasetConfig):
    import cv2
    import h5py
    import tqdm

    hdf5_files = sorted(
        config.source_dir.glob("episode_*.hdf5"),
        key=lambda p: int(p.stem.split("_")[1]) if p.stem.split("_")[1].isdigit() else p.name,
    )
    if not hdf5_files:
        raise ValueError(f"No episode_*.hdf5 files found under {config.source_dir}")

    fps = int(config.fps or 10)
    with h5py.File(hdf5_files[0], "r") as root:
        first_units = resolve_units(config.input_units, str(root.attrs.get("units", "radians")))
        src_cameras = list(root["/observation/images"].keys())
        cam_shapes: dict[str, tuple[int, int, int]] = {}
        for src_cam in src_cameras:
            first_bytes = root[f"/observation/images/{src_cam}"][0]
            bgr = cv2.imdecode(np.frombuffer(first_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                raise ValueError(f"Failed to decode first frame of {src_cam} in {hdf5_files[0]}")
            cam_shapes[map_camera_name(src_cam)] = tuple(bgr.shape)

    dataset = _create_empty_dataset(config, fps=fps, cam_shapes_hwc=cam_shapes)
    total_frames = 0
    for ep_path in tqdm.tqdm(hdf5_files, desc="Converting HDF5 episodes"):
        with h5py.File(ep_path, "r") as root:
            units = resolve_units(config.input_units, str(root.attrs.get("units", "radians")))
            states = to_motor_radians(root["/observation/state"][()], units)
            actions = to_motor_radians(root["/action"][()], units)
            task_text = config.task or str(root.attrs.get("task", "")).strip()
            if not task_text:
                raise ValueError(f"Empty task description in {ep_path}; pass --config.task")
            imgs_by_dst: dict[str, list[np.ndarray]] = {}
            for src_cam in root["/observation/images"].keys():
                dst_cam = map_camera_name(src_cam)
                seq = root[f"/observation/images/{src_cam}"][()]
                rgb_frames = []
                for frame_bytes in seq:
                    bgr = cv2.imdecode(np.frombuffer(frame_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if bgr is None:
                        raise ValueError(f"Corrupt JPEG frame in {ep_path} ({src_cam})")
                    rgb_frames.append(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
                imgs_by_dst[dst_cam] = rgb_frames

        for i in range(len(states)):
            frame: dict = {
                "observation.state": states[i],
                "action": actions[i],
                "task": task_text,
            }
            for dst_cam, rgb_frames in imgs_by_dst.items():
                frame[f"observation.images.{dst_cam}"] = rgb_frames[i]
            dataset.add_frame(frame)
            total_frames += 1
        dataset.save_episode()

    return dataset, len(hdf5_files), total_frames, fps, first_units


def convert_zekeep(config: DatasetConfig) -> None:
    from lerobot.common.datasets.lerobot_dataset import HF_LEROBOT_HOME

    source_dir = config.source_dir.expanduser().resolve()
    if not source_dir.exists():
        raise FileNotFoundError(f"source_dir does not exist: {source_dir}")

    output_dir = HF_LEROBOT_HOME / config.repo_id
    if output_dir.exists():
        if not config.overwrite:
            raise FileExistsError(f"Target dataset already exists: {output_dir}")
        shutil.rmtree(output_dir)

    fmt = detect_source_format(source_dir)
    resolved_cfg = DatasetConfig(**{**config.__dict__, "source_dir": source_dir})
    if fmt == "raw":
        dataset, num_episodes, total_frames, fps, units = _convert_raw(resolved_cfg)
    elif fmt == "lerobot_v3":
        dataset, num_episodes, total_frames, fps, units = _convert_lerobot_v3(resolved_cfg)
    else:
        dataset, num_episodes, total_frames, fps, units = _convert_hdf5(resolved_cfg)

    if config.push_to_hub:
        dataset.push_to_hub()

    print(
        json.dumps(
            {
                "status": "ok",
                "source_format": fmt,
                "source_units": units,
                "output_units": "radians",
                "repo_id": config.repo_id,
                "output_dir": str(output_dir),
                "episodes": num_episodes,
                "frames": total_frames,
                "fps": fps,
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    import tyro

    tyro.cli(convert_zekeep)
