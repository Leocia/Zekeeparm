#!/usr/bin/env python3
"""Convert Zekeeparm raw episodes (collect.sh) or LeRobot v3 datasets to aloha_act HDF5 format.

Output layout per episode (`episode_0.hdf5`, `episode_1.hdf5`, ...):
  /observation/state            float32 [T, 7]  raw motor radians [j1..j6, gripper]
  /action                       float32 [T, 7]  raw motor radians [j1..j6, gripper]
  /observation/images/cam_high         vlen uint8 JPEG bytes (from global)
  /observation/images/cam_right_wrist  vlen uint8 JPEG bytes (from wrist)
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Literal

import numpy as np

CAMERA_NAME_MAP = {
    "global": "cam_high",
    "wrist": "cam_right_wrist",
    "cam_high": "cam_high",
    "cam_right_wrist": "cam_right_wrist",
    "cam_left_wrist": "cam_left_wrist",
}


def detect_source_format(source_dir: Path) -> Literal["raw", "lerobot_v3"]:
    if (source_dir / "meta" / "info.json").is_file():
        return "lerobot_v3"
    if any(source_dir.glob("episode_*/episode.json")):
        return "raw"
    raise ValueError(
        f"Unrecognized Zekeeparm dataset at {source_dir}: "
        "expected raw `episode_*/episode.json` or LeRobot v3 `meta/info.json`."
    )


def resolve_units(input_units: str, detected_units: str | None) -> Literal["degrees", "radians"]:
    if input_units in ("degrees", "radians"):
        return input_units  # type: ignore[return-value]
    if detected_units in ("degrees", "deg"):
        return "degrees"
    if detected_units in ("radians", "rad"):
        return "radians"
    raise ValueError(f"Cannot auto-detect joint units (got {detected_units!r}); pass --input_units explicitly.")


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


def _encode_jpeg_bgr(bgr: np.ndarray, quality: int = 95) -> np.ndarray:
    import cv2

    ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError("Failed to JPEG-encode frame")
    return np.asarray(buf, dtype=np.uint8).reshape(-1)


def _write_episode_hdf5(
    out_path: Path,
    states: np.ndarray,
    actions: np.ndarray,
    encoded_images: dict[str, list[np.ndarray]],
    task: str = "",
) -> None:
    import h5py

    vlen_u8 = h5py.vlen_dtype(np.dtype("uint8"))
    with h5py.File(out_path, "w") as root:
        root.attrs["sim"] = False
        if task:
            root.attrs["task"] = task
        obs = root.create_group("observation")
        obs.create_dataset("state", data=states.astype(np.float32))
        root.create_dataset("action", data=actions.astype(np.float32))
        img_grp = obs.create_group("images")
        for cam_name, jpeg_list in encoded_images.items():
            ds = img_grp.create_dataset(cam_name, (len(jpeg_list),), dtype=vlen_u8)
            for i, jpg in enumerate(jpeg_list):
                ds[i] = jpg


def convert_raw_dir(
    source_dir: Path,
    output_dir: Path,
    *,
    input_units: str = "auto",
    allow_simulated: bool = False,
    jpeg_quality: int = 95,
) -> dict:
    import cv2

    episodes = []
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
        if rows:
            episodes.append((ep_dir, meta, rows))

    if not episodes:
        raise ValueError(f"No successful raw episodes found under {source_dir}")

    output_dir.mkdir(parents=True, exist_ok=True)
    total_frames = 0
    detected_units = None
    for ep_idx, (ep_dir, meta, rows) in enumerate(episodes):
        units = resolve_units(input_units, meta.get("units"))
        detected_units = units
        states = to_motor_radians(np.asarray([r["state"] for r in rows], dtype=np.float32), units)
        actions = to_motor_radians(np.asarray([r["action"] for r in rows], dtype=np.float32), units)
        encoded_images: dict[str, list[np.ndarray]] = {}
        for src_cam in meta["cameras"]:
            dst_cam = map_camera_name(src_cam)
            jpegs = []
            for r in rows:
                img_path = ep_dir / src_cam / f"{r['index']:06d}.png"
                bgr = cv2.imread(str(img_path))
                if bgr is None:
                    raise ValueError(f"Missing or corrupt image: {img_path}")
                jpegs.append(_encode_jpeg_bgr(bgr, quality=jpeg_quality))
            encoded_images[dst_cam] = jpegs

        _write_episode_hdf5(
            output_dir / f"episode_{ep_idx}.hdf5",
            states,
            actions,
            encoded_images,
            task=str(meta.get("task", "")),
        )
        total_frames += len(rows)

    return {
        "status": "ok",
        "source_format": "raw",
        "source_units": detected_units,
        "output_units": "radians",
        "output_dir": str(output_dir),
        "episodes": len(episodes),
        "frames": total_frames,
    }


def convert_lerobot_v3_dir(
    source_dir: Path,
    output_dir: Path,
    *,
    input_units: str = "auto",
    jpeg_quality: int = 95,
) -> dict:
    import cv2
    import pyarrow.parquet as pq

    info = json.loads((source_dir / "meta" / "info.json").read_text(encoding="utf-8"))
    prov_path = source_dir / "capture_provenance.json"
    provenance = json.loads(prov_path.read_text(encoding="utf-8")) if prov_path.is_file() else {}
    units = resolve_units(input_units, provenance.get("units", "degrees"))
    task_text = str((provenance.get("capture_metadata") or {}).get("task", ""))

    video_keys = [
        key for key, feat in info.get("features", {}).items()
        if key.startswith("observation.images.") and feat.get("dtype") in ("video", "image")
    ]
    if not video_keys:
        raise ValueError(f"No camera features found in {source_dir / 'meta/info.json'}")

    rows_by_ep: dict[int, list[dict]] = {}
    for pf in sorted((source_dir / "data").rglob("*.parquet")):
        for row in pq.read_table(pf).to_pylist():
            rows_by_ep.setdefault(int(row["episode_index"]), []).append(row)
    for ep_idx in rows_by_ep:
        rows_by_ep[ep_idx].sort(key=lambda r: int(r["frame_index"]))

    frames_by_key: dict[str, list[np.ndarray]] = {}
    for key in video_keys:
        all_bgr: list[np.ndarray] = []
        for vf in sorted((source_dir / "videos" / key).rglob("*.mp4")):
            cap = cv2.VideoCapture(str(vf))
            if not cap.isOpened():
                raise RuntimeError(f"Cannot open video file: {vf}")
            try:
                while True:
                    ok, bgr = cap.read()
                    if not ok:
                        break
                    all_bgr.append(bgr)
            finally:
                cap.release()
        frames_by_key[key] = all_bgr

    output_dir.mkdir(parents=True, exist_ok=True)
    total_frames = 0
    for out_idx, ep_idx in enumerate(sorted(rows_by_ep)):
        ep_rows = rows_by_ep[ep_idx]
        states = to_motor_radians(np.asarray([r["observation.state"] for r in ep_rows], dtype=np.float32), units)
        actions = to_motor_radians(np.asarray([r["action"] for r in ep_rows], dtype=np.float32), units)
        encoded_images: dict[str, list[np.ndarray]] = {}
        for key in video_keys:
            dst_cam = map_camera_name(key[len("observation.images.") :])
            encoded_images[dst_cam] = [
                _encode_jpeg_bgr(frames_by_key[key][int(r["index"])], quality=jpeg_quality) for r in ep_rows
            ]
        _write_episode_hdf5(
            output_dir / f"episode_{out_idx}.hdf5",
            states,
            actions,
            encoded_images,
            task=task_text,
        )
        total_frames += len(ep_rows)

    return {
        "status": "ok",
        "source_format": "lerobot_v3",
        "source_units": units,
        "output_units": "radians",
        "output_dir": str(output_dir),
        "episodes": len(rows_by_ep),
        "frames": total_frames,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert Zekeeparm raw or LeRobot v3 data to aloha_act HDF5.")
    parser.add_argument("--source_dir", required=True, type=Path, help="Raw episode dir or LeRobot v3 dir")
    parser.add_argument("--output_dir", required=True, type=Path, help="Output directory for episode_*.hdf5")
    parser.add_argument("--input_units", choices=["auto", "degrees", "radians"], default="auto")
    parser.add_argument("--allow_simulated", action="store_true")
    parser.add_argument("--jpeg_quality", type=int, default=95)
    args = parser.parse_args()

    src = args.source_dir.expanduser().resolve()
    dst = args.output_dir.expanduser().resolve()
    fmt = detect_source_format(src)
    if fmt == "raw":
        summary = convert_raw_dir(
            src,
            dst,
            input_units=args.input_units,
            allow_simulated=args.allow_simulated,
            jpeg_quality=args.jpeg_quality,
        )
    else:
        summary = convert_lerobot_v3_dir(
            src,
            dst,
            input_units=args.input_units,
            jpeg_quality=args.jpeg_quality,
        )
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
