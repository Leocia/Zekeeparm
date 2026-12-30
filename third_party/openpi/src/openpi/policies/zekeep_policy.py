"""Convert Zekeeparm motor radians and two camera streams to OpenPI tensors."""

import dataclasses

import numpy as np

from openpi import transforms


def _image_hwc(image: np.ndarray) -> np.ndarray:
    image = np.asarray(image)
    if np.issubdtype(image.dtype, np.floating):
        image = (255 * image).astype(np.uint8)
    return image.transpose(1, 2, 0)


@dataclasses.dataclass(frozen=True)
class ZekeepInputs(transforms.DataTransformFn):
    def __call__(self, data: dict) -> dict:
        cameras = data["images"]
        if set(cameras) - {"cam_high", "cam_right_wrist"}:
            raise ValueError(f"Unsupported Zekeeparm cameras: {tuple(cameras)}")
        base = _image_hwc(cameras["cam_high"])
        has_wrist = "cam_right_wrist" in cameras
        # PI0 checkpoints expect all three slots, even for a single arm.
        inputs = {
            "image": {
                "base_0_rgb": base,
                "left_wrist_0_rgb": np.zeros_like(base),
                "right_wrist_0_rgb": _image_hwc(cameras["cam_right_wrist"]) if has_wrist else np.zeros_like(base),
            },
            "image_mask": {
                "base_0_rgb": np.True_,
                "left_wrist_0_rgb": np.False_,
                "right_wrist_0_rgb": np.bool_(has_wrist),
            },
            "state": np.asarray(data["state"]),
        }
        if inputs["state"].shape != (7,):
            raise ValueError("Expected 6 joint positions and one gripper position.")
        if "actions" in data:
            actions = np.asarray(data["actions"])
            if actions.ndim != 2 or actions.shape[1] != 7:
                raise ValueError("Expected a sequence of 7D motor targets.")
            inputs["actions"] = actions
        if "prompt" in data:
            inputs["prompt"] = data["prompt"]
        return inputs


@dataclasses.dataclass(frozen=True)
class ZekeepOutputs(transforms.DataTransformFn):
    def __call__(self, data: dict) -> dict:
        actions = np.asarray(data["actions"])
        if actions.ndim != 2 or actions.shape[1] < 7:
            raise ValueError("Expected at least 7 motor targets per action.")
        return {"actions": actions[:, :7]}
