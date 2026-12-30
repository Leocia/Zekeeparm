"""Ready-pose configuration parsing.

Single source of truth for the ready pose is
``official_sdk.ready_joints`` in ``config/default.yaml``. There is no
hardcoded fallback: a missing or invalid value stops startup.
"""

from __future__ import annotations

import numpy as np


def parse_ready_joints(official_cfg, joint_limits=None) -> np.ndarray:
    """Return validated ready joints (6 finite values within limits).

    Raises ValueError on any problem; never falls back to a default.
    """
    if not isinstance(official_cfg, dict) or "ready_joints" not in official_cfg:
        raise ValueError(
            "official_sdk.ready_joints is required in config; "
            "no hardcoded fallback exists"
        )
    value = official_cfg["ready_joints"]
    if isinstance(value, (str, bytes)) or not isinstance(
        value, (list, tuple, np.ndarray)
    ):
        raise ValueError("official_sdk.ready_joints must be a list of 6 numbers")
    if any(isinstance(v, bool) for v in value):
        raise ValueError("official_sdk.ready_joints must contain numbers, not booleans")
    try:
        vector = np.asarray(value, dtype=np.float64).reshape(-1)
    except (TypeError, ValueError) as exc:
        raise ValueError("official_sdk.ready_joints must contain 6 numbers") from exc
    if vector.size != 6:
        raise ValueError(
            f"official_sdk.ready_joints must contain exactly 6 values, "
            f"got {vector.size}"
        )
    if not np.all(np.isfinite(vector)):
        raise ValueError("official_sdk.ready_joints must contain finite values")
    if joint_limits is not None:
        limits = np.asarray(joint_limits, dtype=np.float64)
        if limits.shape != (6, 2):
            raise ValueError("joint_limits must have shape (6, 2)")
        below = vector < limits[:, 0]
        above = vector > limits[:, 1]
        if np.any(below) or np.any(above):
            bad = [int(i) + 1 for i in np.nonzero(below | above)[0]]
            raise ValueError(
                "official_sdk.ready_joints outside joint limits at "
                f"joint(s) {bad}: {format_ready_joints(vector)}"
            )
    return vector.copy()


def format_ready_joints(vector) -> str:
    values = np.asarray(vector, dtype=np.float64).reshape(-1)
    return "[" + ", ".join(f"{v:.9f}" for v in values) + "]"
