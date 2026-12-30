"""Fixed-table placement geometry used by the MoveIt grasp route."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable

import numpy as np

from .transforms import pose6d_to_mat4


class PlacementSafetyError(ValueError):
    """Placement must not start; raised before any robot motion."""


class PlacementNotEnabledError(PlacementSafetyError):
    """place.enabled is false for this installation."""


class UnmappedPlacementClassError(PlacementSafetyError):
    """The detected class has no taught placement target."""


def resolve_joint_placement_target(
    place_cfg: dict[str, Any], class_name: str = "", *, target_name: str = "",
) -> tuple[str, np.ndarray]:
    """Select a taught placement target for a class or an explicit name.

    An unmapped class is an error. Even the original fixed point must be
    selected by name through ``named_joint_targets_rad``. Callers must resolve this
    before starting motion so the error stops the cycle with the arm
    still at its current pose.
    """
    class_targets = place_cfg.get("class_targets") or {}
    name = target_name or class_targets.get(class_name.strip().lower())
    if name is None:
        mapped = ", ".join(sorted(class_targets)) or "(none)"
        raise UnmappedPlacementClassError(
            f"no placement target mapped for class {class_name.strip()!r}; "
            f"mapped classes: {mapped}. Refusing to use a default placement "
            "point. Teach a target on site, add it to "
            "place.named_joint_targets_rad and map the class in "
            "place.class_targets, then retry."
        )
    targets = place_cfg.get("named_joint_targets_rad") or {}
    if name not in targets:
        raise ValueError(f"unknown placement target: {name}")
    values = targets[name]
    target = np.asarray(values, dtype=np.float64)
    if target.shape != (6,) or not np.all(np.isfinite(target)):
        raise ValueError(f"placement target {name} must contain six finite joint angles")
    return name, target.copy()


def validate_placement_before_motion(
    place_cfg: dict[str, Any], class_name: str = "",
) -> tuple[str, np.ndarray]:
    """Check placement is enabled and the class is mapped, before motion.

    Returns ``(place_name, joint_target)`` for display/confirmation and
    later execution. Raises PlacementNotEnabledError or
    UnmappedPlacementClassError (both PlacementSafetyError) without any
    robot having moved.
    """
    if not place_cfg.get("enabled", False):
        raise PlacementNotEnabledError(
            "fixed placement is disabled (place.enabled=false). Verify each "
            "place.named_joint_targets_rad target on site under supervision, "
            "check place.class_targets, then set place.enabled=true in "
            "config/default.yaml and restart."
        )
    return resolve_joint_placement_target(place_cfg, class_name)


def confirm_placement(
    category: str,
    place_name: str,
    input_fn: Callable[[str], str] = input,
    print_fn: Callable[..., None] = print,
) -> bool:
    """Show category + placement point and ask for terminal confirmation.

    Only an explicit ``y``/``yes`` confirms. ``n``/``q``/empty/anything
    else, EOF (closed stdin) and Ctrl+C all cancel, so a missing or
    unattended terminal can never authorise motion. Pure with respect to
    the robot: inject ``input_fn``/``print_fn`` in offline tests.
    """
    print_fn(
        f"[Confirm] target class: {category or '(unclassified)'}; "
        f"placement point: {place_name}"
    )
    try:
        answer = input_fn(
            "[Confirm] grasp and place there? Type y to execute, "
            "n/q to cancel this cycle: "
        )
    except (EOFError, KeyboardInterrupt):
        print_fn("[Confirm] no terminal input; cycle cancelled, no motion.")
        return False
    if str(answer).strip().lower() in ("y", "yes"):
        return True
    print_fn("[Confirm] cancelled by operator; no motion.")
    return False


@dataclass(frozen=True)
class FixedPlacementSpec:
    """Validated placement target and the two vertical TCP waypoints."""

    x_m: float
    y_m: float
    table_z_m: float
    object_dimensions_m: tuple[float, float, float]
    tcp_rpy: tuple[float, float, float]
    release_clearance_m: float
    preplace_clearance_m: float
    object_padding_m: float

    @property
    def object_height_m(self) -> float:
        return float(self.object_dimensions_m[2])

    @property
    def release_z_m(self) -> float:
        # GraspNet/geometry candidates put the TCP at the object centre.
        return self.table_z_m + self.object_height_m / 2.0 + self.release_clearance_m

    @property
    def above_z_m(self) -> float:
        return self.release_z_m + self.preplace_clearance_m

    @property
    def release_pose(self) -> np.ndarray:
        return np.asarray(
            (self.x_m, self.y_m, self.release_z_m, *self.tcp_rpy),
            dtype=np.float64,
        )

    @property
    def above_pose(self) -> np.ndarray:
        return np.asarray(
            (self.x_m, self.y_m, self.above_z_m, *self.tcp_rpy),
            dtype=np.float64,
        )

    @property
    def release_transform(self) -> np.ndarray:
        return pose6d_to_mat4(*self.release_pose)

    @property
    def above_transform(self) -> np.ndarray:
        return pose6d_to_mat4(*self.above_pose)

    @property
    def padded_dimensions_m(self) -> tuple[float, float, float]:
        pad = self.object_padding_m
        return tuple(float(value + 2.0 * pad) for value in self.object_dimensions_m)


def build_fixed_placement_spec(
    place_cfg: dict[str, Any],
    *,
    table_z_m: float | None,
    object_dimensions_m: tuple[float, float, float] | list[float] | np.ndarray,
) -> FixedPlacementSpec:
    """Validate runtime dimensions and build fixed table placement waypoints."""
    if table_z_m is None or not math.isfinite(float(table_z_m)):
        raise ValueError("fixed placement requires a finite runtime table height")
    dimensions = tuple(float(value) for value in object_dimensions_m)
    if len(dimensions) != 3 or not all(math.isfinite(value) and value > 0.0 for value in dimensions):
        raise ValueError("object dimensions must contain three positive finite values")

    bounds = place_cfg.get("object_height_bounds_m", (0.020, 0.060))
    if len(bounds) != 2:
        raise ValueError("object_height_bounds_m must contain [min, max]")
    height_min, height_max = (float(value) for value in bounds)
    height = dimensions[2]
    if not math.isfinite(height_min) or not math.isfinite(height_max) or height_min <= 0.0 or height_max < height_min:
        raise ValueError("object height bounds are invalid")
    if height < height_min or height > height_max:
        raise ValueError(
            f"object height {height:.4f}m outside placement range "
            f"[{height_min:.4f}, {height_max:.4f}]m"
        )

    x_m = float(place_cfg.get("x_m", 0.30))
    y_m = float(place_cfg.get("y_m", -0.30))
    tcp_rpy = tuple(float(value) for value in place_cfg.get("tcp_rpy", (0.0, 1.5708, 0.0)))
    if len(tcp_rpy) != 3 or not all(math.isfinite(value) for value in tcp_rpy):
        raise ValueError("placement tcp_rpy must contain three finite values")
    clearance = float(place_cfg.get("table_clearance_m", 0.005))
    preplace = float(place_cfg.get("preplace_clearance_m", 0.08))
    padding = float(place_cfg.get("object_padding_m", 0.005))
    if not all(math.isfinite(value) for value in (x_m, y_m, clearance, preplace, padding)):
        raise ValueError("placement values must be finite")
    if clearance < 0.0 or preplace <= 0.0 or padding < 0.0:
        raise ValueError("placement clearances/padding are invalid")
    return FixedPlacementSpec(
        x_m=x_m,
        y_m=y_m,
        table_z_m=float(table_z_m),
        object_dimensions_m=dimensions,
        tcp_rpy=tcp_rpy,
        release_clearance_m=clearance,
        preplace_clearance_m=preplace,
        object_padding_m=padding,
    )
