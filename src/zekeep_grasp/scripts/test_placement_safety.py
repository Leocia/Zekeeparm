"""Offline tests for placement safety (P0 items 4/5). No robot, no camera.

There is no tests/ directory in zekeep_grasp, so this file lives beside
the entry scripts. Run from anywhere:

    python3 scripts/test_placement_safety.py
    python3 -m pytest scripts/test_placement_safety.py   # if pytest exists

It loads utils/fixed_placement.py directly (stub package, no
utils/__init__ heavy imports, no cv2, no drivers), so it can never
connect to or move the arm. main.py is only read as text for static
call-order checks; it is never imported.
"""

from __future__ import annotations

import importlib.util
import re
import sys
import types
from unittest.mock import patch
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]


def _load_fixed_placement():
    pkg = types.ModuleType("utils")
    pkg.__path__ = []  # stub: skip utils/__init__.py (cv2/perception imports)
    # Restore the production utils package before other test modules import it.
    with patch.dict(sys.modules, {"utils": pkg}):
        for name in ("transforms", "fixed_placement"):
            spec = importlib.util.spec_from_file_location(
                f"utils.{name}", PROJECT_ROOT / "utils" / f"{name}.py"
            )
            module = importlib.util.module_from_spec(spec)
            sys.modules[f"utils.{name}"] = module
            spec.loader.exec_module(module)
        return sys.modules["utils.fixed_placement"]


fp = _load_fixed_placement()

PLACE_CFG = {
    "enabled": True,
    "joint_target_rad": [9.0] * 6,  # retained reference; must never be used
    "named_joint_targets_rad": {
        "red_place": [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        "blue_place": [0.6, 0.5, 0.4, 0.3, 0.2, 0.1],
    },
    "class_targets": {"red block": "red_place", "blue block": "blue_place"},
}


def test_mapped_class_unchanged():
    name, target = fp.resolve_joint_placement_target(PLACE_CFG, "Red Block ")
    assert name == "red_place"
    assert list(target) == PLACE_CFG["named_joint_targets_rad"]["red_place"]
    # Explicit named target (web/teach route) still works.
    name, _ = fp.resolve_joint_placement_target(PLACE_CFG, target_name="blue_place")
    assert name == "blue_place"


def test_unmapped_class_raises_no_default():
    for cls in ("purple block", "pen", "", "red cube"):
        try:
            fp.resolve_joint_placement_target(PLACE_CFG, cls)
        except fp.UnmappedPlacementClassError as exc:
            assert "no placement target mapped" in str(exc)
        else:
            raise AssertionError(f"unmapped class {cls!r} did not raise")


def test_validate_before_motion():
    name, _ = fp.validate_placement_before_motion(PLACE_CFG, "blue block")
    assert name == "blue_place"
    disabled = dict(PLACE_CFG, enabled=False)
    try:
        fp.validate_placement_before_motion(disabled, "blue block")
    except fp.PlacementNotEnabledError:
        pass
    else:
        raise AssertionError("disabled placement did not raise")
    try:
        fp.validate_placement_before_motion(PLACE_CFG, "paper cup")
    except fp.UnmappedPlacementClassError:
        pass
    else:
        raise AssertionError("unmapped class passed pre-motion validation")


def test_confirm_placement_fake_input():
    shown = []
    assert fp.confirm_placement(
        "red block", "red_place",
        input_fn=lambda prompt: "y", print_fn=shown.append,
    ) is True
    assert any("red block" in s and "red_place" in s for s in shown)
    assert fp.confirm_placement(
        "red block", "red_place",
        input_fn=lambda prompt: " YES ", print_fn=lambda *a: None,
    ) is True
    for answer in ("n", "q", "", "maybe", "Yess"):
        assert fp.confirm_placement(
            "red block", "red_place",
            input_fn=lambda prompt, a=answer: a, print_fn=lambda *a: None,
        ) is False, answer

    def eof(prompt):
        raise EOFError

    assert fp.confirm_placement(
        "red block", "red_place", input_fn=eof, print_fn=lambda *a: None,
    ) is False


def test_default_config_place_enabled():
    text = (PROJECT_ROOT / "config" / "default.yaml").read_text(encoding="utf-8")
    place_section = text.split("\nplace:\n", 1)[1]
    assert re.search(r"^\s+enabled:\s*true\s*$", place_section, re.M), (
        "place.enabled must default to true (verified on real machine 2026-12-22)"
    )


def test_main_static_call_order():
    src = (PROJECT_ROOT / "scripts" / "main.py").read_text(encoding="utf-8")

    # Empty grasp: retreat (poses[2]) -> release -> move_ready, in order,
    # and before the success-path retreat/place.
    empty = src.index("if not holding:")
    success = src.index('print("[Grasp] move retreat")', empty)
    block = src[empty:success]
    retreat_at = block.index("robot.move_to_traj_and_wait(")
    assert "poses[2]" in block and "grasp_solutions[2]" in block
    assert retreat_at < block.index("robot.release()") < block.index(
        "robot.move_ready()"
    )

    # Confirmation gate runs before _execute_candidate is called.
    gate = src.index("validate_placement_before_motion(\n                    cfg.get")
    confirm = src.index("confirm_placement(class_name, place_name)")
    execute = src.index("executed = _execute_candidate(")
    assert gate < confirm < execute

    # PlacementSafetyError is handled without recovery motion: its
    # handler (after _execute_candidate) contains no release/move_ready.
    handler = src.index("except PlacementSafetyError as exc:", execute)
    handler_end = src.index("except MotionGateError as exc:", handler)
    handler_block = src[handler:handler_end]
    assert "robot.release()" not in handler_block
    assert "robot.move_ready()" not in handler_block


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for test in tests:
        test()
        print(f"PASS {test.__name__}")
    print(f"{len(tests)} offline tests passed; no robot code was imported.")
