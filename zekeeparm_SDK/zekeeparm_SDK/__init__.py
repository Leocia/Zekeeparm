"""zekeeparm_SDK - reBotArm 机械臂 Python 控制库。"""
import importlib

from . import actuator
from .actuator import RebotArm

_LAZY_SUBMODULES = frozenset({"kinematics", "dynamics", "trajectory", "controllers"})

__all__ = ["RebotArm", "actuator", "kinematics", "dynamics", "trajectory", "controllers"]


def __getattr__(name: str):
    if name in _LAZY_SUBMODULES:
        module = importlib.import_module(f"{__name__}.{name}")
        globals()[name] = module
        return module
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
