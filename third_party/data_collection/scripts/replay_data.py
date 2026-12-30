"""Replay an HDF5 episode on Zekeeparm using pure Python SDK (RebotArm)."""

import argparse
import os
from pathlib import Path
import sys
import time

import h5py
import numpy as np

ROOT_DIR = Path(__file__).resolve().parents[1]
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from utils.data_collection import EMBODIED_SRC_DIR, load_motor_calibration

if str(EMBODIED_SRC_DIR) not in sys.path:
    sys.path.insert(0, str(EMBODIED_SRC_DIR))
from zekeep_embodied.gripper_guard import GripperStallGuard


def load_actions_hdf5(dataset_dir: str, episode_idx: int) -> np.ndarray:
    dataset_path = os.path.join(os.path.abspath(dataset_dir), f"episode_{episode_idx}.hdf5")
    if not os.path.isfile(dataset_path):
        raise FileNotFoundError(f"Dataset file {dataset_path} not found.")
    print(f"Loading data from: {dataset_path}")
    with h5py.File(dataset_path, "r") as root:
        actions = np.asarray(root["/action"][()], dtype=np.float64)
    if actions.ndim != 2 or actions.shape[1] != 7 or len(actions) == 0 or not np.isfinite(actions).all():
        raise ValueError(f"Expected non-empty finite [T, 7] single-arm actions, got shape {actions.shape}")
    return actions


def main(args: dict) -> None:
    print(f"args: {args}")
    actions = load_actions_hdf5(args["dataset_dir"], args["episode_idx"])

    _, lower_limits, upper_limits = load_motor_calibration(args.get("hardware_config"))
    gripper_guard = GripperStallGuard.from_hardware_yaml(args.get("hardware_config"))

    from zekeeparm_SDK.actuator import RebotArm

    arm = RebotArm(args.get("hw_yaml"))
    arm.connect()
    try:
        if not arm.arm.mode_pos_vel():
            raise RuntimeError("Failed to switch arm group to POS_VEL mode")
        if arm.has_gripper and not gripper_guard.configure_arm(arm):
            raise RuntimeError("Failed to switch gripper group to MIT mode")
        arm.enable_all()

        init_pos = np.clip(actions[0], lower_limits, upper_limits)
        print("Initial position (rad):", np.round(init_pos, 4))
        input("Press key [enter] to control robot to init pose!")
        arm.arm.send_pos_vel(init_pos[:6])
        if arm.has_gripper:
            gripper_guard.send(arm, float(init_pos[6]))
        time.sleep(3.0)

        print("data length:", actions.shape[0])
        input("Press key [enter] to replay data (Ctrl+C to stop)!")
        period = 1.0 / max(float(args["fps"]), 1e-6)
        for idx in range(1, actions.shape[0]):
            loop_start = time.perf_counter()
            target = np.clip(actions[idx], lower_limits, upper_limits)
            arm.arm.send_pos_vel(target[:6])
            if arm.has_gripper:
                gripper_guard.send(arm, float(target[6]))
            if idx % 20 == 0 or idx == actions.shape[0] - 1:
                print(f"Playing frame: {idx}/{actions.shape[0] - 1}")
            sleep_s = period - (time.perf_counter() - loop_start)
            if sleep_s > 0:
                time.sleep(sleep_s)
        print("Finished playing episode.")
    except KeyboardInterrupt:
        print("KeyboardInterrupt: stopping replay cleanly.")
    finally:
        arm.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Replay an HDF5 episode on Zekeeparm via pure Python SDK.")
    parser.add_argument("--dataset_dir", type=str, required=True, help="Path to HDF5 dataset directory.")
    parser.add_argument("--episode_idx", type=int, required=True, help="Episode index to replay.")
    parser.add_argument("--fps", type=float, default=10.0, help="Replay frequency (Hz).")
    parser.add_argument("--hw_yaml", type=str, default=None, help="Optional RebotArm YAML override.")
    parser.add_argument("--hardware_config", type=str, default=None, help="Optional zekeep_hardware.yaml override.")
    main(vars(parser.parse_args()))
