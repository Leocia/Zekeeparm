import dataclasses
from dataclasses import asdict
import logging
from pathlib import Path
from pprint import pformat
import sys
import time

import numpy as np
import tyro

FILE_DIR = Path(__file__).resolve().parent
if str(FILE_DIR) not in sys.path:
    sys.path.insert(0, str(FILE_DIR))

from openpi.policies import policy as _policy
from openpi.policies import policy_config as _policy_config
from openpi.training import config as _config
from real_robot_env import RealRobotEnv


@dataclasses.dataclass
class Checkpoint:
    """Load a policy from a trained checkpoint."""

    # Training config name (e.g., "pi05_base_full_zekeep").
    config: str
    # Checkpoint directory (e.g., "checkpoints/pi05_base_full_zekeep/exp/30000").
    dir: str


@dataclasses.dataclass
class Args:
    """Arguments for synchronous real-robot inference."""

    policy: Checkpoint | None

    # Task prompt; if set, local dataset is not required on the inference machine.
    default_prompt: str | None = None

    # Optional dataset repo_id override when reading task/init_state from dataset.
    repo_id: str | None = None

    # Episode index used when reading task/init_state from dataset.
    episode_idx: int = 0

    # Optional 7D initial joint pose (radians). If omitted without dataset, keeps current pose.
    init_state: list[float] | None = None

    # Robot and camera backends ("zekeep" uses zekeeparm_SDK + record.yaml dual cameras).
    robot_type: str = "zekeep"
    camera_type: str = "zekeep"
    camera_names: list[str] = dataclasses.field(default_factory=lambda: ["cam_high", "cam_right_wrist"])
    single_arm: bool = True
    record_config: str | None = None
    hw_yaml: str | None = None

    # Execution timing (match dataset capture FPS, e.g., 10 Hz for Zekeeparm record.yaml).
    control_frequency: float = 10.0
    action_horizon: int = 30
    interpolation: bool = True
    interp_steps: int = 10

    record: bool = False
    visual: bool = False
    visual_fps: float = 30.0


def eval_policy(
    policy,
    args: Args,
    *,
    dataset=None,
):
    single_arm = args.single_arm
    cam_names = list(args.camera_names)
    init_state = np.asarray(args.init_state, dtype=np.float64) if args.init_state is not None else None
    task_prompt = args.default_prompt

    if dataset is not None:
        num_episodes = len(dataset.episode_data_index["from"])
        if not 0 <= args.episode_idx < num_episodes:
            raise IndexError(f"episode_idx={args.episode_idx} out of range [0, {num_episodes - 1}]")
        start_idx = dataset.episode_data_index["from"][args.episode_idx].item()
        step = dataset[start_idx]

        ds_state = step["observation.state"]
        if ds_state.shape != (7,):
            raise ValueError(f"Expected 7D Zekeeparm state, got {ds_state.shape}")

        ds_cams = [k[len("observation.images.") :] for k in step if k.startswith("observation.images.")]
        if ds_cams:
            cam_names = ds_cams
        if init_state is None:
            init_state = np.asarray(ds_state, dtype=np.float64)
        if not task_prompt:
            task_prompt = str(step.get("task", ""))

    if not task_prompt:
        raise ValueError("Task prompt is empty; pass --default-prompt or provide a local dataset.")
    if init_state is not None and (init_state.shape != (7,) or not np.all(np.isfinite(init_state))):
        raise ValueError("Expected 7 finite values for --init-state.")

    print(f"robot_type={args.robot_type}, single_arm={single_arm}, camera_type={args.camera_type}")
    print(f"cam_names={cam_names}")
    print(f"prompt={task_prompt}")

    env = RealRobotEnv(
        single_arm=single_arm,
        cam_names=cam_names,
        visual=args.visual,
        camera_type=args.camera_type,
        visual_fps=args.visual_fps,
        robot_type=args.robot_type,
        record_config=args.record_config,
        hw_yaml=args.hw_yaml,
    )
    try:
        env.set_up()
        if init_state is not None:
            input("Press [Enter] to move robot to init joint position: ")
            print("Moving robot to init position (rad):", np.round(init_state, 4))
            env.step(init_state)
            time.sleep(3.0)

        input("Press [Enter] to start synchronous model inference (Ctrl+C to stop): ")

        step_dt = 1.0 / max(float(args.control_frequency), 1e-6)
        interp_steps = max(1, int(args.interp_steps))
        interp_dt = step_dt / interp_steps

        while True:
            observation = env.get_observation()
            if observation is None:
                time.sleep(step_dt)
                continue

            observation["prompt"] = task_prompt

            start_time = time.perf_counter()
            action_chunk = np.asarray(policy.infer(observation)["actions"], dtype=np.float64)
            print(f"model inference time: {(time.perf_counter() - start_time) * 1000:.2f} ms")

            action_chunk = action_chunk[: args.action_horizon]
            state_dim = len(observation["state"])

            if args.interpolation:
                current_state = np.asarray(observation["state"], dtype=np.float64)
                for action in action_chunk:
                    target = action[:state_dim]
                    for interpolated in np.linspace(current_state, target, interp_steps):
                        env.step(interpolated)
                        time.sleep(interp_dt)
                    current_state = target
            else:
                for action in action_chunk:
                    env.step(action[:state_dim])
                    time.sleep(step_dt)
    except KeyboardInterrupt:
        print("KeyboardInterrupt: stopping robot cleanly")
    finally:
        env.stop()


def main(args: Args) -> None:
    logging.info(pformat(asdict(args)))
    if args.policy is None:
        raise ValueError("Please specify policy:checkpoint --policy.config ... --policy.dir ...")

    train_config = _config.get_config(args.policy.config)
    if args.repo_id is not None:
        train_config = dataclasses.replace(
            train_config, data=dataclasses.replace(train_config.data, repo_id=args.repo_id)
        )
    policy = _policy_config.create_trained_policy(train_config, args.policy.dir)
    if args.record:
        policy = _policy.PolicyRecorder(policy, "policy_records")

    dataset = None
    if not args.default_prompt or args.repo_id is not None:
        from lerobot.common.datasets.lerobot_dataset import LeRobotDataset

        dataset = LeRobotDataset(repo_id=train_config.data.repo_id)

    eval_policy(policy, args, dataset=dataset)
    logging.info("End of eval")


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, force=True)
    main(tyro.cli(Args))
