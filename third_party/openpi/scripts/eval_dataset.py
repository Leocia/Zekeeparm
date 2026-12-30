import dataclasses
import logging
import time
from dataclasses import asdict
from pathlib import Path
from pprint import pformat

import matplotlib

matplotlib.use("Agg")  # Set non-interactive backend before importing pyplot.
import matplotlib.pyplot as plt
import numpy as np
import tyro
from lerobot.common.datasets.lerobot_dataset import LeRobotDataset

from openpi.policies import policy as _policy
from openpi.policies import policy_config as _policy_config
from openpi.training import config as _config


@dataclasses.dataclass
class Checkpoint:
    """Load a policy from a trained checkpoint."""

    # Training config name (e.g., "pi05_base_full_zekeep").
    config: str
    # Checkpoint directory (e.g., "checkpoints/pi05_base_full_zekeep/exp/30000").
    dir: str


@dataclasses.dataclass
class Args:
    """Arguments for the eval_dataset script."""

    policy: Checkpoint | None

    # Evaluate a specific episode from the dataset.
    episode_idx: int = 0

    # Optional dataset repo_id override (defaults to config.data.repo_id).
    repo_id: str | None = None

    # Number of actions executed per chunk before re-querying the policy.
    action_horizon: int = 30

    # Output plot path.
    output: str = "eval_dataset.png"

    # Skip interactive Enter prompt.
    no_confirm: bool = False

    default_prompt: str | None = None
    record: bool = False


def eval_policy(
    policy,
    dataset: LeRobotDataset,
    episode_idx: int,
    *,
    action_horizon: int = 30,
    output: str = "eval_dataset.png",
    no_confirm: bool = False,
    default_prompt: str | None = None,
):
    start_idx = dataset.episode_data_index["from"][episode_idx].item()
    step = dataset[start_idx]
    end_idx = dataset.episode_data_index["to"][episode_idx].item()

    cam_names = [
        key[len("observation.images.") :]
        for key in step
        if key.startswith("observation.images.")
    ]
    print(f"cam_names: {cam_names}")

    ground_truth_actions = []
    predicted_actions = []

    if not no_confirm:
        input("Press [Enter] key to start eval dataset: ")

    step_idx = start_idx
    while step_idx < end_idx:
        step = dataset[step_idx]
        images_dict = {cam_name: step[f"observation.images.{cam_name}"] for cam_name in cam_names}
        prompt = step.get("task") or default_prompt or ""

        observation = {
            "state": step["observation.state"],
            "images": images_dict,
            "prompt": prompt,
        }

        start_time = time.time()
        action_chunk = policy.infer(observation)["actions"]
        print(f"policy time: {(time.time() - start_time) * 1000:.2f} ms")

        for action in action_chunk[:action_horizon]:
            if step_idx >= end_idx:
                break
            gt = np.asarray(dataset[step_idx]["action"])
            ground_truth_actions.append(gt)
            predicted_actions.append(np.asarray(action)[: gt.shape[-1]])
            step_idx += 1

    ground_truth_actions = np.asarray(ground_truth_actions)
    predicted_actions = np.asarray(predicted_actions)
    _, n_dims = ground_truth_actions.shape
    print("n_dims:", n_dims)

    fig, axes = plt.subplots(n_dims, 1, figsize=(12, 4 * n_dims), sharex=True)
    fig.suptitle("Ground Truth vs Predicted Actions")
    if n_dims == 1:
        axes = [axes]

    for i in range(n_dims):
        axes[i].plot(ground_truth_actions[:, i], label="Ground Truth", color="blue")
        axes[i].plot(predicted_actions[:, i], label="Predicted", color="red", linestyle="--")
        axes[i].set_ylabel(f"Dim {i + 1}")
        axes[i].legend()

    axes[-1].set_xlabel("Timestep")
    plt.tight_layout()
    out_path = Path(output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_path)
    print(f"Saved evaluation plot to {out_path.resolve()}")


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

    dataset = LeRobotDataset(repo_id=train_config.data.repo_id)
    eval_policy(
        policy,
        dataset,
        args.episode_idx,
        action_horizon=args.action_horizon,
        output=args.output,
        no_confirm=args.no_confirm,
        default_prompt=args.default_prompt,
    )
    logging.info("End of eval")


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, force=True)
    main(tyro.cli(Args))
