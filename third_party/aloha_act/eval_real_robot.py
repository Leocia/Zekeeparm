"""
eval your trained act model in real robot arm (pure Python SDK for Zekeeparm).

example:
  python3 eval_real_robot.py \
    --task_name zekeep_pick_place \
    --ckpt_dir output/act_ckpt/act-zekeep_pick_place/ \
    --ckpt_name policy_best.ckpt \
    --policy_class ACT \
    --chunk_size 30 \
    --control_rate 10 \
    --seed 0 \
    --temporal_agg
"""

import argparse
from collections import deque
import os
import pickle
import time

from einops import rearrange
import numpy as np
import torch

from policy import ACTPolicy, CNNMLPPolicy
from real_robot_env import RealRobotEnv
from task_config import TASK_CONFIGS
from utils import set_seed


def make_policy(policy_class, policy_config):
    """根据策略类别创建策略对象"""
    if policy_class == "ACT":
        policy = ACTPolicy(policy_config)
    elif policy_class == "CNNMLP":
        policy = CNNMLPPolicy(policy_config)
    else:
        raise NotImplementedError
    return policy


def load_model(args):
    set_seed(args["seed"])

    task_name = args["task_name"]
    task_config = TASK_CONFIGS[task_name]
    camera_names = task_config["camera_names"]
    state_dim = task_config["state_dim"]

    policy_class = args["policy_class"]
    if policy_class == "ACT":
        policy_config = {
            "num_queries": args["chunk_size"],
            "kl_weight": args["kl_weight"],
            "hidden_dim": args["hidden_dim"],
            "dim_feedforward": args["dim_feedforward"],
            "backbone": args["backbone"],
            "enc_layers": args["enc_layers"],
            "dec_layers": args["dec_layers"],
            "nheads": args["nheads"],
            "camera_names": camera_names,
            "state_dim": state_dim,
        }
    elif policy_class == "CNNMLP":
        policy_config = {
            "lr": args.get("lr", 1e-5),
            "backbone": args["backbone"],
            "num_queries": 1,
            "camera_names": camera_names,
        }
    else:
        raise NotImplementedError

    policy = make_policy(policy_class, policy_config)
    ckpt_dir = os.path.abspath(args["ckpt_dir"])
    ckpt_path = os.path.join(ckpt_dir, args["ckpt_name"])
    loading_status = policy.load_state_dict(torch.load(ckpt_path))
    if not loading_status:
        raise ValueError("Failed to load policy model parameters, ckpt path not exist")

    policy.cuda()
    policy.eval()
    print(f"Loaded: {ckpt_path}")
    return policy


def get_image(image_list: list):
    """获取当前时间步的相机图像，并转换为模型输入格式 (1, num_cameras, C, H, W)"""
    curr_images = []
    for image in image_list:
        curr_image = rearrange(image, "h w c -> c h w")
        curr_images.append(curr_image)
    curr_image = np.stack(curr_images, axis=0)
    curr_image = torch.from_numpy(curr_image / 255.0).float().cuda()
    curr_image = curr_image.unsqueeze(0)
    return curr_image


def model_inference(args, policy, env: RealRobotEnv):
    ckpt_dir = os.path.abspath(args["ckpt_dir"])
    stats_path = os.path.join(ckpt_dir, "dataset_stats.pkl")
    with open(stats_path, "rb") as f:
        stats = pickle.load(f)

    pre_process = lambda s_qpos: (s_qpos - stats["qpos_mean"]) / stats["qpos_std"]
    post_process = lambda a: a * stats["action_std"] + stats["action_mean"]

    query_frequency = args["chunk_size"]
    temporal_agg = args["temporal_agg"]
    if temporal_agg:
        query_frequency = 1
        num_queries = args["chunk_size"]
        action_queue = deque(maxlen=num_queries)

    if args.get("init_state"):
        init_position = np.asarray(args["init_state"], dtype=np.float64)
        input("Press key [enter] to move robot to init pose: ")
        print("Moving robot to init pose (rad):", np.round(init_position, 4))
        env.step(init_position)
        time.sleep(3.0)

    input("Press key [enter] to start model inference (Ctrl+C to stop): ")

    t = 0
    period = 1.0 / max(float(args["control_rate"]), 1e-6)
    all_actions = None
    try:
        with torch.inference_mode():
            while True:
                start_time = time.perf_counter()
                observation = env.get_observation()
                if observation is None:
                    time.sleep(period)
                    continue

                qpos = pre_process(observation["state"])
                qpos = torch.from_numpy(qpos).float().cuda().unsqueeze(0)
                curr_image = get_image(observation["images"])

                if args["policy_class"] == "ACT":
                    if t % query_frequency == 0:
                        time1 = time.perf_counter()
                        all_actions = policy(qpos, curr_image)
                        print(f"policy time: {(time.perf_counter() - time1) * 1000:.2f} ms")
                        if temporal_agg:
                            action_queue.append(all_actions.cpu())

                    if temporal_agg:
                        actions_for_curr_step = []
                        for i, past_actions in enumerate(action_queue):
                            past_actions = past_actions.cuda()
                            time_offset = len(action_queue) - 1 - i
                            if time_offset < past_actions.shape[1]:
                                actions_for_curr_step.append(past_actions[0, time_offset])

                        if actions_for_curr_step:
                            actions_for_curr_step = torch.stack(actions_for_curr_step)
                            k = 0.01
                            exp_weights = np.exp(-k * np.arange(len(actions_for_curr_step)))
                            exp_weights = exp_weights / exp_weights.sum()
                            exp_weights = torch.from_numpy(exp_weights).cuda().unsqueeze(dim=1)
                            raw_action = (actions_for_curr_step * exp_weights).sum(dim=0, keepdim=True)
                        else:
                            print("action_queue is empty")
                            time.sleep(period)
                            continue
                    else:
                        raw_action = all_actions[:, t % query_frequency]
                elif args["policy_class"] == "CNNMLP":
                    raw_action = policy(qpos, curr_image)
                else:
                    raise NotImplementedError

                raw_action = raw_action.squeeze(0).cpu().numpy()
                target_qpos = post_process(raw_action)
                env.step(target_qpos)
                t += 1

                elapsed = time.perf_counter() - start_time
                if elapsed * 1000.0 > 50.0:
                    print(f"delay inference time: {elapsed * 1000.0:.2f} ms")
                sleep_s = period - elapsed
                if sleep_s > 0:
                    time.sleep(sleep_s)
    except KeyboardInterrupt:
        print("KeyboardInterrupt: stopping robot cleanly")
    finally:
        env.stop()


def init_arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument("--task_name", action="store", type=str, help="task_name", required=True)
    parser.add_argument("--ckpt_dir", action="store", type=str, help="ckpt_dir", required=True)
    parser.add_argument("--ckpt_name", action="store", type=str, help="ckpt_name", default="policy_best.ckpt")
    parser.add_argument("--policy_class", action="store", type=str, help="policy_class, capitalize", default="ACT")
    parser.add_argument("--seed", action="store", type=int, help="seed", default=0)
    parser.add_argument("--control_rate", action="store", type=float, help="control frequency (Hz)", default=10.0)

    # for ACT policy
    parser.add_argument("--kl_weight", action="store", type=int, help="KL Weight", default=10)
    parser.add_argument("--chunk_size", action="store", type=int, help="chunk_size", default=30)
    parser.add_argument("--hidden_dim", action="store", type=int, help="hidden_dim", default=512)
    parser.add_argument("--dim_feedforward", action="store", type=int, help="dim_feedforward", default=3200)
    parser.add_argument("--enc_layers", action="store", type=int, help="enc_layers", default=4)
    parser.add_argument("--dec_layers", action="store", type=int, help="dec_layers", default=7)
    parser.add_argument("--nheads", action="store", type=int, help="nheads", default=8)
    parser.add_argument("--backbone", action="store", type=str, help="backbone", default="resnet18")
    parser.add_argument("--temporal_agg", action="store_true")

    # Zekeeparm SDK / camera options
    parser.add_argument("--record_config", action="store", type=str, default=None)
    parser.add_argument("--hw_yaml", action="store", type=str, default=None)
    parser.add_argument("--init_state", nargs="*", type=float, default=None, help="Optional 7D init pose (rad)")

    args = vars(parser.parse_args())
    print(f"args: {args}")
    return args


if __name__ == "__main__":
    args = init_arguments()
    policy = load_model(args)
    env = RealRobotEnv(args)
    model_inference(args, policy, env)
