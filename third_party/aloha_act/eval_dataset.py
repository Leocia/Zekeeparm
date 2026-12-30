"""Zekeeparm ACT 离线评估。"""

import argparse
import os
import torch
import pickle
import time
import numpy as np
from collections import deque
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from sklearn.metrics import mean_squared_error, mean_absolute_error, r2_score
import h5py
import cv2

from policy import load_model
from utils import get_image
from task_config import TASK_CONFIGS

def load_hdf5(dataset_path):
  """Load eposide data from hdf5 file"""
  if not os.path.isfile(dataset_path):
    raise FileNotFoundError(f"Dataset file {dataset_path} not found.")

  with h5py.File(dataset_path, 'r') as root:
    # observation
    joint_position = root['/observation/state'][()]
    
    image_dict = dict()
    images_grp = root['/observation/images/']
    for cam_name in images_grp.keys():
        img_bytes_seq = images_grp[cam_name][()]
        # img_bytes_seq 可能是一个包含多帧字节的 NumPy 数组
        frames = []
        for frame_bytes in img_bytes_seq:
            buf = np.frombuffer(frame_bytes, dtype=np.uint8)
            img_bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            if img_bgr is None:
                raise ValueError(f"Failed to decode frame from camera '{cam_name}'.")
            frames.append(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB))
        image_dict[cam_name] = frames
    
    # action
    action = root['/action'][()]
    
  return joint_position, image_dict, action
  
def model_inference(args, policy):
  ckpt_dir = os.path.abspath(args['ckpt_dir']) # 取绝对路径
  stats_path = os.path.join(ckpt_dir, 'dataset_stats.pkl')
  with open(stats_path, 'rb') as f:
    stats = pickle.load(f)

  # 输入数据预处理
  pre_process = lambda s_qpos: (s_qpos - stats['qpos_mean']) / stats['qpos_std']
  # 将模型输出的动作转换回原始尺度
  post_process = lambda a: a * stats['action_std'] + stats['action_mean']

  # 设置查询频率
  query_frequency = args['chunk_size']
  temporal_agg = args['temporal_agg']
  task_name = args['task_name']

  # load hdf5 dataset
  dataset_dir = args.get('dataset_dir') or TASK_CONFIGS[task_name]["dataset_dir"]
  camera_names = TASK_CONFIGS[task_name]["camera_names"]
  dataset_path = os.path.join(dataset_dir, f"episode_{args['episode_idx']}.hdf5")
  joint_position, image_dict, ground_truth_action = load_hdf5(dataset_path)
  if joint_position.ndim != 2 or joint_position.shape[1] != 7 or ground_truth_action.shape != joint_position.shape:
      raise ValueError("Expected matching [T, 7] state and action arrays.")
  max_timesteps = len(joint_position)
  print(f"dataset timesteps: {max_timesteps}")
  
  if temporal_agg:
      # 如果使用时间聚合，则每步查询一次
      query_frequency = 1
      # 保存原始的查询数量
      num_queries = args['chunk_size']

      # 使用双端队列来存储历史预测的动作序列
      # maxlen 参数自动管理队列大小，当队列满时，最老的元素会被自动移除
      action_queue = deque(maxlen=num_queries) # maxlen 设置为预测序列的长度
      
  if not args.get('no_confirm', False):
    input("Press [Enter] key to start eval dataset):")
  
  t = 0
  ground_truth_actions = []
  predicted_actions = []

  with torch.inference_mode():
    while t < max_timesteps:
        start_time = time.time()
        
        ### process qpos and image_list
        qpos = pre_process(joint_position[t])
        qpos = torch.from_numpy(qpos).float().cuda().unsqueeze(0)

        image_list = []
        for cam_name in camera_names:
          image_list.append(image_dict[cam_name][t])
        curr_image = get_image(image_list) # shape: (1, num_cameras, C, H, W)

        ### query policy
        # query_frequency间隔推理一次输出 动作快
        if t % query_frequency == 0:
            time1 = time.time()
            all_actions = policy(qpos, curr_image)
            print(f"policy time: {(time.time() - time1) * 1000}")
            # 将本次推理得到的整个动作序列（或其张量）加入队列
            # 这里可以选择只存 CPU 张量以节省 GPU 内存，使用时再 .cuda()
            if temporal_agg:
              action_queue.append(all_actions.cpu()) 

        if temporal_agg:
            # 从队列中收集所有历史预测
            # 队列中的每个元素都是一个完整的预测序列 (num_queries, action_dim)
            actions_for_curr_step = []
            # 计算每个历史预测在当前时间步 t 应该贡献哪个动作
            # 例如，10步前的预测，其第10个动作对应当前t
            for i, past_actions in enumerate(action_queue):
                past_actions = past_actions.cuda() # 移动到 GPU
                time_offset = len(action_queue) - 1 - i # 距离现在的时间步数
                if time_offset < past_actions.shape[1]: # 确保索引有效
                    actions_for_curr_step.append(past_actions[0, time_offset]) # 取 batch 0, 对应时间步的动作

            if actions_for_curr_step:
                actions_for_curr_step = torch.stack(actions_for_curr_step) # shape: (num_history, action_dim)

                # 计算指数衰减权重 (权重数量等于队列中的历史预测数量)
                k = 0.01
                exp_weights = np.exp(-k * np.arange(len(actions_for_curr_step)))
                exp_weights = exp_weights / exp_weights.sum()
                exp_weights = torch.from_numpy(exp_weights).cuda().unsqueeze(dim=1)

                raw_action = (actions_for_curr_step * exp_weights).sum(dim=0, keepdim=True)
            else:
                # 队列为空的边缘情况，通常不会发生
                # raw_action = torch.zeros(1, state_dim).cuda()
                print("action_queue is empty")
                time.sleep(0.01)
                continue

        else:
            # 如果不使用时间聚合，直接选择当前时间步对应的动作
            raw_action = all_actions[:, t % query_frequency]

        ### post-process actions
        raw_action = raw_action.squeeze(0).cpu().numpy()
        action = post_process(raw_action)
        
        ground_truth_actions.append(ground_truth_action[t])
        predicted_actions.append(action)
        
        # 计算耗时
        end_time = time.time()
        print(f"inference time: {(end_time - start_time)*1000} ms")
        
        t += 1
        time.sleep(0.01)
        
  ground_truth_actions = np.array(ground_truth_actions)
  predicted_actions = np.array(predicted_actions)
  
  # 1. MSE 和 RMSE
  mse = mean_squared_error(ground_truth_actions, predicted_actions)
  rmse = np.sqrt(mse)

  # 2. MAE
  mae = mean_absolute_error(ground_truth_actions, predicted_actions)

  # 3. r2 决定系数（multioutput='uniform_average' 表示所有维度平均）
  r2 = r2_score(ground_truth_actions, predicted_actions, multioutput='uniform_average')

  print(f"MSE:  {mse:.6f}")
  print(f"RMSE: {rmse:.6f}")
  print(f"MAE:  {mae:.6f}")
  print(f"R²:   {r2:.6f}")

  # Get the number of timesteps and action dimensions
  n_timesteps, n_dims = ground_truth_actions.shape

  # Create a figure with subplots for each action dimension
  fig, axes = plt.subplots(n_dims, 1, figsize=(12, 4*n_dims), sharex=True)
  fig.suptitle('Ground Truth vs Predicted Actions')

  # Plot each dimension
  for i in range(n_dims):
      ax = axes[i] if n_dims > 1 else axes

      ax.plot(ground_truth_actions[:, i], label='Ground Truth', color='blue')
      ax.plot(predicted_actions[:, i], label='Predicted', color='red', linestyle='--')
      ax.set_ylabel(f'Dim {i+1}')
      ax.legend()

  # Set common x-label
  axes[-1].set_xlabel('Timestep')

  plt.tight_layout()
  output_path = args.get('output') or 'figure.png'
  plt.savefig(output_path)
  plt.close()
  print(f"Saved evaluation figure to {os.path.abspath(output_path)}")

def init_arguments():
  parser = argparse.ArgumentParser()
  parser.add_argument("--task_name", choices=TASK_CONFIGS, required=True)
  parser.add_argument('--ckpt_dir', action='store', type=str, help='ckpt_dir', required=True)
  parser.add_argument('--ckpt_name', action='store', type=str, help='ckpt_name', default='policy_best.ckpt', required=False)
  parser.add_argument("--policy_class", choices=["ACT"], default="ACT")
  parser.add_argument('--seed', action='store', type=int, help='seed', default=0, required=False)
  parser.add_argument('--control_rate', action='store', type=int, help='publish_rate',
                        default=10, required=False)
  
  # for ACT policy
  # VAE中的KL权重
  parser.add_argument('--kl_weight', action='store', type=int, help='KL Weight', default=10, required=False)
  # 动作块的长度
  parser.add_argument('--chunk_size', action='store', type=int, help='chunk_size', default=30, required=False)
  # transformer的encoder输入维度
  parser.add_argument('--hidden_dim', action='store', type=int, help='hidden_dim', default=512, required=False)
  # transformer 前馈网络FFN的维度
  parser.add_argument('--dim_feedforward', action='store', type=int, help='dim_feedforward', default=3200, required=False)
  parser.add_argument('--enc_layers', action='store', type=int, help='enc_layers', default=4, required=False)
  parser.add_argument('--dec_layers', action='store', type=int, help='dec_layers', default=7, required=False)
  parser.add_argument('--nheads', action='store', type=int, help='nheads', default=8, required=False)
  parser.add_argument('--backbone', action='store', type=str, help='backbone', default='resnet18', required=False)
  # 时序聚合 
  parser.add_argument('--temporal_agg', action='store_true')
  parser.add_argument('--dataset_dir', action='store', type=str, default=None, required=False)
  parser.add_argument('--episode_idx', action='store', type=int, default=0, required=False)
  parser.add_argument('--output', action='store', type=str, default='figure.png', required=False)
  parser.add_argument('--no_confirm', action='store_true')
  
  args = vars(parser.parse_args())
  print(f"args: {args}")

  return args
  
if __name__ == '__main__':
  # 1. init arguments
  args = init_arguments()
  # 2. load trained model
  policy = load_model(args)
  # 3. inference
  model_inference(args, policy)