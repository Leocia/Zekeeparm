# ACT（IMETA-Robotics/aloha_act）训练与纯 SDK 真机推理

本项目 ACT 策略已切换为基于 `third_party/aloha_act`（来源 `IMETA-Robotics/aloha_act` `humble` 分支）与 `third_party/data_collection`（来源 `IMETA-Robotics/data_collection` `humble` 分支）的完整流程：
- **模型结构**：DETR-VAE + ResNet18（PyTorch），支持 `--temporal_agg` 指数加权时序聚合，客户机 **RTX 4060 Ti 16 GB** 可直接本地训练与推理。
- **数据格式**：统一使用电机弧度制 HDF5（`episode_0.hdf5 ...`），由 `./tools/collect.sh record-h5` 直接录制，或由 `./tools/act.sh convert` 从旧 raw/v3 数据转换。
- **真机控制**：纯 Python SDK 直连 `zekeeparm_SDK.actuator.RebotArm`（无需启动 ROS 2），复用 `src/zekeep_embodied/configs/record.yaml` 双相机（腕部 Orbbec + 全局 C100），加载 `zekeep_hardware.yaml` 电机硬限位，按 `Ctrl+C` 自动失能断开。

---

## 一、环境安装

```bash
bash tools/install_optional.sh openpi  # 共用 ACT、HDF5 数采和 π0.5
./tools/act.sh doctor
```

Linux x86_64 使用 PyTorch 2.7.1+cu128 和 torchvision 0.22.1+cu128。检查 `doctor` 输出的解释器和 `cuda_operation`，实际运算成功时显示 `ok`。独立 ACT 安装可用 `bash tools/install_optional.sh models`。

若下载 ResNet18 权重卡住，提前手动缓存：

```bash
mkdir -p ~/.cache/torch/hub/checkpoints
wget https://download.pytorch.org/models/resnet18-f37072fd.pth \
  -O ~/.cache/torch/hub/checkpoints/resnet18-f37072fd.pth
```

---

## 二、HDF5 数据采集、可视化与回放

### 2.1 纯 Python SDK 主从采集（推荐，无需 ROS 2）

先核对 `third_party/data_collection/cfg/zekeep_master_slave.yaml` 中的 `task_description`、`num_episodes`、`save_rate` 与 `task_name`：

```bash
./tools/collect.sh record-h5
# 或在 third_party/data_collection 目录下按参考仓库原命令运行：
# python -m scripts.record_data config_file=cfg/zekeep_master_slave.yaml
```

录制按键（与参考仓库一致）：`S` 开始本条、`E` 结束并保存、`R` 重录本条、`Q` 退出。

### 2.2 纯 Python SDK 手柄采集直接存 HDF5（无需 ROS 2）

```bash
./tools/collect.sh record-h5-joy
```

### 2.3 若已有旧 `collect.sh record` 原始目录或 LeRobot v3 数据

```bash
./tools/act.sh convert \
  --source_dir data/demonstrations_v1/raw \
  --output_dir data/aloha_act/zekeep_pick_place
```

### 2.4 数据可视化与真机回放

```bash
./tools/collect.sh visualize-h5 --dataset_dir data/aloha_act/zekeep_pick_place --episode_idx 0 --fps 10
./tools/collect.sh replay-h5 --dataset_dir data/aloha_act/zekeep_pick_place --episode_idx 0 --fps 10
```

---

## 三、ACT 训练与离线数据集评估

任务配置在 `third_party/aloha_act/task_config.py`（默认 `zekeep_pick_place`，`state_dim=7`，`camera_names=["cam_right_wrist", "cam_high"]`，`num_episodes=0` 自动识别集数）：

```bash
# 训练（输出到 third_party/aloha_act/output/act_ckpt/act-zekeep_pick_place/）
./tools/act.sh train
# 或自定义超参（与参考仓库 train.sh 一致）：
# ./tools/act.sh train --num_epochs 6000 --chunk_size 30 --batch_size 16 --lr 2e-5

# 离线数据集评估（打印 MSE/RMSE/MAE/R² 并保存 figure.png）
./tools/act.sh eval-dataset --episode_idx 0 --output eval_act_ep0.png
```

同一份 `data/aloha_act/zekeep_pick_place` 的 HDF5 数据也可以直接喂给 π0.5：

```bash
./tools/pi05-model.sh convert data/aloha_act/zekeep_pick_place \
  --repo-id openpi/zekeep_pick_place --fps 10
```

---

## 四、真机推理（纯 Python SDK）

启动前停止 ROS `zekeepcontroller` 等占用串口或相机的程序，人员和电脑远离扫掠范围：

```bash
./tools/act.sh eval-real \
  --ckpt_name policy_best.ckpt \
  --chunk_size 30 \
  --control_rate 10 \
  --temporal_agg
```

也可直接在 `third_party/aloha_act/` 目录下执行 `bash train.sh`、`bash eval_dataset.sh`、`bash eval_real_robot.sh`，与参考仓库完全一致。
