# Zekeeparm (ZK-EM600) PI0.5 算法训练与真机推理教程（同步推理、RTC 异步推理）

> **安全须知**：机械臂真机调试算法存在运动碰撞隐患。上电与运行推理前，人员、电脑及其他障碍物必须保持在机械臂扫掠范围之外，双手随时准备按下急停或切断电源。推理过程中按 `Ctrl+C` 会触发自动失能并断开电机连接。

---

## 零、配置要求、系统架构与全流程速览

### 0.1 OpenPI (π0.5) 显存与 GPU 配置要求

运行 `third_party/openpi` 中的 π0.5 模型需要 NVIDIA GPU，单卡显存需求如下（多卡可通过训练配置中的 `fsdp_devices` 分摊显存，当前脚本支持单机多卡）：

| 运行模式 | 显存需求 | 推荐 GPU 示例 | Zekeeparm 部署定位 |
| :--- | :--- | :--- | :--- |
| **真机 / 离线推理 (Inference)** | `> 8 GB`（实测约 `9084 MiB`） | RTX 4060 Ti (16GB) / RTX 4070 (12GB) / RTX 4090 | 客户机 12GB~16GB 显存可直接本地流畅推理 |
| **LoRA 微调 (Fine-Tuning LoRA)** | `> 22.5 GB` | RTX 4090 (24GB) | 单张 24GB 消费卡可运行 |
| **全参微调 (Fine-Tuning Full)** | `> 70 GB` | A100 (80GB) / H800 (80GB) / RTX PRO 6000 (96GB) | 推荐在 AutoDL 云端完成微调后拉回推理权重 |

> **显存注意**：π0.5 实机加载 JAX 权重并编译 XLA 计算图约占 `9.1 GB` 显存。`8 GB` 显存显卡（如 RTX 4060 / 5060 8GB）运行 GPU 推理会触发显存不足（OOM），真机部署主机应配备 `12 GB` 及以上显存。

### 0.2 Zekeeparm 软硬件适配架构

本项目在 `third_party/openpi`（基于 `IMETA-Robotics/openpi` 的 `imeta_robotics` 分支）中针对 Zekeeparm 六轴机械臂 + 夹爪完成了端到端纯 Python SDK 适配：

- **免 ROS 纯 Python 直连**：Ubuntu 22.04 的 ROS 2 Humble 绑定 Python 3.10，而 OpenPI 要求 `Python >= 3.11`。因此 π0.5 真机推理直接通过 **`zekeeparm_SDK`** 串口桥控制达妙电机（前 6 轴 `POS_VEL` 位置速度模式 + 夹爪 `MIT` 防堵转力矩限幅模式），不经过任何 ROS 2 节点。
- **7 维电机弧度空间**：状态与动作均为 7 维向量 `[joint1, joint2, joint3, joint4, joint5, joint6, gripper]`，数据集转换、训练与真机下发全程统一为 **电机原始弧度（radians）**。
- **双相机零偏差复用**：默认 `camera_type=zekeep` 直接复用数采配置 `src/zekeep_embodied/configs/record.yaml`（全局 `WHEELTEC C100` 映射为 `cam_high`，腕部 `Orbbec` 独立子进程映射为 `cam_right_wrist`），保证推理画面的曝光、白平衡和分辨率与训练数据完全一致；同时兼容 V4L2 固定设备节点（`/dev/cam_*`）和纯 Orbbec SDK 直连。

### 0.3 全流程 7 步命令速览

```text
[1. 环境安装]  bash tools/install_optional.sh openpi && ./tools/pi05-model.sh doctor
      |
[2. 数采录制]  ./tools/collect.sh record-h5                       (生成 episode_*.hdf5, 10Hz, radians)
      |
[3. 格式转换]  ./tools/pi05-model.sh convert data/aloha_act/zekeep_pick_place --repo-id openpi/zekeep_pick_place --fps 10
      |
[4. 归一化量]  ./tools/pi05-model.sh stats --config-name pi05_base_full_zekeep --repo-id openpi/zekeep_pick_place
      |
[5. 全参微调]  ./tools/pi05-model.sh train pi05_base_full_zekeep --exp-name=zekeep_pick_place_v1   (AutoDL 云端)
      |
[6. 离线评估]  ./tools/pi05-model.sh eval-dataset --policy.dir checkpoints/.../30000 --no-confirm  (核验 eval_dataset.png)
      |
[7. 真机推理]  同步验证: ./tools/pi05-model.sh eval-real --policy.dir checkpoints/.../30000
               异步流畅: 终端1 ./tools/pi05-model.sh serve ...  +  终端2 ./tools/pi05-model.sh rtc
```

---

## 一、环境配置

### 1.1 关键源码与脚本路径

OpenPI 源码内置于仓库 `third_party/openpi/`，π0.5 相关核心文件如下：

- 统一封装入口：`tools/pi05-model.sh`（等价入口 `tools/pi05.sh`）
- 数据集转换脚本：`third_party/openpi/examples/zekeeparm/convert_zekeep_to_lerobot.py`
- π0.5 配置定义：`third_party/openpi/src/openpi/training/config.py`
- 纯 SDK 真机环境：`third_party/openpi/scripts/inference_python/real_robot_env.py`、`robot/zekeeparm.py`、`camera/zekeep_camera.py`
- RTC 异步控制脚本：`third_party/openpi/scripts/inference_python/zekeep_inference_rtc.sh`

### 1.2 方式 A：本地客户机一键安装（推荐）

本地已安装 Miniforge（默认 `~/miniforge3`）时，在仓库根目录执行以下命令，自动创建 `Python 3.11` 的 `openpi` 环境并装齐 `OpenPI + LeRobot v2.1 + HDF5 数采 + zekeeparm_SDK` 全部依赖：

```bash
cd ~/Desktop/Zekeeparm

# 国内网络可先开启清华 PyPI 镜像加速
export UV_DEFAULT_INDEX="https://pypi.tuna.tsinghua.edu.cn/simple"

# 一键创建 ~/miniforge3/envs/openpi 并同步依赖
bash tools/install_optional.sh openpi

# 环境与配置文件自检（不连接真机硬件）
./tools/pi05-model.sh doctor
```

当输出的 JSON 中 `openpi`、`openpi_client`、`zekeeparm_SDK` 均为 `"ok"`，且 `jax_devices` 识别出 `cuda:0`（或 `CudaDevice(id=0)`）时，本地环境即准备完毕。

### 1.3 方式 B：云端训练服务器手动创建 Conda + uv 环境

在 AutoDL 等不接机械臂的纯训练服务器上，可单独在 `third_party/openpi` 下通过 Conda + `uv` 安装：

```bash
# 1. 创建 Python 3.11 环境（OpenPI pyproject.toml 要求 requires-python >= 3.11）
conda create -n openpi python=3.11 ffmpeg=7.1.1 -c conda-forge -y
conda activate openpi

# 2. 安装 uv 并同步 OpenPI 依赖
pip install -U pip uv
cd /root/autodl-tmp/Zekeeparm/third_party/openpi
GIT_LFS_SKIP_SMUDGE=1 uv sync --locked
```

若该手动环境后续也要用于连接 Zekeeparm 真机，再补装机械臂 SDK：

```bash
uv pip install pyserial pyyaml motorbridge==0.6.1
uv pip install -e ../../zekeeparm_SDK
```

### 1.4 环境安装常见问题排查

1. **依赖下载速度过慢**：先执行 `export UV_DEFAULT_INDEX="https://pypi.tuna.tsinghua.edu.cn/simple"`，再重新运行 `GIT_LFS_SKIP_SMUDGE=1 uv sync`。
2. **AutoDL 拉取 GitHub 上的 `lerobot` 超时**：OpenPI 锁定 `lerobot` 提交号为 `0cf864870cf29f4738d3ade893e6fd13fbd7cdb5`。先在网络通畅的机器克隆并切换提交后上传到云服务器：
   ```bash
   git clone https://github.com/huggingface/lerobot.git
   cd lerobot && git checkout 0cf864870cf29f4738d3ade893e6fd13fbd7cdb5
   ```
   然后编辑 `third_party/openpi/pyproject.toml` 的 `[tool.uv.sources]`，注释远程 Git 行并改为本地路径：
   ```toml
   [tool.uv.sources]
   openpi-client = { workspace = true }
   # lerobot = { git = "https://github.com/huggingface/lerobot", rev = "0cf864870cf29f4738d3ade893e6fd13fbd7cdb5" }
   lerobot = { path = "/root/autodl-tmp/lerobot" }
   dlimp = { git = "https://github.com/kvablack/dlimp", rev = "ad72ce3a9b414db2185bc0b38461d4101a65477a" }
   ```
   修改后再次执行 `GIT_LFS_SKIP_SMUDGE=1 uv sync`。
3. **解析 LeRobot 视频数据集报 `ffmpeg` 解码异常**：执行 `conda install ffmpeg=7.1.1 -c conda-forge -y`。

---

## 二、数据准备与 PI0.5 全参微调

### 2.0 原始演示数据采集与校验（前置）

使用 `./tools/collect.sh` 录制 HDF5 格式演示轨迹（默认 `save_rate: 10`，双相机 `cam_high` + `cam_right_wrist`，单位为 `radians`）：

```bash
# 1. 检查双相机取流帧率与图像尺寸
./tools/collect.sh camera-check --seconds 5

# 2. 纯 Python SDK 主从遥操采集（[S]开始 / [E]结束保存 / [R]重录 / [Q]退出）
./tools/collect.sh record-h5
# （若使用手柄遥操采集则执行：./tools/collect.sh record-h5-joy）

# 3. 抽检可视化第 0 条轨迹（输出双摄拼接视频与 7 轴状态/动作对比图）
./tools/collect.sh visualize-h5 --dataset_dir data/aloha_act/zekeep_pick_place --episode_idx 0 --fps 10
```

单个抓取/放置任务推荐采集 `50 ~ 120` 条有效轨迹，尽量覆盖目标物在工作台上的常见位置变化。

### 2.1 将数据转换为 LeRobot Dataset（v2.1 版本）

`examples/zekeeparm/convert_zekeep_to_lerobot.py` 会自动检测输入目录类型（`episode_*.hdf5`、旧版 `episode_*/episode.json` 或 `LeRobot v3`），自动校验 JPEG 帧完整性、统一单位为电机弧度 `radians`，并将相机名规范化为 `cam_high` 与 `cam_right_wrist`。

在仓库根目录执行转换：

```bash
./tools/pi05-model.sh convert data/aloha_act/zekeep_pick_place \
  --repo-id openpi/zekeep_pick_place \
  --fps 10
```

（等价原生命令：`cd third_party/openpi && uv run --no-sync examples/zekeeparm/convert_zekeep_to_lerobot.py --config.source-dir ../../data/aloha_act/zekeep_pick_place --config.repo-id openpi/zekeep_pick_place --config.fps 10`。）

常用参数：
- `SOURCE_DIR`（或 `--config.source-dir`）：原始 HDF5 数据所在目录。
- `--repo-id`：保存的 LeRobot v2.1 数据集 ID（格式 `openpi/<任务名>`），默认输出至 `~/.cache/huggingface/lerobot/openpi/<任务名>`（设置 `HF_LEROBOT_HOME` 时输出至 `$HF_LEROBOT_HOME/openpi/<任务名>`）。
- `--fps`：数据集帧率，必须与采集时的 `save_rate` 严格一致（默认 `10`）。
- `--task`：可选，统一覆盖每帧的语言指令文本（不传则自动读取 HDF5 文件头中的 `task` 属性，如 `"把红色方块放入托盘"`）。

### 2.2 检查 PI0.5 训练与推理配置 `src/openpi/training/config.py`

`third_party/openpi/src/openpi/training/config.py` 中为 Zekeeparm 提供了成对的 **π0.5 训练配置** 与 **π0.5 RTC 推理配置**：

| 配置名称 | 用途 | 模型类 (`model`) | 权重来源 |
| :--- | :--- | :--- | :--- |
| `pi05_base_full_zekeep` | 全参微调、计算统计量、离线评估、同步真机推理 | `Pi0Config(pi05=True)` | 预训练底座 `gs://openpi-assets/checkpoints/pi05_base/params` |
| `pi05_rtc_inference_zekeep` | RTC 异步真机推理 WebSocket 服务端 | `Pi0RTCConfig(pi05=True)` | 加载 `pi05_base_full_zekeep` 微调产出的 checkpoint |

`pi05_base_full_zekeep` 完整配置如下（`pi05_rtc_inference_zekeep` 除 `name` 和 `model=pi0_config.Pi0RTCConfig(pi05=True)` 外其余字段完全一致）：

```python
TrainConfig(
    name="pi05_base_full_zekeep",
    model=pi0_config.Pi0Config(pi05=True),
    data=LeRobotAlohaDataConfig(
        repo_id="openpi/zekeep_pick_place",  # 数据集 repo_id
        use_delta_joint_actions=False,       # 直接预测电机绝对弧度，禁用相对增量
        adapt_to_pi=False,                   # 禁用官方 ALOHA 关节空间翻转重映射
        repack_transforms=_transforms.Group(
            inputs=[
                _transforms.RepackTransform(
                    {
                        "images": {
                            "cam_high": "observation.images.cam_high",
                            "cam_right_wrist": "observation.images.cam_right_wrist",
                        },
                        "state": "observation.state",
                        "actions": "action",
                        "prompt": "prompt",
                    }
                )
            ]
        ),
        base_config=DataConfig(
            prompt_from_task=True,           # 自动使用数据集 task 描述作为语言指令
        ),
    ),
    weight_loader=weight_loaders.CheckpointWeightLoader("gs://openpi-assets/checkpoints/pi05_base/params"),
    num_train_steps=30000,
    save_interval=5000,
    keep_period=10000,
    batch_size=32,
    fsdp_devices=1,
),
```

关键字段核对要点：
- **`repo_id` 一致性（必看）**：默认值为 `"openpi/zekeep_pick_place"`。如果换用了新的数据集名（如 `"openpi/place_cube_0101"`），推荐在 `config.py` 中把 `pi05_base_full_zekeep` **和** `pi05_rtc_inference_zekeep` 的 `repo_id` **同步修改为同一名称**。因为推理加载模型时会按配置中的 `repo_id` 去 `<checkpoint>/assets/<repo_id>/norm_stats.json` 查找归一化文件，两边不一致会报找不到文件。
- `"images"`：固定映射 `cam_high` 与 `cam_right_wrist` 两路相机；若相机数量有变动，上述两个配置中的 `"images"` 必须同步增减。
- `num_train_steps=30000`、`save_interval=5000`、`keep_period=10000`：共训练 3 万步（通常 `20000 ~ 30000` 步效果稳定），每 5000 步存盘一次，并永久保留 `10000`、`20000`、`30000` 整万步权重。
- `batch_size=32`、`fsdp_devices=1`：总批大小为 32，单卡设为 `1`；双卡并行分摊显存时将 `fsdp_devices` 改为 `2`。

### 2.3 计算归一化统计量（`norm_stats.json`）

微调前必须先统计数据集 `state` 与 `actions` 的归一化分布参数：

```bash
# 方式 1：仓库根目录快捷命令
./tools/pi05-model.sh stats \
  --config-name pi05_base_full_zekeep \
  --repo-id openpi/zekeep_pick_place

# 方式 2：在 third_party/openpi 目录下直接执行（云端常用）
cd third_party/openpi
uv run --no-sync scripts/compute_norm_stats.py \
  --config-name pi05_base_full_zekeep \
  --repo-id openpi/zekeep_pick_place
```

输出目录结构如下：

```text
third_party/openpi/assets/
└── pi05_base_full_zekeep/
    └── openpi/
        └── zekeep_pick_place/
            └── norm_stats.json
```

### 2.4 启动 PI0.5 全参微调

```bash
# 方式 1：仓库根目录快捷命令（默认自动导出 XLA_PYTHON_CLIENT_MEM_FRACTION=0.9）
./tools/pi05-model.sh train pi05_base_full_zekeep \
  --data.repo-id=openpi/zekeep_pick_place \
  --exp-name=zekeep_pick_place_v1

# 方式 2：在 third_party/openpi 目录下直接执行（云端常用）
cd third_party/openpi
XLA_PYTHON_CLIENT_MEM_FRACTION=0.9 uv run --no-sync scripts/train.py pi05_base_full_zekeep \
  --data.repo-id=openpi/zekeep_pick_place \
  --exp-name=zekeep_pick_place_v1
```

训练产出的 checkpoint 目录结构如下：

```text
third_party/openpi/checkpoints/pi05_base_full_zekeep/zekeep_pick_place_v1/
├── 10000/
├── 20000/
└── 30000/
    ├── _CHECKPOINT_METADATA
    ├── assets/openpi/zekeep_pick_place/norm_stats.json   # 推理必需：自动打包的归一化统计量
    ├── params/                                           # 推理必需：EMA 模型参数（约 12 GB）
    └── train_state/                                      # 仅恢复训练需要：优化器状态（约 29 GB）
```

### 2.5 AutoDL 云服务器微调与 `rclone` 省流回传实战

#### 2.5.1 数据盘扩容与环境变量 `scripts/set_env.sh`

1. **扩容数据盘**：每个完整 checkpoint 约占 **`41 GB`**，租用 AutoDL 实例（推荐 `A100 80GB` / `H800 80GB` / `RTX PRO 6000 96GB`）时将数据盘 `/root/autodl-tmp` 扩容至 **`300 ~ 500 GB`**。
2. **重定向全部缓存到数据盘**：AutoDL 系统盘 `/` 仅 `30 GB`，训练前必须先 `source scripts/set_env.sh`，防止 `pi05_base` 预训练底座模型（默认下载至 `~/.cache/openpi`）或 Arrow 缓存写满系统盘报错 `No space left on device`：

```bash
cd /root/autodl-tmp/Zekeeparm/third_party/openpi
source scripts/set_env.sh
# set_env.sh 自动将以下路径指向 /root/autodl-tmp 下：
#   OPENPI_DATA_HOME   -> /root/autodl-tmp/openpi_base_model/openpi  (pi05_base 预训练权重缓存)
#   HF_LEROBOT_HOME    -> /root/autodl-tmp/lerobot_dataset           (LeRobot v2.1 数据集根目录)
#   HF_DATASETS_CACHE / HF_HOME / XDG_CACHE_HOME                     (HuggingFace 与系统缓存)

uv run --no-sync scripts/compute_norm_stats.py --config-name pi05_base_full_zekeep
XLA_PYTHON_CLIENT_MEM_FRACTION=0.9 uv run --no-sync scripts/train.py pi05_base_full_zekeep --exp-name=zekeep_pick_place_v1
```

#### 2.5.2 使用 `rclone` 互传数据集与推理权重（省去三分之二体积）

1. **首次在本地配置 `rclone` SFTP 端点**：
   ```bash
   sudo apt install -y rclone
   rclone config
   # 依次输入: n -> 名称填 autodl -> 类型选 sftp -> 填 host / user(root) / port / 选择 y 输入密码 -> q 保存
   ```
   （后续实例重启导致 host 或端口变化时，在命令行用 `--sftp-host` 和 `--sftp-port` 直接覆盖即可。）

2. **将本地转换好的 LeRobot v2.1 数据集上传到 AutoDL**：
   ```bash
   rclone copy ~/.cache/huggingface/lerobot/openpi/zekeep_pick_place/ \
     autodl:/root/autodl-tmp/lerobot_dataset/openpi/zekeep_pick_place/ \
     -P --transfers 8 \
     --sftp-host connect.westd.seetacloud.com --sftp-user root --sftp-port 45696
   ```

3. **训练完成后只拉取推理必需文件回本地客户机（跳过 29GB `train_state`）**：
   真机推理与离线评估只读取 `<step>/params/` 与 `<step>/assets/`，附加 `--exclude "train_state/**"` 可将单个 checkpoint 传输量从 `41 GB` 降至约 `12 GB`：
   ```bash
   mkdir -p ~/Desktop/Zekeeparm/third_party/openpi/checkpoints/pi05_base_full_zekeep/zekeep_pick_place_v1/30000

   rclone copy \
     autodl:/root/autodl-tmp/Zekeeparm/third_party/openpi/checkpoints/pi05_base_full_zekeep/zekeep_pick_place_v1/30000/ \
     ~/Desktop/Zekeeparm/third_party/openpi/checkpoints/pi05_base_full_zekeep/zekeep_pick_place_v1/30000/ \
     --exclude "train_state/**" \
     -P --transfers 8 \
     --sftp-host connect.westd.seetacloud.com --sftp-user root --sftp-port 45696
   ```

---

## 三、模型评估与真机推理部署

### 3.1 离线数据集评估（推荐直接在训练机出图验货）

`scripts/eval_dataset.py` 内置无头渲染（`matplotlib.use("Agg")`），无需桌面环境，对单条轨迹（约 170 帧，`action_horizon=30`）仅调用 6 次推理即可生成 `eval_dataset.png`。**推荐先在 AutoDL 训练机上跑出曲线图确认收敛后，再往本地拉权重**。

#### 场景 A：训练结束后在训练机（或本地 12GB+ 客户机）GPU 上运行（数秒完成）

```bash
# 在 AutoDL 训练机执行：
cd /root/autodl-tmp/Zekeeparm/third_party/openpi
source scripts/set_env.sh
uv run --no-sync scripts/eval_dataset.py policy:checkpoint \
  --policy.config=pi05_base_full_zekeep \
  --policy.dir=checkpoints/pi05_base_full_zekeep/zekeep_pick_place_v1/30000 \
  --repo-id=openpi/zekeep_pick_place \
  --episode-idx=0 \
  --no-confirm \
  --output=eval_dataset.png

# 若已在本地客户机就位，可直接用仓库快捷命令：
./tools/pi05-model.sh eval-dataset \
  --policy.config pi05_base_full_zekeep \
  --policy.dir checkpoints/pi05_base_full_zekeep/zekeep_pick_place_v1/30000 \
  --repo-id openpi/zekeep_pick_place \
  --episode-idx 0 \
  --no-confirm \
  --output eval_dataset.png
```

#### 场景 B：训练仍在进行中，用训练机 CPU 评估已存出的中间步（如 `10000` / `20000` 步）

单卡训练默认占用 90% 显存，新开一个 SSH 终端强制指定 `JAX_PLATFORMS=cpu` 即可在不抢占任何 GPU 显存的前提下跑完 6 次推理（约 1~3 分钟出图）：

```bash
cd /root/autodl-tmp/Zekeeparm/third_party/openpi
source scripts/set_env.sh
JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES="" uv run --no-sync scripts/eval_dataset.py policy:checkpoint \
  --policy.config=pi05_base_full_zekeep \
  --policy.dir=checkpoints/pi05_base_full_zekeep/zekeep_pick_place_v1/20000 \
  --repo-id=openpi/zekeep_pick_place \
  --episode-idx=0 \
  --no-confirm \
  --output=eval_dataset_20k.png
```

#### 曲线判读标准
打开生成的 `eval_dataset.png`，图中自上而下依次为 `Dim 1 ~ Dim 7`（`joint1..joint6` 关节弧度 + `gripper` 夹爪弧度）：
- 蓝色实线 `Ground Truth` 为采集的真实动作，红色虚线 `Predicted` 为 π0.5 预测动作。
- 7 个维度的红色虚线走势、幅值及夹爪开合时机与蓝色实线紧密贴合、无持续偏移或异常跳变，即代表训练成功，可上真机部署。

---

### 3.2 真机部署前硬件与相机核查（Ubuntu 22.04 纯 Python SDK）

上机运行前依次确认以下 3 项：

1. **清空设备占用**：关闭所有 ROS 驱动（`zekeepcontroller`）、数采进程（`collect.sh`）、网页端或 `qv4l2` 相机预览窗口，防止串口或摄像头被独占。
2. **核对达妙电机串口桥路径**：检查 `zekeeparm_SDK/config/rebotarm_dm.yaml` 中的 `channel` 是否与 `ls -l /dev/serial/by-id/` 一致：
   ```yaml
   channel: /dev/serial/by-id/<实际设备名>
   rate: 500
   ```
3. **核对双相机取流（默认模式无需改代码）**：
   - **默认模式（`camera_type=zekeep`，推荐）**：自动读取 `src/zekeep_embodied/configs/record.yaml`（`global` C100 -> `cam_high`，`wrist` Orbbec -> `cam_right_wrist`），先执行一次取流检测确认双路帧率正常：
     ```bash
     ./tools/collect.sh camera-check --seconds 5
     ```
   - **备选模式 1（免驱 USB 相机固定节点 `camera_type=v4l2`）**：执行 `./tools/pi05-model.sh bind-cameras` 按抓拍图绑定 `/dev/cam_high` 与 `/dev/cam_right_wrist`，再用 `uv run --no-sync scripts/inference_python/camera/v4l2_camera.py /dev/cam_high` 验证。
   - **备选模式 2（纯奥比中光序列号直连 `camera_type=orbbec`）**：在 `openpi` 环境安装 `pyorbbecsdk` whl 包，运行 `uv run --no-sync scripts/inference_python/utils/list_orbbc_serial.py` 查询序列号并写入 `scripts/inference_python/real_robot_env.py` 的 `Orbbec_CAMERA_SERIALS`。

---

### 3.3 真机推理方式一：同步推理（Synchronous Inference）

同步推理在单进程中顺序执行「采集当前帧观测 -> π0.5 推理 30 步动作块 -> 按 `10 Hz` 逐步下发执行 -> 动作块走完后再采下一帧推理」。逻辑最直观，适合**首次上机检验运动方向、工作空间与夹爪闭合点是否准确**；但在每个动作块交界处会有一次等待模型推理的短暂顿挫。

```bash
cd ~/Desktop/Zekeeparm

./tools/pi05-model.sh eval-real \
  --policy.config pi05_base_full_zekeep \
  --policy.dir checkpoints/pi05_base_full_zekeep/zekeep_pick_place_v1/30000 \
  --default-prompt "把红色方块放入托盘" \
  --control-frequency 10
```

可选附加参数：
- `--repo-id openpi/zekeep_pick_place --episode-idx 0`：启动时从本地数据集第 0 条轨迹读取初始关节姿态（先平滑归位）与任务提示词。
- `--action-horizon 30`：每次推理后连续执行的步数（`10 Hz` 下 30 步为 3 秒）。
- `--visual`：打开 Rerun 实时可视化窗口。

---

### 3.4 真机推理方式二：RTC 异步推理（Real-Time Chunking，实机主力推荐）

RTC 异步推理拆分为**「WebSocket 策略服务端 + 高频插值异步控制客户端」**两个终端进程：
- **服务端**使用 `pi05_rtc_inference_zekeep`（`Pi0RTCConfig(pi05=True)`），在生成新动作块时以前一动作块尚未执行完的前缀作为引导约束（Prefix Guidance），保证推理延迟期间新旧轨迹无缝对齐；**无需重新训练，直接加载 `pi05_base_full_zekeep` 训出的同一个 checkpoint 目录**。
- **客户端**后台线程以 `4 Hz` 持续异步拉取新动作块，前台控制线程以 `10 Hz` 基础步频、`100 Hz` 线性细分插值向达妙电机连续下发平滑指令，彻底消除块切换停顿。

#### 步骤 1：终端 1 启动 PI0.5 RTC 策略服务端

```bash
cd ~/Desktop/Zekeeparm

./tools/pi05-model.sh serve \
  --policy.config pi05_rtc_inference_zekeep \
  --policy.dir checkpoints/pi05_base_full_zekeep/zekeep_pick_place_v1/30000 \
  --port 8000
```

等待终端 1 加载完权重并显示监听 `8000` 端口就绪后，再启动终端 2。

#### 步骤 2：终端 2 启动 RTC 异步控制客户端

```bash
cd ~/Desktop/Zekeeparm

PROMPT="把红色方块放入托盘" \
CONTROL_FREQUENCY=10 \
INTERP_FREQUENCY=100 \
./tools/pi05-model.sh rtc
```

#### RTC 参数含义与平顺度调优速查表

底层脚本为 `third_party/openpi/scripts/inference_python/zekeep_inference_rtc.sh`，所有参数均可通过环境变量覆盖：

| 环境变量 | 默认值 | 物理含义与调参方向 |
| :--- | :--- | :--- |
| `PROMPT` | `"把红色方块放入托盘"` | 语言指令，保持与训练数据的 `task` 一致 |
| `CAMERA_TYPE` | `zekeep` | 相机后端：`zekeep`（复用 `record.yaml`）/ `v4l2` / `orbbec` |
| `CONTROL_FREQUENCY` | `10` | 基础动作步控制频率（Hz），**必须等于训练数据的 `fps`**（30Hz 数据集改为 `30`） |
| `INTERP_STEPS` | `10` | 相邻两个动作步之间的插值细分数 |
| `INTERP_FREQUENCY` | `100` | 底层电机控制频率（Hz），保持等于 `CONTROL_FREQUENCY × INTERP_STEPS` |
| `INFERENCE_RATE` | `4` | 后台异步请求服务端推理的频率（Hz） |
| `RTC_MODEL_CHUNK_SIZE` | `50` | π0.5 模型单次推理输出的原始动作序列长度 |
| `CHUNK_SIZE` | `30` | 客户端截取入队的有效动作块长度 |
| `RTC_EXECUTE_HORIZON` | `8` | 相邻两次异步推理之间计划推进执行的动作步数 |
| `LATENCY_K` | `8` | 估计的单次推理延迟折算步数（`延迟秒数 × CONTROL_FREQUENCY`）。`10 Hz` 下若本地显卡单次推理约 `150~200 ms`，调小至 `2 ~ 4` 响应更跟手；推理较慢出现回退顿挫时调大至 `5 ~ 8` |
| `RTC_MAX_GUIDANCE_WEIGHT` | `0.3` | RTC 前缀对齐引导权重。块切换处有肉眼可见跳变时上调至 `0.4 ~ 0.6`；轨迹过于粘滞迟钝时下调至 `0.15 ~ 0.25` |
| `MIN_SMOOTH_STEPS` | `8` | 客户端跨块混合平滑的最小步数，高频微抖时可设为 `6 ~ 10` |
| `INIT_STATE` | 空（原地起步） | 可传入空格分隔的 7 维初始弧度（如 `"0 -0.7 -0.7 0.6 0 0 0.8"`），启动后先平滑移至该位姿 |
| `VISUAL` | `false` | 设为 `true` 开启 Rerun 实时可视化；正式运行时保持 `false` 降低延迟 |

`10 Hz` 数据集 + 本地 16GB 显卡（单次推理约 `150 ms`）推荐精细调优启动命令：

```bash
PROMPT="把红色方块放入托盘" \
CONTROL_FREQUENCY=10 \
INTERP_STEPS=10 \
INTERP_FREQUENCY=100 \
LATENCY_K=3 \
RTC_EXECUTE_HORIZON=5 \
RTC_MAX_GUIDANCE_WEIGHT=0.4 \
MIN_SMOOTH_STEPS=6 \
./tools/pi05-model.sh rtc
```

---

## 四、常见故障排查（FAQ）

1. **启动 `serve` 或 `eval-real` 报 XLA / CUDA 显存不足（OOM）**
   - 用 `nvidia-smi` 检查是否有其他进程占用显存（π0.5 推理需约 `9.1 GB`，主机显卡需 `>= 12 GB`）。
   - 启动时限制 JAX 预分配上限：`XLA_PYTHON_CLIENT_MEM_FRACTION=0.8 ./tools/pi05-model.sh serve ...`。

2. **加载 checkpoint 时报 `FileNotFoundError: .../norm_stats.json`**
   - 检查 `<step>/assets/<repo_id>/norm_stats.json` 是否已随 checkpoint 一起拉回本地。
   - 检查 `src/openpi/training/config.py` 中 `pi05_base_full_zekeep` 与 `pi05_rtc_inference_zekeep` 的 `repo_id` 是否与训练时的 `--data.repo-id` 完全一致。

3. **真机执行动作明显快放或慢放**
   - `CONTROL_FREQUENCY` 与采集 HDF5 的 `save_rate`（及 `convert --fps`）不一致。默认 `10 Hz` 数采对应 `CONTROL_FREQUENCY=10`、`INTERP_FREQUENCY=100`。

4. **串口打开失败或某路相机报 `has not produced a frame`**
   - 执行 `ps aux | grep -E "ros2|zekeep|record_data|orbbec"` 清理后台残留的驱动或 `orbbec_worker` 进程；重新插拔 USB 后先用 `./tools/collect.sh camera-check --seconds 5` 验证双摄帧率恢复正常。
