# 选装模块

在项目根目录联网安装。系统准备、环境路径和各模块的依赖清单见[安装指南](INSTALL_PORTABLE.md)。
`bash setup.sh all` 已安装 `ros`、`vision` 和 `openpi`。其中 `openpi` 同时提供 HDF5 数采、ACT 和 π0 / π0.5 的依赖。

## 按功能选择

| 使用场景 | 安装入口或模块组合 |
| --- | --- |
| ROS 驱动、MoveIt、拖动示教、手柄和普通网页 | `bash setup.sh ros` |
| 相机、标定和 YOLOE 检测 | `bash setup.sh vision`。通过 ROS 做视觉跟随时同时安装 `ros`。 |
| SDK 或网页上的 YOLO＋GraspNet 抓取 | 先装 `vision`。网页抓取还需 `ros`。GraspNet 的源码、CUDA 扩展和权重按[第三方说明](../third_party/README.md)准备。 |
| 独立 LeRobot 主从遥操作和舵机工具 | `bash setup.sh teleop` |
| 轻量 HDF5 数采 | `bash tools/install_optional.sh collect`。腕部 Orbbec 取流需 `vision`，通过 ROS 话题采集需 `ros`。 |
| 独立 ACT 训练与推理 | `bash tools/install_optional.sh models`，含 HDF5 数采。 |
| HDF5 数采、ACT 和 π0 / π0.5 | `bash tools/install_optional.sh openpi`。真机策略执行另备匹配的权重、双相机和设备标定。 |
| ROS MuJoCo | 先装 `ros`，再运行 `bash tools/install_optional.sh sim`。 |
| 独立网页仿真 | `bash tools/install_optional.sh web-sim` |

`tools/install_optional.sh` 使用已准备的系统依赖和 Conda。各安装入口均可在断开设备时执行。

## 独立数采环境

准备 Conda 和系统包 `git`、`ffmpeg`、`build-essential`。使用腕部 Orbbec 时安装 `vision`。选择 ROS 采集时安装 `ros`。
只做离线数据检查/打包时，可仅安装 `collect`。

```bash
bash tools/install_optional.sh collect
```

`embodied` 环境使用独立的采集依赖。相机进程仍使用 `zekeeparm`，ROS 策略端保留 ROS 环境。
安装后先填写 `src/zekeep_embodied/configs/record.yaml` 的任务、设备路径、非空 `installation_id` 和工作区域；
新设备默认未确认，现场核验后再将 `workspace.confirmed` 设为 `true`。
相机解释器优先使用 `ZKEEP_VISION_PYTHON`，未设置或为空时使用 YAML 中的 `cameras.wrist.python`。
完成配置后再运行无硬件检查：

```bash
./tools/collect.sh doctor
```

`camera-check` 会打开相机，请在设备配置完成后运行。

## ACT 模型（IMETA ALOHA ACT + 纯 Python SDK）

前置：Conda；系统 `git`、`ffmpeg`、`build-essential`，GPU 训练与推理需可用 NVIDIA 驱动（客户机 RTX 4060 Ti 16 GB 可直接本地训练与推理）。
离线训练与纯 SDK 真机推理均不要求 ROS；标准安装已包含主从数采依赖。

```bash
bash tools/install_optional.sh models
./tools/act.sh doctor
```

详细流程见 [ACT 说明](../src/zekeep_act/README.md) 与 [数采说明](../src/zekeep_embodied/README.md)。

## π0 / π0.5 模型（OpenPI JAX + 纯 Python SDK）

前置：Conda；系统 `git`、`ffmpeg`、`build-essential`，推理/训练需可用 NVIDIA 驱动（实机本地推理建议 ≥12 GB 显存，客户机 RTX 4060 Ti 16 GB 可本地运行同步推理与 RTC 异步推理；全参微调建议上 AutoDL 云端）。

```bash
bash tools/install_optional.sh openpi
./tools/pi05-model.sh doctor
```

该模块创建独立 Conda 环境 `openpi`（Python 3.11 + `ffmpeg=7.1.1` + `uv`），同步 `third_party/openpi` 依赖并安装本地 `zekeeparm_SDK`。
`pi05.sh` 的模型子命令（`doctor/convert/stats/train/eval-dataset/eval-real/serve/rtc/bind-cameras`）均转发至 `pi05-model.sh`，数采子命令继续转发至 `collect.sh`。

详细流程：[π0 / π0.5 文档](../src/zekeep_embodied/docs/pi05.md)。

## ROS MuJoCo

前置：先执行 `bash setup.sh ros`。本模块只向现有 ROS 环境加入 MuJoCo 3.10.0，并构建 `zekeep_sim`。
不依赖 `vision`、`teleop` 或模型权重。

```bash
bash tools/install_optional.sh sim
bash tools/env.sh ros ros2 launch zekeep_bringup web_sim.launch.py python_executable:="$(bash tools/env.sh ros python -c 'import sys; print(sys.executable)')"
```

只启动独立仿真，默认不发布 ROS；启用发布时只使用 `/zekeep_sim/*`。
离屏图像需要有效 EGL。该仿真不能证明真机路径安全。见 [模块说明](../src/zekeep_sim/README.md)。

## 独立网页仿真

此模块按需单独安装。需系统 Python venv、Node.js 22+ 和 npm。安装器在 `web_mujoco/.venv` 中安装模型导出依赖，并构建网页。

```bash
bash tools/install_optional.sh web-sim
cd web_mujoco
source .venv/bin/activate
npm run dev
```

浏览器访问 `http://127.0.0.1:5174/`。详见 [网页仿真说明](../web_mujoco/README.md)。
