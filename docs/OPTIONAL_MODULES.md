# 选装模块

以下模块按需独立安装，不要求先装整套环境。所有操作从项目根目录运行，需要网络。标准双环境部署中的 `openpi` 已装入 ACT 及 HDF5 数采依赖，新机可跳过本页的独立 `collect` 和 `models` 安装。
公共前置、模块组合及完整依赖清单见 [分模块安装说明](INSTALL_PORTABLE.md)。
选装脚本不执行 sudo；所需系统包和 Conda 须按该说明先准备。
所有安装入口只安装依赖，不连接设备或使能电机；本包不附模型、训练结果或数据。

## 独立数采环境

前置：Conda；系统 `git`、`ffmpeg`、`build-essential`。实际双相机采集还需先安装 `ros` 与 `vision`。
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

`camera-check` 会打开相机；本次交付验证不执行该命令。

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
