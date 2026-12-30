# Zekeeparm 六自由度机械臂

**Zekeeparm v1.0 源码交付包**

基于达妙电机的自研机械臂，提供 Python SDK 和 ROS 2 控制接口，用于运动控制、视觉抓取、遥操作与机器人学习。

[安装指南](docs/INSTALL_PORTABLE.md) · [SDK](docs/SDK_INSTALL.md) · [ROS API](API_zh.md) · [网页控制台](src/zekeep_bringup/web/README.md) · [选装模块](docs/OPTIONAL_MODULES.md) · [实训部署](docs/PRACTICUM.md)

## 硬件与环境

| 项目 | 配置 |
|---|---|
| J1–J3 | 达妙 DM-J4340P |
| J4–J6 | 达妙 DM-J4310 |
| 系统 | Ubuntu 22.04 / ROS 2 Humble / Python 3.10 |
| 核心依赖 | MotorBridge / Pinocchio / MoveIt 2 |

标准部署使用两套应用环境：

| 环境 | 用途 |
|---|---|
| `zekeeparm`（Python 3.10） | ROS 2 驱动、MoveIt、网页、SDK、视觉与 Orbbec 相机 |
| `openpi`（Python 3.11） | HDF5 数采、ACT、π0 / π0.5。安装器在 `third_party/openpi/.venv` 内管理 Python 依赖 |

独立 LeRobot 主从遥操作工具按需安装，详见 [选装模块](docs/OPTIONAL_MODULES.md)。

## 功能概览

| 方向 | 已有代码 |
|---|---|
| 基础控制 | 电机通信、关节控制、正逆运动学、轨迹执行 |
| 运动规划 | MoveIt 2 规划与 ROS 2 Action 接口 |
| 示教与遥操作 | 重力补偿、拖动示教、手柄、主从遥操作 |
| 视觉应用 | 相机标定、目标检测、视觉抓取与跟随 |
| 上位机与仿真 | Web 控制台、MuJoCo、[独立网页仿真](web_mujoco/README.md) |
| 机器人学习 | LeRobot 数采、ACT / π0.5 适配 |

以上表示源码已存在，实机效果仍需逐项验收。离线检查使用 `tools/check_delivery.py` 与 `tools/check_sdk.py`，网页与全栈入口为 `./tools/start_web.sh`。

## 快速开始

使用 Ubuntu 22.04 x86_64，先安装 Miniforge 或 Miniconda。将源码解压到固定目录，用普通用户在项目根目录联网执行以下命令。安装脚本会调用 sudo 安装系统依赖，并配置串口组和 Orbbec USB 规则。

```bash
sha256sum --quiet -c MANIFEST.sha256
python3 -B tools/check_delivery.py
bash setup.sh all
```

标准安装依次执行视觉、ROS 和 OpenPI，自动共用两套环境。若已有同名环境，安装会更新它们。需要保留原环境时，请指定独立的 Conda 安装根目录。安装细节见 [安装指南](docs/INSTALL_PORTABLE.md)。

安装后重新登录。以下检查可在未接机械臂、相机时运行。

```bash
bash tools/env.sh ros python -B tools/check_sdk.py
bash tools/env.sh vision python -B tools/check_vision_model.py
./tools/collect.sh doctor
./tools/act.sh doctor
./tools/pi05-model.sh doctor
```

本版夹爪总开口为 62 mm，对应电机角度 1.30 rad。单指最大行程为 31 mm。

启动 MoveIt 模拟关节示例，无需连接机械臂：

```bash
bash tools/env.sh ros ros2 launch zekeep_moveit_config demo.launch.py
```

Python SDK 示例，读取关节名称，不连接电机：

```python
from zekeeparm_SDK.actuator import RebotArm

arm = RebotArm()
print(arm.joint_names)
```

单独预览网页模型可执行 `node src/zekeep_bringup/web/server.js`，浏览器访问 `http://127.0.0.1:3001`。

## 真机准备

- 先填写 ROS 和 SDK 配置中的 `channel`，核验电机方向、零位、夹爪限位和工作区。真机驱动与独立 SDK 不可同时占用同一串口。
- 视觉抓取前须采集当前相机内参并完成手眼标定。GraspNet 后端需另行准备源码、扩展和权重。见 [视觉模块](src/zekeep_grasp/README.md) 与 [GraspNet 安装](third_party/README.md)。
- `./tools/start_web.sh` 会启动真机驱动并授予普通运动和重力补偿监督试验权限。启动时自动使能关闭。现场核验后再按 [网页说明](src/zekeep_bringup/web/README.md) 使能。
- 标准安装会下载 YOLOE 与 MobileCLIP。ACT、π0.5 权重、训练数据和 LLM 服务密钥需按需准备。

## 项目结构

| 目录 | 内容 |
|---|---|
| `zekeeparm_SDK/` | 电机接口、运动学、动力学与轨迹工具 |
| `src/` | ROS 2 包、视觉、遥操作与学习模块 |
| `tools/` | 安装、一键启动、检查与标定诊断脚本 |
| `docs/` | 安装指南、GPU/SDK 说明与使用手册 |
| `third_party/` | OpenPI、ALOHA ACT、HDF5 数采源码及 GraspNet 获取说明 |
| `p6/`、`lab/` | 项目六、七从课程工程根目录运行的相机采集与离线检测工具 |

ROS 模式由 `zekeepcontroller` 管理电机连接和安全状态，MoveIt 负责规划，网页、示教、视觉和 LLM 应用通过 ROS 接口与任务租约协同执行。

## 文档

| 需要了解 | 入口 |
|---|---|
| 安装与环境 | [安装指南](docs/INSTALL_PORTABLE.md) · [SDK 安装](docs/SDK_INSTALL.md) · [GPU 与 CUDA](docs/GPU_SETUP.md) · [选装模块](docs/OPTIONAL_MODULES.md) |
| 控制与接口 | [ROS API](API_zh.md) · [驱动与控制](src/zekeepcontroller/README.md) · [模型与启动](src/zekeep_bringup/README.md) · [小幅运动指南](docs/JOINT_SMALL_MOTION_TEST.md) |
| 应用与视觉 | [网页控制台](src/zekeep_bringup/web/README.md) · [视觉抓取](src/zekeep_grasp/README.md) · [拖动示教](src/zekeep_teach/README.md) · [自然语言控制](src/zekeep_llm/README.md) |
| 实训与第三方 | [实训部署](docs/PRACTICUM.md) · [第三方许可说明](docs/THIRD_PARTY_NOTICES.md) · [GraspNet 说明](third_party/README.md) |

实训版与随书 `zk_lab` 分开部署。
