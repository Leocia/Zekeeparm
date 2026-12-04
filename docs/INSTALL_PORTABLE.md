# 分模块安装与故障排查

完整实训的顺序见 [首次安装](../README.md#首次安装)。本页列出各模块的环境、验证命令和排查方法。除另有说明，命令均在项目根目录执行。

## 安装前准备

### Miniforge

已有 Conda 时，可用 `conda info --base` 查询安装目录。全新安装采用 [Miniforge 26.9.4-2](https://github.com/conda-forge/miniforge/releases/tag/26.9.4-2) 的同版本安装脚本和校验文件。若没有 `curl`，先执行 `sudo apt-get install -y curl`。

```bash
mkdir -p "$HOME/Downloads"
cd "$HOME/Downloads"
version=26.9.4-2
installer="Miniforge3-${version}-Linux-x86_64.sh"
base="https://github.com/conda-forge/miniforge/releases/download/$version"
curl -fLO --retry 3 "$base/$installer" &&
  curl -fLO --retry 3 "$base/$installer.sha256" &&
  sha256sum -c "$installer.sha256" &&
  bash "$installer" -b -p "$HOME/miniforge3"
```

默认路径是 `~/miniforge3`。已有 Conda 或另选安装位置时，在每个用于安装或运行模块的终端指定 `ZKEEP_MINIFORGE_DIR`；新安装时也要修改上述 `-p` 路径。无需执行 `conda init`。

```bash
export ZKEEP_MINIFORGE_DIR="/实际/Miniforge目录"
"$ZKEEP_MINIFORGE_DIR/bin/conda" --version
```

### 空间与安装位置

```bash
df -h . "${ZKEEP_MINIFORGE_DIR:-$HOME}" "${TMPDIR:-/tmp}"
```

| 实测项目 | 磁盘占用 |
| --- | --- |
| Ubuntu 22.04、ROS、视觉及下载缓存 | 合计约 25 GiB |
| 独立遥操作 | 环境约 8.5 GiB；pip 缓存约 4.3 GiB |

上述数据是分项实测，不是完整部署的最低空间。安装时还需为 CUDA 安装包、其他模块、模型和数据预留空间。虚拟机还须检查宿主机分区的可用空间。若模块使用独立磁盘，仅在该模块的终端设置 `ZKEEP_MINIFORGE_DIR`，不要覆盖其他模块的路径。缓存与临时文件可通过 `PIP_CACHE_DIR`、`TMPDIR` 分开存放。

### 环境与版本

| 模块 | 默认环境 | Python |
| --- | --- | --- |
| `ros` | 项目目录的 `.venv-ros`（Conda） | 3.10 |
| `vision` | `envs/rebotarm` | 3.10 |
| `teleop` | `envs/lerobot` | 3.12 |
| `collect` | `envs/embodied` | 3.10 |
| `models` | `envs/act` | 3.10 |

`envs/` 相对于 Conda 根目录。ROS 和视觉的 NumPy、Pinocchio、MotorBridge 版本见 [SDK 安装](SDK_INSTALL.md)；不要跨环境混装。旧版 Python venv 用户先看 [旧包环境迁移](SDK_INSTALL.md#旧包环境迁移)。

## 1. ROS、SDK、MoveIt 与控制网页

```bash
bash setup.sh ros
bash tools/env.sh ros python -B tools/check_sdk.py
bash tools/env.sh ros ros2 launch zekeep_moveit_config demo.launch.py
```

MoveIt 显示 `You can start planning now!` 后，在第二个终端从项目根目录执行：

```bash
bash tools/env.sh ros ros2 topic echo /zekeep_sim/joint_states --once
bash tools/env.sh ros ros2 control list_controllers
```

通过标准：收到仿真关节反馈，且 `joint_state_broadcaster`、`zekeep_controller`、`gripper_controller` 均为 `active`。无图形桌面可加 `use_rviz:=false`，此时不验证 RViz。

控制网页单独启动（不启动机械臂驱动或相机）：

```bash
bash tools/env.sh ros ros2 launch zekeep_bringup web.launch.py
```

打开 `http://127.0.0.1:3001`；还须确认 rosbridge 在本机 9090 端口监听，且 rosapi 和 rosbridge 未异常退出。首页可打开不代表 ROS 通信正常。

## 2. 视觉、相机、SDK 与 YOLOE

```bash
bash setup.sh vision
```

通过标准：YOLOE-26L、MobileCLIP 的 SHA-256 校验和空白图像 CPU 推理通过。GPU 另按 [GPU 验证](GPU_SETUP.md#4-项目安装后的检查) 检查，相机须现场验收。若下载中断，见 [视觉模块手动补装](VISION_RECOVERY.md)。

## 3. 安装 GraspNet

先完成 GPU 配置与视觉安装，再按 [GraspNet 安装说明](../third_party/README.md) 准备源码、API、扩展和权重。通过标准：后端可导入，`checkpoint-rs.tar` 校验通过。视觉模块不会安装 GraspNet。

## 4. 独立主从遥操作与舵机工具

```bash
bash setup.sh teleop
bash tools/env.sh teleop python -m pip check
bash tools/env.sh teleop python -c 'from lerobot_teleoperator_zhongling import ZhonglingLeader, ZhonglingLeaderConfig; import servo_gui.server; print("遥操作导入：OK")'
```

导入检查不连接设备。网页演练使用 [模拟模式](../src/zekeep_teleop/src/servo_gui/README.md)，不要用真机遥操作命令做安装自检。

## 5. 示范采集、模型与仿真

按 [示范采集、模型与仿真](OPTIONAL_MODULES.md) 安装和验证。`collect` 和 `models` 是完整实训的安装步骤；两类 MuJoCo 仿真按具体实训任务部署。

## 安装日志、重试与权限

- `setup.sh` 必须指定一个模块；不带参数只显示帮助。日志见 `log/setup-<模块>-<时间>.log`。
- APT 报错时，先执行 `sudo apt-get -o APT::Update::Error-Mode=any update` 检查软件源。修复后只重试失败的模块。
- 安装后重新登录，使 `dialout` 组权限生效。现场使用相机时，按安装提示重新插接 USB。相机、驱动和机械臂按 [新设备配置与标定](DEVICE_SETUP.md) 现场核验。

### 网页通信启动失败

如日志提示缺少 `netifaces` 或 `bson`，但相关包已通过 APT 安装，关闭原网页服务，再执行：

```bash
bash tools/env.sh ros bash -c 'export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/usr/lib/python3/dist-packages"; exec ros2 launch zekeep_bringup web.launch.py'
```

只对本次启动生效，不写入 `.bashrc`。复测 9090 端口、WebSocket 和只读 `/rosapi/topics` 服务。

### 相机预览与 Qt

若 OpenCV 4.7.0.72 加载 Conda 的 Qt6 插件后预览异常，先使用仓库自带的相机预览入口，不要在终端强制指定 Qt6 插件。若仍提示 `wait_for_frames timeout`，检查相机是否被占用、USB 带宽、udev 权限及分辨率和帧率。以下命令会打开相机，但不连接机械臂：

```bash
bash tools/env.sh vision python src/zekeep_grasp/scripts/camera_preview.py
```
