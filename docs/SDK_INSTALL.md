# Zekeep reBotArm Python SDK 安装

工作区随附 SDK 源码：`zekeeparm_SDK`。控制接口由 Python 提供；Pinocchio 等依赖包含 C++ 原生库。

## 环境安装

ROS 和视觉模块分别安装 SDK；正式部署使用 `bash setup.sh ros` 或 `bash setup.sh vision`。下列命令用于独立安装、补装或排查。先设置工作区路径：

```bash
export ZKEEP_WS="/实际工作区路径"
cd "$ZKEEP_WS"
```

两套 SDK 环境均使用 Python 3.10、NumPy 1.26.4、Pinocchio 3.9.0、MotorBridge 0.5.1。顺序为 **Conda 原生库 → pip 依赖 → 本地 SDK**。`--no-deps` 不是完整安装，不要用 PyPI 的 Pinocchio 替换 Conda 配套版本。

### ROS 驱动环境

先安装 ROS 2 Humble 系统依赖并准备 Conda。手动创建时执行：

```bash
cd "$ZKEEP_WS"
source tools/environment.sh
ros_env_dir="${ZKEEP_ROS_VENV:-$ZKEEP_WS/.venv-ros}"
"$ZKEEP_MINIFORGE_DIR/bin/conda" env create -p "$ros_env_dir" -f tools/environment-ros.yml
source tools/activate_ros.sh
python -m pip install -r tools/requirements-ros-sdk.txt
# 上面的清单已包含 motorbridge==0.5.1。
python -m pip install --no-deps -e zekeeparm_SDK
source tools/activate_ros.sh
```

已有项目环境时，使用 `bash setup.sh ros` 更新，不重复执行 `env create`。

### 视觉抓取环境

按 [视觉模块手动补装](VISION_RECOVERY.md) 准备 `rebotarm` 环境。仅需补装 SDK 与 MotorBridge 时执行：

```bash
cd "$ZKEEP_WS"
bash tools/env.sh vision python -m pip install -c tools/constraints-vision.txt motorbridge==0.5.1
bash tools/env.sh vision python -m pip install --no-deps -e ./zekeeparm_SDK
```

### 旧包环境迁移

若 `.venv-ros` 是旧版 Python venv，不要直接降级 NumPy。先停止使用旧环境的进程，再从项目根目录备份并重新安装：

```bash
ros_env_dir="${ZKEEP_ROS_VENV:-$PWD/.venv-ros}"
# 仅在确认这是需要迁移的旧 venv 时执行；自定义目录同样使用上面的变量。
mv -- "$ros_env_dir" "${ros_env_dir}.backup-$(date +%Y%m%d-%H%M%S)"
bash tools/env.sh base bash setup.sh ros
```

安装器会检查目录类型，遇到旧 venv 时直接停止，不删除或覆盖旧环境。
新环境安装完成后，分别验证 ROS 与视觉中的 NumPy、Pinocchio、MotorBridge 版本，再运行无设备 SDK 检查。

### 独立遥操作环境

`zekeep_teleop` 和 `zekeep_embodied` 不安装 reBotArm SDK。它们使用独立的 `motorbridge==0.4.9`；ROS 与视觉环境使用 `motorbridge==0.5.1`。
遥操作和数采的安装入口已分别声明 0.4.9，不要用 SDK 的 0.5.1 覆盖这两个环境。

## 安装验证

在目标环境激活后运行对应导入检查。命令只导入 SDK，不连接硬件：

ROS 环境：

```bash
source "$ZKEEP_WS/tools/activate_ros.sh"
python -c '
import rclpy, pinocchio, motorbridge, numpy
from zekeeparm_SDK.actuator import RebotArm
from zekeeparm_SDK.controllers import RebotArmEndPose
from zekeeparm_SDK.dynamics import compute_generalized_gravity
from zekeeparm_SDK.kinematics import compute_fk
'
```

视觉环境：

```bash
conda activate rebotarm
python -c '
import pinocchio, motorbridge, numpy
from zekeeparm_SDK.actuator import RebotArm
from zekeeparm_SDK.controllers import RebotArmEndPose
from zekeeparm_SDK.dynamics import compute_generalized_gravity
from zekeeparm_SDK.kinematics import compute_fk
'
```

确认 Python 路径和安装版本：

```bash
python -c 'import sys; print(sys.executable)'
python -m pip show zekeeparm-sdk motorbridge pin
```

## 项目使用

- ROS 真机驱动由 `zekeepcontroller` 调用 SDK；安装和启动步骤见[控制器说明](../src/zekeepcontroller/README.md)。
- 视觉抓取直接调用 SDK 并独占机械臂串口；用法见[视觉抓取说明](../src/zekeep_grasp/README.md)。
- ROS 驱动和直接 SDK 抓取不可同时连接同一机械臂。
- 串口权限使用 `dialout` 组，不要用 `chmod 777` 放宽设备权限。
