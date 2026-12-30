# zekeep_bringup

六轴机械臂的启动文件、URDF、网格、硬件配置、RViz 和网页资源包。
先按[安装说明](../../docs/INSTALL_PORTABLE.md)安装依赖并构建。
每个终端设置 `ZKEEP_WS` 为实际工作区绝对路径，再加载：

```bash
source "$ZKEEP_WS/tools/activate_ros.sh"
```

## 当前模型与标定

以当前参数及现有设备标定为准。主模型为 `description/urdf/sixaxis.urdf`，
已同步 `ZK-XM115_Gemini305_ROS2.zip`（2026-11-16）的 10 个网格及质量、质心、惯量，总质量约 5.20993 kg。
部分标准件质量及惯量为工程估算，尚未经实机动力学验证。
J3 下限恢复为压缩包中的 `0.00 rad`。为兼容现有驱动，保留原机器人名称。按交付标定，单指行程为 `0–0.031 m`。
视觉 SDK 模型同步惯性参数，保留固定夹指和六轴运动学接口。
夹爪使用 `gripper_base`、`left_link`、`right_link`，右指 mimic 左指。

ROS、视觉 SDK 和网页范围：J1 `[-2.58, 2.58] rad`，J2 `[0, 3.7] rad`、J3 `[0.00, 3.7] rad`，
J4–J6 `[-1.57, 1.57] rad`。ROS/视觉电机到模型的六轴方向均为 `-1`。
独立 LeRobot 遥操作保留原有角度制标定，不套用这组方向。
当前 joint6 零位法兰相对旧坐标系绕 joint6 自身轴增加 `+90°`，两份 URDF 已同步。
因此准备位 TCP 姿态的 roll 已重新计算；准备位关节值和限位不变。
交付包提供颜色模板，新设备须采集相机内参并完成手眼标定，见[安装说明](../../docs/INSTALL_PORTABLE.md)。

当前默认配置 `config/zekeep_hardware.yaml` 使用 `POS_VEL` 控制（`arm_control_mode: posvel`），
默认关闭重力前馈（`gravity_feedforward.enabled: false`），并保留 MIT 增益与限幅积分参数供切换使用。
硬件模板的 `motion_authorized` 和 `supervised_trial_authorized` 均为 `false`。各启动入口的授权见下表。默认不自动使能（`auto_enable: false`）。
动力学参数仍标记为 `dynamics_verified=false`。
新设备需核验零位、方向、TCP、限位和现场几何，再确认所需授权。
配置在启动时读取；修改源码配置后需重新构建并重启驱动。

课程夹爪电机角度范围 `[0, 1.30] rad`，ROS 模型总开口为 `0.062 m`。
真机张开目标和映射必须按设备实测核准。电机角度与 URDF 单指平移量不是同一单位。

## 启动入口

| 入口 | 行为 |
| --- | --- |
| `driver.launch.py` | 真机驱动（默认授权普通运动与重力补偿监督试验），不启动 MoveIt |
| `bringup.launch.py` | 真机驱动（默认授权普通运动，重力补偿监督试验默认关闭）、robot_state_publisher 和可选 RViz，不启动 MoveIt |
| `carry.launch.py` | MoveIt 和固定点搬运节点，真机驱动需独立启动 |
| `web.launch.py` | 统一拉起网页、rosbridge、AI、MoveIt、任务与视觉（推荐由 `tools/start_web.sh` 一键启动含真机驱动） |
| `web_tasks.launch.py` | 独立网页示教/抓取任务后端与可选视觉节点，不启动真机驱动 |
| `web_sim.launch.py` | 独立 `/zekeep_sim` MuJoCo 仿真网页入口，不触及真机驱动 |

真机驱动与 MoveIt 分别在两个已加载环境的终端启动：

```bash
ros2 launch zekeep_bringup driver.launch.py
```

```bash
ros2 launch zekeep_moveit_config hardware.launch.py arm_namespace:=zekeep
```

桌面版 `driver.launch.py` 使用硬件配置中的串口，默认授权普通运动和重力补偿监督试验。
`auto_enable` 默认是 `false`。普通运动前，确认现场条件后显式使能：

```bash
ros2 service call /zekeep/enable std_srvs/srv/Trigger '{}'
```

驱动正常退出需要 MoveIt 校验回零路径。先退出驱动，确认成功后再关闭 MoveIt。
回零失败时控制器保留连接并尝试保持，处理故障后重试。

## 固定点搬运

```bash
ros2 launch zekeep_bringup carry.launch.py sim:=true auto_start:=false
# 在另一个已加载环境的终端，待 MoveIt 就绪后触发
ros2 service call /carry/start std_srvs/srv/Trigger '{}'
```

真机使用 `sim:=false`，并先启动唯一的驱动；不要另开重复的 MoveIt 栈。
`sim` 默认 `false`，`auto_start` 默认 `false`，`use_rviz` 默认 `true`。
当前代码仍提供 `preview_only:=true`，仅规划而不执行机械臂和夹爪动作。

参数从当前安装包的 `config/carry_params.yaml` 读取，不绑定用户名或工作区路径。
`pick_pose.position.z` 是最终 `grasp_tcp` 绝对高度，`hover_height` 是实际下降量。
笛卡尔路径不完整时任务失败。

## 网页

```bash
./tools/start_web.sh
```

访问 `http://127.0.0.1:3001`，连接 `ws://127.0.0.1:9090`。
两项服务默认仅监听本机，详见[网页说明](web/README.md)。
