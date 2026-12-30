# zekeepcontroller

六轴机械臂真机驱动，负责电机连接、坐标映射、反馈、轨迹执行和 ROS 服务。
同一设备只允许一个驱动进程；直接 SDK 抓取与 LeRobot 遥操作不能同时占用该设备。

## 环境与启动

先按[安装说明](../../docs/INSTALL_PORTABLE.md)准备 ROS，再按[SDK 安装说明](../../docs/SDK_INSTALL.md)
安装 SDK 并构建。
设置 `ZKEEP_WS` 为实际工作区绝对路径：

```bash
source "$ZKEEP_WS/tools/activate_ros.sh"
ros2 launch zekeep_bringup driver.launch.py channel:=/dev/ttyACM0
```

默认不自动使能。另开终端加载同一环境并运行
`ros2 launch zekeep_moveit_config hardware.launch.py arm_namespace:=zekeep`。

硬件参数来自 `../zekeep_bringup/config/zekeep_hardware.yaml`，节点默认参数在
`zekeep_controller.py` 与 `zekeep_bringup/launch_config.py` 中声明。六轴方向均为 `-1`，
J1 `±2.58 rad`、J2 `0–3.7 rad`、J3 `0.00–3.7 rad`、J4–J6 `±1.57 rad`；
当前默认手臂控制模式为 `POS_VEL`（`arm_control_mode: posvel`），重力前馈默认关闭
（`gravity_feedforward.enabled: false`）。硬件模板关闭运动授权，`driver.launch.py` 默认授予运动与重力补偿监督试验权限，启动仍不自动使能
（`auto_enable: false`）。修改配置后需重新构建并重启。

切换为 MIT 模式并启用重力前馈时，`control.mit_ki` 可配置末端定位时的积分增益
（N·m/(rad·s)），`mit_integral_tau_limit` 限制各轴附加的积分力矩（N·m）。
积分在目标稳定且关节反馈有效时积累，目标变化或模式退出时复位。
启用积分的 MIT 轨迹到位阈值为 0.001 rad，默认等待 8 s；显式指定的轨迹
`goal_time_tolerance` 仍有效。默认增益来自 2026-12-22 桌面实机定位测试。

## 常用接口

默认命名空间 `/zekeep`；消息定义见 [zekeep_msgs](../zekeep_msgs/README.md)。

| 接口 | 用途 |
| --- | --- |
| `joint_states`、`arm_status` | 反馈与驱动状态 Topic |
| `follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| `enable`、`disable` | 显式使能、失能；`std_srvs/srv/Trigger` |
| `stop` | 中断运动并尝试保持；不是失能 |
| `safe_home` | 校验路径后回零 |
| `gravity_compensation/start`、`stop`、`status` | 拖动补偿服务 |
| `gripper/set`、`gripper/open`、`gripper/close` | 夹爪服务 |
| `move_to_pose_ik`、`set_zero` | IK 查询、硬件置零 |

```bash
ros2 topic echo /zekeep/arm_status --once
ros2 service call /zekeep/enable std_srvs/srv/Trigger '{}'
```

置零会改变硬件标定，不是普通回零。独立遥操作沿用自己的主从映射。

## 退出与异常

已使能时正常退出先回零，成功后失能断开。回零需 MoveIt 场景校验，
先退出驱动，再关闭 MoveIt。失败时中止退出并尝试保持，修复原因后重试。
`disable_after_safe_home=false` 不允许已使能手臂直接断开。
显式 `disable` 会释放力矩，调用前需支撑机械臂。

当前配置默认使用 `POS_VEL` 控制并关闭重力前馈，启动时仍需显式使能。
重力补偿拖动在硬件配置中默认 `supervised_trial_authorized=false`，需通过 `driver.launch.py`
或显式传入 `gravity_compensation_supervised_trial_authorized:=true` 授权。
`dynamics_verified=false`。新设备完成现场核验后再确认所需授权，
见[安装说明](../../docs/INSTALL_PORTABLE.md)。

重力补偿使用 `kp=1.5`、`kd=1.0`，正负方向扭矩倍率均为 1.0。
启动时在 `transition_duration=0.5 s` 内从普通 MIT 保持增益过渡到柔顺增益。
