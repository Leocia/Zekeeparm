# Zekeep ROS2 API Reference

适用版本：`v0.3.0`

本文档是 `zekeep_ros2` 的 ROS2 API 参考文档。它面向二次开发、上层规划、视觉抓取、调试工具和脚本集成，按主流 API 文档习惯组织为：约定、Topic、Service、Action、低层 Command、消息定义、调用示例和集成注意事项。

## 目录

- [1. 基本约定](#1-基本约定)
- [2. Topic API](#2-topic-api)
- [3. Service API](#3-service-api)
- [4. Action API](#4-action-api)
- [5. 低层 Command Topic](#5-低层-command-topic)
- [6. Web / 示教接口](#6-web--示教接口)
- [7. 自定义消息定义](#7-自定义消息定义)
- [8. 推荐调用流程](#8-推荐调用流程)
- [9. 集成注意事项](#9-集成注意事项)

## 接口总览

| 类别 | 接口 | 类型 | 主要用途 |
|---|---|---|---|
| Topic | `/zekeep/joint_states` | `sensor_msgs/msg/JointState` | 6 轴关节状态 |
| Topic | `/zekeep/arm_status` | `zekeep_msgs/msg/ArmStatus` | controller 状态机和健康状态 |
| Topic | `/zekeep/joints/<joint>/state` | `zekeep_msgs/msg/JointMotorState` | 单关节电机状态 |
| Topic | `/zekeep/gripper/state` | `zekeep_msgs/msg/JointMotorState` | 夹爪电机状态 |
| Service | `/zekeep/enable` | `std_srvs/srv/Trigger` | 使能机械臂 |
| Service | `/zekeep/disable` | `std_srvs/srv/Trigger` | 失能机械臂 |
| Service | `/zekeep/stop` | `std_srvs/srv/Trigger` | 停止运动并保持当前位置 |
| Service | `/zekeep/safe_home` | `std_srvs/srv/Trigger` | 安全回零 |
| Service | `/zekeep/return_ready` | `std_srvs/srv/Trigger` | 回到配置的 ready 位 |
| Service | `/zekeep/set_zero` | `zekeep_msgs/srv/SetZero` | 设置关节零点 |
| Service | `/zekeep/move_to_pose_ik` | `zekeep_msgs/srv/MoveToPoseIK` | IK 预检查和目标关节角求解 |
| Service | `/zekeep/gripper/set` | `zekeep_msgs/srv/SetGripper` | 设置夹爪电机位置 |
| Service | `/zekeep/gripper/open` | `zekeep_msgs/srv/GripperCommand` | 打开夹爪到指定或默认位置 |
| Service | `/zekeep/gripper/close` | `zekeep_msgs/srv/GripperCommand` | 闭合夹爪到指定或默认位置 |
| Service | `/zekeep/gravity_compensation/start` | `std_srvs/srv/Trigger` | 启动 controller 内部重力补偿 |
| Service | `/zekeep/gravity_compensation/stop` | `std_srvs/srv/Trigger` | 停止 controller 内部重力补偿 |
| Service | `/zekeep/gravity_compensation/status` | `std_srvs/srv/Trigger` | 查询重力补偿是否运行 |
| Service | `/zekeep/servo/start` 等 | `std_srvs/srv/Trigger` | servo 流启停与模式检查，见 6 节 |
| Action | `/zekeep/move_to_pose` | `zekeep_msgs/action/MoveToPose` | 末端位姿轨迹 |
| Action | `/zekeep/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 标准关节轨迹 |
| Action | `/zekeep/gripper/command` | `control_msgs/action/GripperCommand` | 标准夹爪 action |
| Action | `/zekeep/gripper/grasp` | `zekeep_msgs/action/GripperGrasp` | 力矩闭合抓取并判断是否夹到物体 |
| Command Topic | `/zekeep/joints/<joint>/cmd/mit` | `zekeep_msgs/msg/JointMitCmd` | 单关节 MIT raw command |
| Command Topic | `/zekeep/joints/<joint>/cmd/pos_vel` | `zekeep_msgs/msg/JointPosVelCmd` | 单关节位置速度 raw command |
| Command Topic | `/zekeep/gripper/cmd/mit` | `zekeep_msgs/msg/JointMitCmd` | 夹爪 MIT raw command |
| Command Topic | `/zekeep/gripper/cmd/pos_vel` | `zekeep_msgs/msg/JointPosVelCmd` | 夹爪位置速度 raw command |
| Command Topic | `/zekeep/servo_joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | servo 单点关节目标流 |
| Web Topic | `/zekeep/web/camera/image_raw` | `sensor_msgs/msg/Image` | 网页相机画面 |
| Web Topic | `/zekeep/web/vision/detections` | `std_msgs/msg/String` | 视觉检测结果 JSON |
| Web Topic | `/zekeep/web_tasks/status` | `std_msgs/msg/String` | 网页任务状态 JSON |
| Web Service | `/zekeep/teach/command` | `zekeep_msgs/srv/WebTeachCommand` | 示教命令 |
| Web Service | `/zekeep/web_tasks/cancel` | `std_srvs/srv/Trigger` | 取消网页任务 |
| Web Service | `/zekeep/web/vision/plan` | `zekeep_msgs/srv/WebTeachCommand` | YOLO-GraspNet 抓取规划（仅该后端） |
| Web Service | `/zekeep/web_task/lease` | `zekeep_msgs/srv/WebTaskLease` | 网页任务租约（内部协调） |
| Web Action | `/zekeep/web/grasp`、`/web/pick`、`/web/place` | `zekeep_msgs/action/WebGrasp` | 网页抓取 / 只抓 / 只放 |
| Web Action | `/zekeep/web/manipulate` | `zekeep_msgs/action/WebManipulate` | 单目标分拣与两色块堆叠 |

## 1. 基本约定

### 命名空间

默认命名空间为：

```text
/zekeep
```

本文档中的所有接口默认都以 `/zekeep` 为前缀。如果启动时设置：

```bash
ros2 launch zekeep_bringup bringup.launch.py arm_namespace:=left_arm
```

则 `/zekeep/...` 替换为 `/left_arm/...`。

示例：

```text
/zekeep/joint_states  ->  /left_arm/joint_states
/zekeep/enable        ->  /left_arm/enable
```

命名空间只影响 ROS graph 中的 topic / service / action 名字，不会自动改变 TF frame。默认 TF frame 仍为 `base_link`、`end_link` 等 URDF 中定义的名字。

### 单位

| 字段 | 单位 |
|---|---|
| 关节位置 | rad |
| 关节速度 | rad/s |
| 力矩 / effort | N*m |
| 末端位置 | m |
| 四元数 | 无量纲，`x/y/z/w` |
| 夹爪电机位置 | rad |
| duration | s |

### 运动合法性

SDK 路径上的运动接口直接复用 `zekeeparm_SDK` 的 IK、轨迹规划和控制逻辑：

- `/zekeep/move_to_pose_ik` 只做 IK 求解并返回 `q_solution`，不下发运动目标。
- `/zekeep/move_to_pose` 调用 SDK `RebotArmEndPose.move_to_traj(...)`。

这两个接口不在 ROS 层重复实现 IK、轨迹规划或 joint limit 逻辑。标准外部关节轨迹接口
`/zekeep/follow_joint_trajectory` 会接收上层直接给出的关节轨迹；ROS action 负责基础消息格式、
关节名顺序检查和按 `time_from_start` 执行多点轨迹，不在 ROS 层重复实现 IK 或 URDF joint limit
二次校验。

低层 command topic 面向调试，不承担 IK、轨迹规划或 URDF 合法性检查；上层应用应优先使用 service / action。

### QoS

| 类别 | QoS | 说明 |
|---|---|---|
| 高频状态 topic | `qos_profile_sensor_data` | BEST_EFFORT，适合 `/joint_states` 和电机状态 |
| `arm_status` | TRANSIENT_LOCAL + RELIABLE，depth 1 | 类似 latched 状态，后启动的订阅者也能拿到最后状态 |
| command topic | RELIABLE，depth 10 | 低层命令不应丢包 |

订阅 `/zekeep/joint_states` 时建议使用 sensor-data QoS，否则可能出现：

```text
offering incompatible QoS. Last incompatible policy: RELIABILITY
```

### 控制状态机

`/zekeep/arm_status.state_machine` 可能值：

| 值 | 说明 |
|---|---|
| `IDLE` | 空闲或位置保持 |
| `TRAJ_RUNNING` | 正在执行轨迹 action |
| `SERVO_RUNNING` | servo 目标流运行中 |
| `LOWLEVEL_STREAMING` | 收到过低层 raw command |
| `GRAVITY_COMP` | controller 内部重力补偿运行中 |
| `SAFE_HOMING` | 安全回零 / 回 ready 位进行中 |
| `SHUTDOWN_FAILED` | 关机流程失败 |

## 2. Topic API

### `/zekeep/joint_states`

类型：

```text
sensor_msgs/msg/JointState
```

QoS：sensor-data

说明：发布 6 轴机械臂关节状态；配置了夹爪时，`name` 末尾还追加 `gripper_joint`、`right_joint`（位置为单指行程 0–0.031 m，总开口为两指行程之和）。6 轴顺序来自底层 `RebotArm.groups["arm"].joint_names`，通常为：

```text
joint1, joint2, joint3, joint4, joint5, joint6
```

字段：

| 字段 | 说明 |
|---|---|
| `name` | 关节名 |
| `position` | 关节角，rad |
| `velocity` | 关节速度，rad/s |
| `effort` | 关节力矩，N*m |

示例：

```bash
ros2 topic echo /zekeep/joint_states --once
```

### `/zekeep/arm_status`

类型：

```text
zekeep_msgs/msg/ArmStatus
```

QoS：TRANSIENT_LOCAL + RELIABLE，depth 1

说明：发布 controller 的控制模式、使能状态、状态机和每个关节的状态码。

字段：

| 字段 | 类型 | 说明 |
|---|---|---|
| `mode` | `string` | 底层模式：`mit` 或 `pos_vel`（由硬件配置决定，无运行时切换 service） |
| `enabled` | `bool` | 控制器使能状态，故障时为 `false`，电机实际状态参见 `per_joint_status_code` |
| `control_loop_active` | `bool` | 底层控制循环是否运行 |
| `state_machine` | `string` | `IDLE`、`TRAJ_RUNNING`、`SERVO_RUNNING`、`LOWLEVEL_STREAMING`、`GRAVITY_COMP`、`SAFE_HOMING`、`SHUTDOWN_FAILED` |
| `joint_names` | `string[]` | 关节名 |
| `per_joint_status_code` | `uint8[]` | 每个关节的底层状态码，`255` 表示反馈缺失或过期 |
| `error_codes` | `string[]` | 当前错误码列表，含 `CONTROL_LOOP_FAULT`、`ENABLE_FAILED`、`MOTOR_DISABLE_UNCONFIRMED` 等 |

示例：

```bash
ros2 topic echo /zekeep/arm_status --once
```

### `/zekeep/joints/<joint>/state`

类型：

```text
zekeep_msgs/msg/JointMotorState
```

QoS：sensor-data

说明：发布单个关节电机状态。`<joint>` 可为 `joint1` 到 `joint6`。

示例：

```bash
ros2 topic echo /zekeep/joints/joint1/state --once
```

### `/zekeep/gripper/state`

类型：

```text
zekeep_msgs/msg/JointMotorState
```

QoS：sensor-data

说明：发布夹爪电机状态。未配置夹爪时不发布。

示例：

```bash
ros2 topic echo /zekeep/gripper/state --once
```

## 3. Service API

### `/zekeep/enable`

类型：

```text
std_srvs/srv/Trigger
```

说明：使能机械臂并启动末端控制循环，保持当前位姿。

示例：

```bash
ros2 service call /zekeep/enable std_srvs/srv/Trigger
```

### `/zekeep/disable`

类型：

```text
std_srvs/srv/Trigger
```

说明：停止重力补偿、停止控制循环并失能机械臂。失能后机械臂无保持力矩，调用前先支撑好机械臂及夹持物。

示例：

```bash
ros2 service call /zekeep/disable std_srvs/srv/Trigger
```

### `/zekeep/stop`

类型：

```text
std_srvs/srv/Trigger
```

说明：停止当前运动（包括回零和重力补偿）并保持当前位置，不失能。

示例：

```bash
ros2 service call /zekeep/stop std_srvs/srv/Trigger {}
```

### `/zekeep/safe_home`

类型：

```text
std_srvs/srv/Trigger
```

说明：先停止重力补偿；如果夹爪已初始化，先把夹爪闭合到 `0.0 rad`，
再沿经 MoveIt 碰撞检查的关节路径回到配置的零位。未配置碰撞检查或安全位时拒绝执行。

示例：

```bash
ros2 service call /zekeep/safe_home std_srvs/srv/Trigger
```

### `/zekeep/return_ready`

类型：

```text
std_srvs/srv/Trigger
```

说明：沿经 MoveIt 碰撞检查的关节路径回到硬件配置 `ready_pose.positions` 的 ready 位，不动夹爪。仅在 `IDLE` 状态接受；未配置 ready 位时拒绝执行。

示例：

```bash
ros2 service call /zekeep/return_ready std_srvs/srv/Trigger {}
```

### `/zekeep/set_zero`

类型：

```text
zekeep_msgs/srv/SetZero
```

请求：

| 字段 | 类型 | 说明 |
|---|---|---|
| `joint_name` | `string` | 空字符串表示全部关节；否则为单个关节名 |
| `confirm` | `bool` | 必须为 `true`，否则拒绝设零（防误触清标定） |

示例：

```bash
ros2 service call /zekeep/set_zero zekeep_msgs/srv/SetZero "{joint_name: '', confirm: true}"
```

单关节：

```bash
ros2 service call /zekeep/set_zero zekeep_msgs/srv/SetZero "{joint_name: 'joint3', confirm: true}"
```

### `/zekeep/move_to_pose_ik`

类型：

```text
zekeep_msgs/srv/MoveToPoseIK
```

说明：只做 IK 求解并返回 `q_solution`，不下发运动目标，适合执行前预检查。需要真正运动时用 `/zekeep/move_to_pose`。机械臂未使能或处于轨迹 / 重力补偿 / 回零状态时拒绝。

请求：

| 字段 | 类型 | 说明 |
|---|---|---|
| `target_pose` | `geometry_msgs/Pose` | 目标末端位姿，默认以 `base_link` 为参考 |

响应：

| 字段 | 类型 | 说明 |
|---|---|---|
| `success` | `bool` | IK 是否成功 |
| `message` | `string` | 结果说明 |
| `q_solution` | `float64[]` | 求解得到的关节角，rad |

示例：

```bash
ros2 service call /zekeep/move_to_pose_ik zekeep_msgs/srv/MoveToPoseIK \
  "{target_pose: {position: {x: 0.30, y: 0.0, z: 0.30}, orientation: {w: 1.0}}}"
```

### `/zekeep/gripper/set`

类型：

```text
zekeep_msgs/srv/SetGripper
```

说明：设置夹爪电机位置，单位 rad，取值须在硬件配置的夹爪开合范围内（闭合 `0.0`、打开上限以配置标定为准）。

请求：

| 字段 | 类型 | 说明 |
|---|---|---|
| `position` | `float64` | 目标夹爪电机位置，rad |
| `max_effort` | `float64` | 预留字段；当前 POS_VEL 控制不使用 |

响应：

| 字段 | 类型 | 说明 |
|---|---|---|
| `success` | `bool` | 是否到达目标 |
| `reached_position` | `float64` | 实际夹爪电机位置，rad |

示例：

```bash
ros2 service call /zekeep/gripper/set zekeep_msgs/srv/SetGripper \
  "{position: 0.65, max_effort: 0.0}"
```

### `/zekeep/gripper/open`

类型：

```text
zekeep_msgs/srv/GripperCommand
```

说明：用位置控制打开夹爪。`position` 为目标夹爪电机角度，单位 rad；传 `0.0`
时使用 controller 默认打开位置。`timeout` 小于等于 `0.0` 时使用默认超时。

请求：

| 字段 | 类型 | 说明 |
|---|---|---|
| `position` | `float64` | 目标夹爪电机位置，rad；`0.0` 表示默认打开位置 |
| `timeout` | `float64` | 等待到位超时，s |

响应：

| 字段 | 类型 | 说明 |
|---|---|---|
| `success` | `bool` | 是否在超时内到达目标 |
| `reached_position` | `float64` | 实际夹爪电机位置，rad |
| `message` | `string` | 结果说明 |

示例：

```bash
ros2 service call /zekeep/gripper/open zekeep_msgs/srv/GripperCommand \
  "{position: 0.0, timeout: 3.0}"
```

### `/zekeep/gripper/close`

类型：

```text
zekeep_msgs/srv/GripperCommand
```

说明：用位置控制闭合夹爪。`position` 为目标夹爪电机角度，单位 rad；传 `0.0`
时使用 controller 默认闭合位置。该接口不做力反馈夹取判断。

示例：

```bash
ros2 service call /zekeep/gripper/close zekeep_msgs/srv/GripperCommand \
  "{position: 0.0, timeout: 3.0}"
```

### `/zekeep/gravity_compensation/start`

类型：

```text
std_srvs/srv/Trigger
```

说明：启动 controller 内部重力补偿闭环。闭环直接使用底层 `RebotArm` 的 `arm` group 状态和 MIT 命令，不通过外部 ROS topic 重写控制器。

实现要点：

- 进入 MIT 模式后锁定当前关节位置，并启动 controller 内部控制循环。
- 使用 `compute_generalized_gravity(q)` 计算重力前馈。
- 对多圈角度反馈做就近连续化，避免 `-4π` 类读数污染锁定目标。

示例：

```bash
ros2 service call /zekeep/gravity_compensation/start std_srvs/srv/Trigger
```

### `/zekeep/gravity_compensation/stop`

类型：

```text
std_srvs/srv/Trigger
```

说明：停止拖动重力补偿，并恢复配置的关节保持模式。当前默认配置模式为 POS_VEL。

示例：

```bash
ros2 service call /zekeep/gravity_compensation/stop std_srvs/srv/Trigger
```

### `/zekeep/gravity_compensation/status`

类型：

```text
std_srvs/srv/Trigger
```

说明：只查询重力补偿是否运行，不改变电机模式或目标。`success=true` 表示运行中，`message` 给出当前状态。

示例：

```bash
ros2 service call /zekeep/gravity_compensation/status std_srvs/srv/Trigger {}
```

## 4. Action API

### `/zekeep/move_to_pose`

类型：

```text
zekeep_msgs/action/MoveToPose
```

说明：末端笛卡尔位姿 action。内部直接调用 SDK `RebotArmEndPose.move_to_traj(...)`，
action 接受目标后返回当前 SDK `get_positions()` / `get_velocities()` 读数到 `message`。

Goal：

| 字段 | 类型 | 说明 |
|---|---|---|
| `target_pose` | `geometry_msgs/Pose` | 目标末端位姿 |
| `duration` | `float64` | 轨迹时长，s |

Result：

| 字段 | 类型 | 说明 |
|---|---|---|
| `success` | `bool` | 是否执行成功 |
| `message` | `string` | 结果说明，包含当前 positions / velocities |
| `final_pose` | `geometry_msgs/Pose` | action 返回时的末端位姿 |

Feedback 字段在消息定义中保留，但当前薄封装实现不发布反馈。

示例：

```bash
ros2 action send_goal /zekeep/move_to_pose zekeep_msgs/action/MoveToPose \
  "{target_pose: {position: {x: 0.30, y: 0.0, z: 0.30}, orientation: {w: 1.0}}, duration: 2.0}"
```

### `/zekeep/follow_joint_trajectory`

类型：

```text
control_msgs/action/FollowJointTrajectory
```

说明：标准关节轨迹 action 兼容入口。当前实现会读取 trajectory 中的所有 point，
按每个 point 的 `time_from_start` 更新 SDK `RebotArmEndPose` 的关节目标。ROS 驱动按硬件配置的
模式发送指令，当前默认使用 POS_VEL。action 存活期间会把当前 `/joint_states` 对应的
positions / velocities 填入 `FollowJointTrajectory.Feedback.actual`。

约束：

- `joint_names` 必须与底层 `RebotArm.groups["arm"].joint_names` 顺序完全一致。
- 每个 trajectory point 必须包含完整 `positions`。
- 轨迹点之间采用三次 Hermite 插值，提交前检查关节位置及速度限位。
- `path_tolerance`、`goal_tolerance` 支持按关节指定位置和速度容差；`0` 沿用默认值，`-1` 取消该项约束。正值加速度容差因当前反馈未包含加速度而被拒绝。

示例：

```bash
ros2 action send_goal /zekeep/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6'],
    points: [{positions: [0.1,0,0,0,0,0], time_from_start: {sec: 5}}]}}"
```

### `/zekeep/gripper/command`

类型：

```text
control_msgs/action/GripperCommand
```

说明：标准夹爪 action。适合行为树、任务编排或 MoveIt 风格接口。

Goal 中 `command.position` 单位为夹爪电机角度 rad。`command.max_effort` 为标准
action 字段，当前 ROS 适配层直接使用 SDK POS_VEL 控制，暂不使用该字段做力矩限制。

示例：

```bash
ros2 action send_goal /zekeep/gripper/command control_msgs/action/GripperCommand \
  "{command: {position: 0.0, max_effort: 0.0}}"
```

### `/zekeep/gripper/grasp`

类型：

```text
zekeep_msgs/action/GripperGrasp
```

说明：力矩闭合抓取：以闭合力矩合拢，接触判定后转保持力矩，并判断是否夹到物体。三个 goal 字段传 `0.0` 时用硬件配置的抓取参数。

Goal：

| 字段 | 类型 | 说明 |
|---|---|---|
| `closing_torque` | `float64` | 闭合力矩，N*m |
| `hold_torque` | `float64` | 保持力矩，N*m |
| `timeout` | `float64` | 超时，s |

Result：`success`、`object_detected`（是否夹到物体）、`final_position`（rad）、`final_torque`（N*m）、`message`。Feedback：`position`、`velocity`、`torque`、`state`。

示例：

```bash
ros2 action send_goal /zekeep/gripper/grasp zekeep_msgs/action/GripperGrasp \
  "{closing_torque: 0.0, hold_torque: 0.0, timeout: 0.0}"
```

## 5. 低层 Command Topic

低层 command topic 面向调试和实验，不建议作为应用层常规运动接口。轨迹运行时的仲裁由 launch 参数 `cmd_arbitration` 控制：

| 值 | 行为 |
|---|---|
| `reject` | 轨迹运行时拒绝低层命令，默认 |
| `preempt` | 轨迹运行时 arm joint 低层命令抢占轨迹 |

低层 command 按控制模式拆分为 MIT、位置速度两类 topic。没有纯速度 command topic，也没有运行时切换模式的 service；模式由硬件配置决定，命令模式与配置不一致时拒绝。

注意：低层 command topic 使用电机原始单位，`pos` 为 rad，`vel` 为 rad/s。
夹爪 service、action 和低层 command 都使用夹爪电机角度 rad。

安全约束：

- 重力补偿、servo 流、安全回零运行时拒绝全部低层 command。
- 轨迹运行时，arm joint 低层 command 默认拒绝；只有 `cmd_arbitration:=preempt` 时才会先停止轨迹再进入低层模式。
- 轨迹运行时，gripper 低层 command 始终拒绝，不抢占 arm 轨迹。
- 低层 command 是调试入口，不做轨迹规划、IK 或 URDF joint limit 校验；应用层运动优先使用 action / service。

### `/zekeep/joints/<joint>/cmd/mit`

类型：

```text
zekeep_msgs/msg/JointMitCmd
```

QoS：RELIABLE，depth 10

说明：单关节 MIT 模式 raw command。`<joint>` 可为 `joint1` 到 `joint6`。

示例：

```bash
ros2 topic pub --once /zekeep/joints/joint1/cmd/mit zekeep_msgs/msg/JointMitCmd \
  "{pos: 0.0, vel: 0.0, kp: 80.0, kd: 4.0, tau: 0.0}"
```

### `/zekeep/joints/<joint>/cmd/pos_vel`

类型：

```text
zekeep_msgs/msg/JointPosVelCmd
```

QoS：RELIABLE，depth 10

说明：单关节位置速度模式 raw command。

示例：

```bash
ros2 topic pub --once /zekeep/joints/joint1/cmd/pos_vel zekeep_msgs/msg/JointPosVelCmd \
  "{pos: 0.1, vlim: 0.2}"
```

### `/zekeep/gripper/cmd/mit`

类型：

```text
zekeep_msgs/msg/JointMitCmd
```

QoS：RELIABLE，depth 10

说明：夹爪 MIT 模式 raw command。

### `/zekeep/gripper/cmd/pos_vel`

类型：

```text
zekeep_msgs/msg/JointPosVelCmd
```

QoS：RELIABLE，depth 10

说明：夹爪位置速度模式 raw command。

## 6. Web / 示教接口

网页控制台相关接口，由 `zekeep_web_tasks`（示教 / 抓取任务）和 `zekeep_web_vision`（相机 / 检测）节点提供，需随网页栈一起启动；只起 driver 时这些接口不存在。运动类网页任务受 motion_authorized 授权和任务租约约束，未授权时拒绝运动。

### Web Topic

| Topic | 类型 | 说明 |
|---|---|---|
| `/zekeep/web/camera/image_raw` | `sensor_msgs/msg/Image` | 相机画面（带检测叠加） |
| `/zekeep/web/vision/detections` | `std_msgs/msg/String` | 检测结果 JSON，含 detection_id、类别、置信度和标定状态 |
| `/zekeep/web_tasks/status` | `std_msgs/msg/String` | 网页任务状态 JSON，含 driver / MoveIt / 使能 / 授权 / 抓取就绪状态 |

### `/zekeep/teach/command`

类型：`zekeep_msgs/srv/WebTeachCommand`。示教命令入口，`command` 为命令名（如 `placement_targets` 查询已配置放置点、`release_object` 释放已夹持物体，以及其余示教会话命令），`name` 为目标名，`supervised` 表示是否有人监督。响应 `status_json` 为当前任务状态 JSON。

### `/zekeep/web_tasks/cancel`

类型：`std_srvs/srv/Trigger`。取消当前网页任务并等待其停稳保持。

### `/zekeep/web/vision/plan`

类型：`zekeep_msgs/srv/WebTeachCommand`。仅 `grasp_backend:=yolo-graspnet` 时存在。`command` 必须为 `plan`，`name` 为 detection_id；对新鲜的 RGB-D 快照做抓取规划，规划结果在响应 `status_json` 中。快照过期或机械臂已移动时拒绝。

### `/zekeep/web_task/lease`

类型：`zekeep_msgs/srv/WebTaskLease`。网页任务租约，controller 用它保证同一时间只有一个网页任务占用机械臂；`owner` 为占用者标识，`acquire` 申请 / 释放，`renew` 续租。这是内部协调接口，普通集成不要直接调用。租约占用期间，外部运动 service / action 会被拒绝；`stop`、`disable`、`move_to_pose_ik`、重力补偿状态查询不受影响。

同理，`/zekeep/web_task/` 前缀下还有一套与 3、4 节同名的内部 service / action（enable、move_to_pose 等），供网页任务在租约内调用，外部集成不要使用。

### `/zekeep/web/grasp`、`/zekeep/web/pick`、`/zekeep/web/place`

类型：`zekeep_msgs/action/WebGrasp`。goal 只有 `detection_id`（来自 `/zekeep/web/vision/detections`）。`web/grasp` 抓取并放置，`web/pick` 只抓取抬升，`web/place` 只放置已夹持物体。feedback 的 `phase` 为当前阶段；result 为 `success` 和 `message`。可取消。

### `/zekeep/web/manipulate`

类型：`zekeep_msgs/action/WebManipulate`。单目标分拣和两色块堆叠。`detection_id` 指定抓取对象，留空则只放置当前已抬升的物体；目的地必须且只能选一个：`target_name`（已示教命名放置点）或 `support_detection_id`（新鲜实测的参照色块）。不接受任意位姿。feedback / result 同 WebGrasp。

### Servo 接口

| 接口 | 类型 | 说明 |
|---|---|---|
| `/zekeep/servo/start` | `std_srvs/srv/Trigger` | 启动六轴 servo 目标流 |
| `/zekeep/servo/start_with_gripper` | `std_srvs/srv/Trigger` | 启动带夹爪的七轴 servo 流 |
| `/zekeep/servo/start_with_gripper_grasp` | `std_srvs/srv/Trigger` | 同上，夹爪走力矩抓取保持 |
| `/zekeep/servo/stop` | `std_srvs/srv/Trigger` | 停止 servo 流并保持当前位置 |
| `/zekeep/servo/require_mit` | `std_srvs/srv/Trigger` | 检查当前配置是否为 MIT 模式 |
| `/zekeep/servo/require_posvel` | `std_srvs/srv/Trigger` | 检查当前配置是否为 POS_VEL 模式 |
| `/zekeep/servo/require_gripper_stream` | `std_srvs/srv/Trigger` | 检查夹爪是否可用 |
| `/zekeep/servo_joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | servo 目标流：每条消息恰好一个 point，含全部六轴（带夹爪时加 `gripper`）的 positions 和 velocities；超时未收到新命令自动停流保持 |

## 7. 自定义消息定义

### `ArmStatus.msg`

```text
std_msgs/Header header
string mode
bool enabled
bool control_loop_active
string state_machine
string[] joint_names
uint8[] per_joint_status_code
string[] error_codes
```

### `JointMotorState.msg`

```text
std_msgs/Header header
string joint_name
float64 position
float64 velocity
float64 torque
uint8 status_code
```

### `JointMitCmd.msg`

```text
float64 pos
float64 vel
float64 kp
float64 kd
float64 tau
builtin_interfaces/Time stamp
```

### `JointPosVelCmd.msg`

```text
float64 pos
float64 vlim
builtin_interfaces/Time stamp
```

### `SetZero.srv`

```text
string joint_name
bool confirm
---
bool success
string message
```

### `MoveToPoseIK.srv`

```text
geometry_msgs/Pose target_pose
---
bool success
string message
float64[] q_solution
```

### `SetGripper.srv`

```text
float64 position
float64 max_effort
---
bool success
float64 reached_position
```

### `GripperCommand.srv`

```text
float64 position
float64 timeout
---
bool success
float64 reached_position
string message
```

### `MoveToPose.action`

```text
geometry_msgs/Pose target_pose
float64 duration
---
bool success
string message
geometry_msgs/Pose final_pose
---
geometry_msgs/Pose current_pose
float64 progress
float64 time_elapsed
```

### `WebTeachCommand.srv`

```text
string command
string name
bool supervised
---
bool success
string message
string status_json
```

### `WebTaskLease.srv`

```text
string owner
bool acquire
bool renew
---
bool success
string message
```

### `GripperGrasp.action`

```text
float64 closing_torque
float64 hold_torque
float64 timeout
---
bool success
bool object_detected
float64 final_position
float64 final_torque
string message
---
float64 position
float64 velocity
float64 torque
string state
```

### `WebGrasp.action`

```text
string detection_id
---
bool success
string message
---
string phase
```

### `WebManipulate.action`

```text
string detection_id
string target_name
string support_detection_id
---
bool success
string message
---
string phase
```

## 8. 推荐调用流程

### 末端位姿移动

```bash
ros2 service call /zekeep/enable std_srvs/srv/Trigger

ros2 action send_goal /zekeep/move_to_pose zekeep_msgs/action/MoveToPose \
  "{target_pose: {position: {x: 0.30, y: 0.0, z: 0.30}, orientation: {w: 1.0}}, duration: 2.0}"

ros2 service call /zekeep/safe_home std_srvs/srv/Trigger
ros2 service call /zekeep/disable std_srvs/srv/Trigger
```

### 夹爪控制

```bash
ros2 service call /zekeep/enable std_srvs/srv/Trigger

ros2 service call /zekeep/gripper/set zekeep_msgs/srv/SetGripper \
  "{position: 0.65, max_effort: 0.0}"

ros2 service call /zekeep/gripper/close zekeep_msgs/srv/GripperCommand \
  "{position: 0.0, timeout: 3.0}"

ros2 service call /zekeep/disable std_srvs/srv/Trigger
```

### 重力补偿

推荐优先使用 demo：

```bash
ros2 run zekeepcontroller GravityCompensation
```

手动服务调用：

```bash
ros2 service call /zekeep/enable std_srvs/srv/Trigger
ros2 service call /zekeep/gravity_compensation/start std_srvs/srv/Trigger
ros2 service call /zekeep/gravity_compensation/stop std_srvs/srv/Trigger
ros2 service call /zekeep/safe_home std_srvs/srv/Trigger
ros2 service call /zekeep/disable std_srvs/srv/Trigger
```

## 9. 集成注意事项

- 所有关节角都使用弧度，不是角度。
- `/follow_joint_trajectory` 按 point 的 `time_from_start` 执行多点关节轨迹。
- `/move_to_pose` 更适合应用层“到达某个末端位姿”的常规使用。
- 重力补偿必须在 controller 内部运行；不要在外部 ROS 节点用 `/joint_states` + raw command 重写高频闭环。
- `/safe_home` 会先闭合夹爪再回零；`/return_ready` 回 ready 位且不动夹爪。两者都要求 MoveIt 碰撞检查可用。
- 夹爪 `open` / `close` service 是位置控制接口，不包含力反馈夹取判断。
- 多机械臂场景中，`arm_namespace` 只解决 ROS graph 命名冲突；TF frame 仍需额外规划 frame 前缀或 URDF 命名。
- 修改 `hardware_manager.py`、`ros_services.py` 或 `ros_actions.py` 后，需要重启 `driver.launch.py` 才会加载新 controller 逻辑。
