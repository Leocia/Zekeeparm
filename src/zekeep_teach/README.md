# zekeep_teach

通过 ROS 进行人工监督拖动示教、离散点记录和按录制节奏平滑复现。
电机连接由 `zekeepcontroller` 独占，示教程序不另开串口。

## 启动

先完成[工作区构建](../../README.md)，在独立终端启动真机驱动及 MoveIt。
设置实际 `ZKEEP_WS` 并运行：

```bash
source "$ZKEEP_WS/tools/activate_ros.sh"
ros2 run zekeep_teach teach_replay
```

默认参数位于 `config/default.yaml`。用 `ros2 run zekeep_teach teach_replay --help`
查看命令行选项。命名空间须与驱动一致，默认为 `zekeep`。

## 按键

| 按键 | 行为 |
| --- | --- |
| `T` | 进入重力补偿拖动 |
| 空格 | 记录离散点 |
| `U` | 撤销最后一个离散点 |
| `C` | 开始/停止连续记录；覆盖已有轨迹前询问 |
| `1` | 复现离散点 |
| `2` | 复现连续轨迹 |
| `S` | 保存 |
| `Q` | 请求安全退出、回零和失能 |

复现进行时只接受 `Q`。进入重力补偿可能使能电机，应先支撑机械臂。
标准配置允许人工监督补偿，但动力学尚未标记为验证完成。
退出期间保持驱动和 MoveIt 运行；回零失败应处理故障。

位置采用 ROS 弧度制，遵循当前驱动限位和方向，与独立 LeRobot 角度制配置不同。
详细流程见[拖动示教说明](docs/ros-hand-guided-teaching.md)。

## 连续回放速度与平滑

按 `2` 回放时默认保留全部采样点和录制时间戳，复现快慢与停顿；起点、终点和换向采用保形三次 Hermite 插值，速度连续，不越过每段关节采样范围。回到录制起点仍使用低速并等待稳定。

连续回放先使用 `0.05 s` 时间窗对关节采样做离线平滑，采样点最大调整量限制为 `0.01 rad`，首尾位置不变；随后按原时间轴生成 Hermite 插值。平滑会圆滑停顿和转折的边缘，长停顿内部保持静止。

默认连续回放速度上限 `1.0 rad/s`、加速度设置 `10.0 rad/s²`、最小段时长 `0.05 s`。加速度设置是本次示教回放参数，尚未通过实机跟踪验收，不是厂商额定限制。插值的解析速度或加速度超过上限时，整条路径统一放慢，保留各段时长比例；不是保证任何拖动速度都能原速执行。终端日志会显示录制与回放时长。加速度有界，但不保证加速度在采样点处连续。

`config/default.yaml` 中 `replay_use_recorded_timing: false` 可恢复旧的按距离低速重新计时模式；`replay_max_velocity_rad_s: 0.15` 继续控制回到起点和离散点回放的速度。`replay_smoothing_time_s: 0` 可关闭采样平滑；`replay_max_smoothing_deviation_rad` 限制采样点调整量，不等价于 TCP 的毫米误差保证。现有取消、反馈新鲜度、稳定检查和安全退出流程继续生效。

## 网页实机示教与抓取任务

`web_tasks` 提供网页会话服务，复用现有示教状态、反馈采样、录制节奏平滑回放和安全退出。
当前 `web_tasks` 与 `web_tasks.launch.py` 默认 `motion_authorized=true`（如需只读/禁止执行，
启动时显式传入 `motion_authorized:=false`），启动仍不自动使能。任务通过控制器专用 ROS
入口执行，控制器租约阻止普通运动抢占。会话保存拒绝覆盖同名文件，网页失联请求保持。

完成一次实机回放后，点击“清除本次记录”并确认，当前会话的静止点和连续路径归零。
清除不发送电机指令，不退出会话，也不删除已保存文件；录制或回放中禁止清除。
回放结束处于 HOLD 时，可先清除，再“进入拖动示教”，记录新的点或连续路径后回放。
GUIDING 状态下停止连续录制后也可清除。开始录制不会静默覆盖旧路径。

```bash
ros2 launch zekeep_bringup web_tasks.launch.py perception_root:="$ZKEEP_WS/src/zekeep_grasp"
```

`start_vision=false` 默认不开相机。启动参数与任务入口见
[网页说明](../zekeep_bringup/web/README.md)。抓取只接受新鲜、标定有效且静止采集的目标。
