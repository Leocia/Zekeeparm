# ZK-EM600 擎栈 示例使用说明 — 素材采集命令清单

本清单与 [ZK-EM600擎栈示例使用说明.docx](../ZK-EM600擎栈示例使用说明.docx) 中的全部配图占位框一一对应。

## 使用方式（两阶段自动回填）

1. 按下表依次拍照或运行命令截图，将图片按**目标文件名**保存到本目录：
   `docs/manual_assets/`（支持 `.png` / `.jpg` / `.jpeg`）。
2. 放完后（哪怕先只放了一部分）直接告诉我，或自行运行以下命令，即可**一键把所有已采集的图片自动替换进 Word 手册并统一排版尺寸**：

```bash
python3 ~/Desktop/Zekeeparm/docs/manual_assets/build_manual.py
```

---

## 待采集素材总表（共 32 张）

| 编号 | 所属章节 | 目标文件名 | 采集方式 | 状态 |
| --- | --- | --- | --- | --- |
| 图 1-1 | 1.1 硬件与软件环境简介 | `fig_1_1.png` | 矢量/示意图 | ✅ 已就绪 |
| 图 1-2 | 1.2 散件组装指南（整机版可跳过） | `fig_1_asm_1_2.png` | 矢量/示意图 | ✅ 已就绪 |
| 图 1-3 | 1.2 散件组装指南（整机版可跳过） | `fig_1_asm_3_4.png` | 矢量/示意图 | ✅ 已就绪 |
| 图 1-4 | 1.2 散件组装指南（整机版可跳过） | `fig_1_asm_5_6.png` | 矢量/示意图 | ✅ 已就绪 |
| 图 1-5 | 1.2 散件组装指南（整机版可跳过） | `fig_1_asm_7.png` | 矢量/示意图 | ✅ 已就绪 |
| 图 1-6 | 1.3 硬件连接与串口确认 | `fig_1_2.png` | 矢量/示意图 | ✅ 已就绪 |
| 图 1-7 | 1.5 机械臂初始化：电机 ID 核对与改号（DMTool） | `fig_1_3.png` | 界面截图 | ✅ 已就绪 |
| 图 1-8 | 1.6 机械臂初始化：机械零位校准与复核（MotorBridge Studio） | `fig_1_4.png` | 界面截图 | ✅ 已就绪 |
| 图 1-9 | 1.6 机械臂初始化：机械零位校准与复核（MotorBridge Studio） | `fig_1_5.png` | 界面截图 | ✅ 已就绪 |
| 图 2-1 | 2.1 启动 MoveIt 2 仿真环境 | `fig_2_1.png` | 界面截图 | ✅ 已就绪 |
| 图 2-2 | 2.2 在 RViz 中拖拽规划与执行运动 | `fig_2_2.png` | 界面截图 | ✅ 已就绪 |
| 图 3-1 | 3.1 启动真机驱动与 MoveIt 2 | `fig_3_1.png` | 界面截图 | ✅ 已就绪 |
| 图 3-2 | 3.2 查看话题与机械臂状态 | `fig_3_2.png` | 终端截图 | ✅ 已就绪 |
| 图 3-3 | 3.3 使能、停止与正常安全退出流程 | `fig_3_2b.png` | 实物拍照 | ✅ 已就绪 |
| 图 3-4 | 3.4 单关节运动控制示例 | `fig_3_3.png` | 终端截图 | ✅ 已就绪 |
| 图 3-5 | 3.5 末端位姿控制示例 | `fig_3_4.png` | 界面截图 | ✅ 已就绪 |
| 图 3-6 | 3.7 重力补偿体验 | `fig_3_5.png` | 终端截图 | ✅ 已就绪 |
| 图 3-7 | 3.8 运动速度、夹爪力度与重力补偿手感调节 | `fig_3_6.png` | 界面截图 | ✅ 已就绪 |
| 图 4-1 | 4.2 离散点示教、连续录制与平滑复现 | `fig_4_1.png` | 终端截图 | ✅ 已就绪 |
| 图 4-2 | 4.3 示教回放速度与平滑参数调整 | `fig_4_2.png` | 界面截图 | ✅ 已就绪 |
| 图 5-1 | 5.1 一键启动网页控制台 | `fig_5_1.png` | 界面截图 | ✅ 已就绪 |
| 图 5-2 | 5.2 网页控制、Pose 预览、示教与 AI 视觉抓取 | `fig_5_2.png` | 界面截图 | ✅ 已就绪 |
| 图 6-1 | 6.1 硬件连接、串口识别与主臂通信检查 | `fig_6_wire.png` | 矢量/示意图 | ✅ 已就绪 |
| 图 6-2 | 6.1 硬件连接、串口识别与主臂通信检查 | `fig_6_1.png` | 矢量/示意图 | ✅ 已就绪 |
| 图 6-3 | 6.2 启动实时主从遥操作 | `fig_6_2.png` | 终端截图 | ✅ 已就绪 |
| 图 6-4 | 6.3 遥操作跟随速度与跟手度调节 | `fig_6_3.png` | 界面截图 | ✅ 已就绪 |
| 图 7-1 | 7.1 相机画面预览 | `fig_7_1.png` | 界面截图 | ✅ 已就绪 |
| 图 7-2 | 7.2 直接 SDK 鼠标点选与连续抓取 | `fig_7_2.png` | 界面截图 | ✅ 已就绪 |
| 图 7-3 | 7.3 视觉抓取速度、高度与分类放置调节 | `fig_7_3.png` | 界面截图 | ✅ 已就绪 |
| 图 7-4 | 7.4 视觉标定（出厂已标定，偏差大时参考） | `fig_7_4.png` | 界面截图 | ✅ 已就绪 |
| 图 8-1 | 8.1 配置 DeepSeek API 密钥与模型参数（tools/environment.sh） | `fig_8_1.png` | 界面截图 | ✅ 已就绪 |
| 图 8-2 | 8.2 桌面语音与文本助手（推荐主入口） | `fig_8_2.png` | 界面截图 | ✅ 已就绪 |

---

## 逐图采集命令与画面要点

### 图 1-1：`fig_1_1.png` — ZK-EM600 擎栈 六自由度机械臂整机外观与各关节（J1–J6、夹爪）示意图

- **所属章节**：1.1 硬件与软件环境简介
- **采集方式**：矢量/示意图
- **画面要点**：展示阳极氧化灰紫机身、J1–J6 达妙电机编号、独立平行夹爪、腕部奥比中光 RGB-D 相机及基坐标系。
- **对应命令**：

```bash
（已按实物配色与 URDF 关节结构生成）
```

### 图 1-2：`fig_1_asm_1_2.png` — 一轴底座组合与二轴支座组合装配爆炸图

- **所属章节**：1.2 散件组装指南（整机版可跳过）
- **采集方式**：矢量/示意图
- **画面要点**：全宽展示一轴底座与二轴支座爆炸图及 BOM 零件清单。
- **对应命令**：

```bash
（按一轴底座 → 二轴支座顺序对照爆炸图与零件清单组装）
```

### 图 1-3：`fig_1_asm_3_4.png` — 三轴大臂组合与四轴小臂组合装配爆炸图

- **所属章节**：1.2 散件组装指南（整机版可跳过）
- **采集方式**：矢量/示意图
- **画面要点**：全宽展示三轴大臂与四轴小臂爆炸图、走线/预装红字提示及 BOM 清单。
- **对应命令**：

```bash
（按三轴大臂 → 四轴小臂顺序对照爆炸图与零件清单组装）
```

### 图 1-4：`fig_1_asm_5_6.png` — 五轴腕部组合与六轴工具端组合装配爆炸图

- **所属章节**：1.2 散件组装指南（整机版可跳过）
- **采集方式**：矢量/示意图
- **画面要点**：全宽展示五轴与六轴装配爆炸图及 BOM 零件清单。
- **对应命令**：

```bash
（按五轴腕部 → 六轴工具端顺序对照爆炸图与零件清单组装）
```

### 图 1-5：`fig_1_asm_7.png` — 七轴夹爪与腕部相机安装架组合装配爆炸图

- **所属章节**：1.2 散件组装指南（整机版可跳过）
- **采集方式**：矢量/示意图
- **画面要点**：全宽展示七轴夹爪组合爆炸图及完整 27 项 BOM 清单。
- **对应命令**：

```bash
（对照七轴夹爪爆炸图与 27 项零件清单组装滑轨、连杆、夹指与相机架）
```

### 图 1-6：`fig_1_2.png` — 硬件接线示意图（信号/电源分离板、XT30 转 XT60、达妙 USB-CAN 驱动板及 RGB-D 相机）

- **所属章节**：1.3 硬件连接与串口确认
- **采集方式**：矢量/示意图
- **画面要点**：展示底座小孔 XT30 2+2 线缆 → 信号/电源分离板 → 达妙 USB-CAN 驱动板 / XT30 转 XT60 接 24V 电源 XT60 母头，以及腕部奥比中光 RGB-D 相机 USB 3.0 连线。
- **对应命令**：

```bash
（已按实物结构与接线拓扑生成）
```

### 图 1-7：`fig_1_3.png` — DMTool 主界面操作顺序、3Pin 单机调试线接法与“参数设置”ID 核对区

- **所属章节**：1.5 机械臂初始化：电机 ID 核对与改号（DMTool）
- **采集方式**：界面截图
- **画面要点**：展示 DMTool 本机主界面（串口/921600/UART/参数设置/禁点校准）、3Pin 单机调试线接法与 CAN ID / Master ID 读写区。
- **对应命令**：

```bash
（双击桌面 DMTool 或运行 ~/.local/opt/DMTool-2.2.4.0/AppRun）
```

### 图 1-8：`fig_1_4.png` — MotorBridge Studio 主界面、2Pin 整臂通信线与 7 轴在线卡片示例

- **所属章节**：1.6 机械臂初始化：机械零位校准与复核（MotorBridge Studio）
- **采集方式**：界面截图
- **画面要点**：展示 MotorBridge Studio 中文机械臂模式、网关连接、型号选择、扫描全部关节、2Pin 整臂线及 7 轴在线卡片。
- **对应命令**：

```bash
ls -l /dev/serial/by-id/
motorbridge-gateway -- --bind 127.0.0.1:9002 \
  --vendor damiao --transport dm-serial \
  --serial-port /dev/ttyACM0 --serial-baud 921600
```

### 图 1-9：`fig_1_5.png` — 校零原理、机械零位参考姿态与 MotorBridge Studio 单轴复核要点

- **所属章节**：1.6 机械臂初始化：机械零位校准与复核（MotorBridge Studio）
- **采集方式**：界面截图
- **画面要点**：展示校零起算点原理、斜视/侧视机械零位基准姿态及单轴卡片“刷新状态”复核通过条件。
- **对应命令**：

```bash
（对齐机械零位后在 MotorBridge Studio 执行“全部校零”并逐轴点击“刷新状态”复核）
```

### 图 2-1：`fig_2_1.png` — MoveIt 2 无真机仿真环境（demo.launch.py）启动后的 RViz 界面

- **所属章节**：2.1 启动 MoveIt 2 仿真环境
- **采集方式**：界面截图
- **画面要点**：等待 RViz 加载出六轴机械臂 3D 模型与左侧 MotionPlanning 面板后，截取 RViz 主窗口。
- **对应命令**：

```bash
cd ~/Desktop/Zekeeparm
source tools/activate_ros.sh
ros2 launch zekeep_moveit_config demo.launch.py
```

### 图 2-2：`fig_2_2.png` — 在 RViz 中拖拽末端交互球或选择命名姿态并执行 Plan & Execute

- **所属章节**：2.2 在 RViz 中拖拽规划与执行运动
- **采集方式**：界面截图
- **画面要点**：在 MotionPlanning → Planning 标签页拖拽蓝色末端球（或将 Goal State 选为 ready_pose），截出橙色目标虚影和 Plan & Execute 按钮。
- **对应命令**：

```bash
（沿用图 2-1 已启动的 RViz 窗口）
```

### 图 3-1：`fig_3_1.png` — 真机驱动（driver.launch.py）与 MoveIt（hardware.launch.py）启动成功画面

- **所属章节**：3.1 启动真机驱动与 MoveIt 2
- **采集方式**：界面截图
- **画面要点**：建议左右分屏截取驱动终端正常日志与 MoveIt RViz 同步显示真机当前姿态的画面。
- **对应命令**：

```bash
# 终端 1：
cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh
ros2 launch zekeep_bringup driver.launch.py channel:=/dev/ttyACM0

# 终端 2：
cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh
ros2 launch zekeep_moveit_config hardware.launch.py arm_namespace:=zekeep
```

### 图 3-2：`fig_3_2.png` — 终端查看 /zekeep/arm_status 与 /zekeep/joint_states 反馈数据

- **所属章节**：3.2 查看话题与机械臂状态
- **采集方式**：终端截图
- **画面要点**：截取包含话题列表、`arm_status`（`enabled`、`state_machine`、`error_codes`）以及 `joint_states` 6 轴角度的输出。
- **对应命令**：

```bash
cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh
ros2 topic list | grep /zekeep
ros2 topic echo /zekeep/arm_status --once
ros2 topic echo /zekeep/joint_states --once
```

### 图 3-3：`fig_3_2b.png` — 使能成功后各关节达妙电机指示灯由红转绿示意

- **所属章节**：3.3 使能、停止与正常安全退出流程
- **采集方式**：实物拍照
- **画面要点**：展示使能成功后达妙关节电机指示灯常亮绿灯状态。
- **对应命令**：

```bash
ros2 service call /zekeep/enable std_srvs/srv/Trigger '{}'
```

### 图 3-4：`fig_3_3.png` — 执行单关节运动 MoveTo 并返回 error_code=0 的终端输出

- **所属章节**：3.4 单关节运动控制示例
- **采集方式**：终端截图
- **画面要点**：截取命令执行过程中打印的 `actual=...` 反馈行及末尾 `error_code=0` 成功提示。
- **对应命令**：

```bash
# 请先读取 joint1 当前角度 q0，再将下述 --position 替换为 q0 + 0.05
cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh
ros2 run zekeepcontroller MoveTo --joint joint1 --position <q0+0.05> --duration 3
```

### 图 3-5：`fig_3_4.png` — 末端位姿控制（MoveToPose）终端输出与 RViz 到位效果

- **所属章节**：3.5 末端位姿控制示例
- **采集方式**：界面截图
- **画面要点**：截取 IK 预检查与 MoveToPose 执行成功输出，以及 RViz 中机械臂运动到目标位姿的对比画面。
- **对应命令**：

```bash
cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh
ros2 run zekeepcontroller MoveToPose --ik-only \
  --x 0.30 --y 0.00 --z 0.30 --qx 0.5 --qy 0.5 --qz 0.5 --qw 0.5
ros2 run zekeepcontroller MoveToPose \
  --x 0.30 --y 0.00 --z 0.30 --qx 0.5 --qy 0.5 --qz 0.5 --qw 0.5 --duration 3.0
```

### 图 3-6：`fig_3_5.png` — 重力补偿服务启动与停止终端返回示例

- **所属章节**：3.7 重力补偿体验
- **采集方式**：终端截图
- **画面要点**：截取重力补偿启动（gravity compensation started）与停止（gravity compensation stopped）的终端响应。
- **对应命令**：

```bash
ros2 service call /zekeep/gravity_compensation/start std_srvs/srv/Trigger '{}'
ros2 service call /zekeep/gravity_compensation/stop std_srvs/srv/Trigger '{}'
```

### 图 3-7：`fig_3_6.png` — 在 VS Code 中修改 zekeep_hardware.yaml 速度、夹爪力度与重力补偿手感参数

- **所属章节**：3.8 运动速度、夹爪力度与重力补偿手感调节
- **采集方式**：界面截图
- **画面要点**：截取 VS Code 编辑区，清晰展示 `gripper.grasp`、`control`（`pos_vel` / `mit_kp/kd`）及 `gravity_compensation`（`kp/kd/tau_scale`）参数段（可分两张截给我拼合并加高亮标注）。
- **对应命令**：

```bash
code ~/Desktop/Zekeeparm/src/zekeep_bringup/config/zekeep_hardware.yaml
```

### 图 4-1：`fig_4_1.png` — 终端拖动示教（teach_replay）交互界面与轨迹复现日志

- **所属章节**：4.2 离散点示教、连续录制与平滑复现
- **采集方式**：终端截图
- **画面要点**：按 T 进入拖动示教、记录离散点或连续轨迹后按 1/2 复现，截取清晰显示状态提示与录制/回放时长的终端界面。
- **对应命令**：

```bash
# 确保终端 1 驱动与终端 2 MoveIt 已运行
cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh
ros2 run zekeep_teach teach_replay
```

### 图 4-2：`fig_4_2.png` — 在 VS Code 中修改 src/zekeep_teach/config/default.yaml 示教回放参数

- **所属章节**：4.3 示教回放速度与平滑参数调整
- **采集方式**：界面截图
- **画面要点**：截取完整 VS Code 窗口，左侧资源管理器显示 `src/zekeep_teach/config/default.yaml` 路径，编辑区清晰展示 `teaching:` 下的速度与平滑参数。
- **对应命令**：

```bash
code ~/Desktop/Zekeeparm/src/zekeep_teach/config/default.yaml
```

### 图 5-1：`fig_5_1.png` — Web 上位机控制台主界面（http://127.0.0.1:3001）与 3D 模型联动

- **所属章节**：5.1 一键启动网页控制台
- **采集方式**：界面截图
- **画面要点**：浏览器最大化打开 `http://127.0.0.1:3001`，确认连接 `ws://127.0.0.1:9090` 正常且 3D 机械臂模型加载完成后整窗截图。
- **对应命令**：

```bash
cd ~/Desktop/Zekeeparm
./tools/start_web.sh
# 浏览器打开 http://127.0.0.1:3001
```

### 图 5-2：`fig_5_2.png` — Web 控制台控制锁、Pose 目标预览与 3D TCP 拖拽面板

- **所属章节**：5.2 网页控制、Pose 预览、示教与 AI 视觉抓取
- **采集方式**：界面截图
- **画面要点**：截出 3D 视图中的目标小球/半透明目标虚影，以及右侧关节滑块、Pose 输入框和控制锁开关区域。
- **对应命令**：

```bash
（沿用图 5-1 网页界面，点击“获取当前 Pose”并微调 X/Y/Z 后点击“预览目标”）
```

### 图 6-1：`fig_6_wire.png` — 主从遥操作臂硬件接线示意图（七轴舵机主臂、ZLink V1.0.3、达妙 USB-CAN 及双路供电）

- **所属章节**：6.1 硬件连接、串口识别与主臂通信检查
- **采集方式**：矢量/示意图
- **画面要点**：展示七轴舵机主臂经总线舵机线→ZLink V1.0.3 转接板→USB-C (/dev/ttyUSB0) 与 12V 2A 电源，以及 ZK-EM600 擎栈从臂经分离板→达妙 USB-CAN (/dev/ttyACM0) 与 24V 电源接入 Ubuntu 主机。
- **对应命令**：

```bash
（已内置高清硬件接线示意图：docs/manual_assets/fig_6_wire.png）
```

### 图 6-2：`fig_6_1.png` — 七轴舵机主臂各关节位置（含 J1 底座内置）与启动机械零位姿态示意图

- **所属章节**：6.1 硬件连接、串口识别与主臂通信检查
- **采集方式**：矢量/示意图
- **画面要点**：展示主臂折叠机械零位姿态、J1（001）底座内置剖视与俯视朝向基准、J2/J3（2400±60）启动强校验零位、展开态 7 轴位置对照及 PWM 速查表。
- **对应命令**：

```bash
（已内置高清主臂零位与 J1–J7 位置示意图：docs/manual_assets/fig_6_1.png）
```

### 图 6-3：`fig_6_2.png` — 主臂舵机自检（servo_probe.py）与 50 Hz 实时遥操作运行终端输出

- **所属章节**：6.2 启动实时主从遥操作
- **采集方式**：终端截图
- **画面要点**：截取舵机 001~007 通信正常输出以及 `zhongling-teleoperate` 打印 `Teleop: 49.x Hz ... target 50 Hz` 的实时运行日志。
- **对应命令**：

```bash
cd ~/Desktop/Zekeeparm
# 1. 主臂 001~007 舵机只读自检：
bash tools/env.sh teleop python src/zekeep_teleop/tools/servo_probe.py --port /dev/ttyUSB0 --start 1 --end 7

# 2. 启动实时主从遥操作（先关闭 ROS 驱动）：
bash tools/env.sh teleop zhongling-teleoperate --config_path=src/zekeep_teleop/configs/zhongling_b601_teleop.yaml
```

### 图 6-4：`fig_6_3.png` — 在 VS Code 中修改 zhongling_b601_teleop.yaml 遥操作速度与跟手度参数

- **所属章节**：6.3 遥操作跟随速度与跟手度调节
- **采集方式**：界面截图
- **画面要点**：截取 VS Code 编辑区，清晰展示 `pos_vel_velocity`、`smoothing_time_constant_s`、`max_step_deg`、`max_velocity_deg_s` 与 `fps` 行（发给我可帮你加高亮标注）。
- **对应命令**：

```bash
code ~/Desktop/Zekeeparm/src/zekeep_teleop/configs/zhongling_b601_teleop.yaml
```

### 图 7-1：`fig_7_1.png` — RGB-D 相机实时预览窗口（彩色画面与深度伪彩视图）

- **所属章节**：7.1 相机画面预览
- **采集方式**：界面截图
- **画面要点**：相机对准桌面色块，按键盘 `D` 开启深度图对比视图后截取预览窗口画面。
- **对应命令**：

```bash
cd ~/Desktop/Zekeeparm
bash tools/env.sh vision python src/zekeep_grasp/scripts/camera_preview.py
```

### 图 7-2：`fig_7_2.png` — 直接 SDK 鼠标点选抓取（click_grasp.py）识别画面与全流程终端日志解析

- **所属章节**：7.2 直接 SDK 鼠标点选与连续抓取
- **采集方式**：界面截图
- **画面要点**：包含实时识别画面、点击目标后的 OBB 抓取点定位画面以及带阶段标注的抓取全流程终端日志。
- **对应命令**：

```bash
cd ~/Desktop/Zekeeparm
bash tools/env.sh vision python src/zekeep_grasp/scripts/click_grasp.py
```

### 图 7-3：`fig_7_3.png` — 在 VS Code 中修改 src/zekeep_grasp/config/default.yaml 视觉抓取速度与放置参数

- **所属章节**：7.3 视觉抓取速度、高度与分类放置调节
- **采集方式**：界面截图
- **画面要点**：截取 VS Code 编辑区，清晰展示 `yolo.custom_classes`、`place`（等待/时长/分类放置点）及 `grasp_pipeline.grasp`（预抓/抬升高度）参数（可分两张发我拼合标注）。
- **对应命令**：

```bash
code ~/Desktop/Zekeeparm/src/zekeep_grasp/config/default.yaml
```

### 图 7-4：`fig_7_4.png` — 眼在手上标定（ArUco 多角度检测预览与终端手动采集记录示例）

- **所属章节**：7.4 视觉标定（出厂已标定，偏差大时参考）
- **采集方式**：界面截图
- **画面要点**：拍摄桌面固定 ArUco 标定板与机械臂末端相机的相对位置，或截取标定程序检测到角点后的预览窗口。
- **对应命令**：

```bash
cd ~/Desktop/Zekeeparm
bash tools/env.sh ros python src/zekeep_grasp/scripts/collect_handeye_eih.py --manual
```

### 图 8-1：`fig_8_1.png` — 在 VS Code 中配置 tools/environment.sh 的 DeepSeek API 密钥与模型参数

- **所属章节**：8.1 配置 DeepSeek API 密钥与模型参数（tools/environment.sh）
- **采集方式**：界面截图
- **画面要点**：展示 `tools/environment.sh` 末尾 `DeepSeek / LLM 配置` 段的密钥、接口地址、模型名与代理配置。
- **对应命令**：

```bash
code ~/Desktop/Zekeeparm/tools/environment.sh
```

### 图 8-2：`fig_8_2.png` — 桌面语音与文本助手（ros2 run zekeep_llm desktop --authorize-motion）主界面

- **所属章节**：8.2 桌面语音与文本助手（推荐主入口）
- **采集方式**：界面截图
- **画面要点**：展示桌面助手左侧常用任务快捷栏、多轮对话窗口、底部语音录音/取消/发送栏与顶部执行日志按钮。
- **对应命令**：

```bash
cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh
ros2 run zekeep_llm desktop --authorize-motion
```
