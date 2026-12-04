# 新设备配置与标定

以下命令均在项目根目录执行。更换机械臂、相机或安装布局后，重新核对身份和标定结果；不要沿用原设备身份。

## 1. 登记设备

配置文件：`src/zekeep_grasp/config/default.yaml`。

| 字段 | 填写方法 |
| --- | --- |
| `camera.serial` | 只连接目标相机，运行下方脚本读取并写入 |
| `robot.id` | 填写非空的机械臂编号，如 `zekeep_arm_01`；不同机械臂使用不同编号 |
| `calibration.installation_id` | 填写非空的安装布局编号，如 `desk_A_v1`；任一设备位置或工作区布局改变后更新 |

`robot.id` 和 `calibration.installation_id` 填在现有 YAML 节点下，不覆盖整个文件。使用多台机械臂时，另行配置各自串口和 ROS 命名空间。

```bash
bash tools/env.sh vision python src/zekeep_grasp/scripts/read_camera_serial.py
```

## 2. 保存内参并核验手眼标定

按实训需求设定相机图像尺寸与预设，再保存内参：

```bash
bash tools/env.sh vision python src/zekeep_grasp/scripts/save_orbbec_intrinsics.py
```

内参保存至 `src/zekeep_grasp/config/calibration/orbbec_gemini2/intrinsics.npz`。更换相机或改变图像配置后重新保存。此命令不计算手眼标定；随包提供的手眼和颜色标定也须在当前安装条件下核验。

## 3. 核验设备与工作区

- 检查串口、零位、方向、夹爪行程、TCP 和桌面几何。运动授权默认关闭，现场核验后方可开启。自动标定姿态和固定放置点也须现场验证。
- 主从遥操作须另设两端设备 ID 并完成零位标定，不使用 `robot.id` 寻址。
- ACT／π0.5 采集须配置全局相机，并在 `src/zekeep_embodied/configs/record.yaml` 填写相同的 `installation_id` 和工作区域；仅经现场核验后设置 `workspace.confirmed: true`。
