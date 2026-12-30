# Zekeeparm HDF5 数采

安装与设备配置见 [数采说明](../../src/zekeep_embodied/README.md)。以下命令均在 Zekeeparm 根目录运行。

| 采集方式 | 命令 | 默认配置 |
| --- | --- | --- |
| 主从臂，Python SDK | `./tools/collect.sh record-h5` | [zekeep_master_slave.yaml](cfg/zekeep_master_slave.yaml) |
| 手柄，Python SDK | `./tools/collect.sh record-h5-joy` | [zekeep_joystick.yaml](cfg/zekeep_joystick.yaml) |
| ROS 2 只读监听 | `./tools/collect.sh record-h5-ros` | [zekeep_ros.yaml](cfg/zekeep_ros.yaml) |

手柄默认使用 [笛卡尔配置](cfg/zikway_cartesian.yaml)，也可指定 [关节配置](cfg/zikway.yaml)。
双相机共用 [record.yaml](../../src/zekeep_embodied/configs/record.yaml)。录制前核对任务描述、采样率和目标目录。

每条示范按 `S` 开始、`E` 保存、`R` 重录、`Q` 退出。默认输出到 `data/aloha_act/zekeep_pick_place/`。文件中的 `/observation/state` 和 `/action` 均为 `[T, 7]` 电机弧度，双相机 JPEG 存在 `/observation/images` 下。

```bash
./tools/collect.sh doctor
./tools/collect.sh visualize-h5 --dataset_dir data/aloha_act/zekeep_pick_place --episode_idx 0 --fps 10
./tools/collect.sh replay-h5 --dataset_dir data/aloha_act/zekeep_pick_place --episode_idx 0 --fps 10
```

回放使用 SDK 控制真机。采集和回放的关节限位来自 [zekeep_hardware.yaml](../../src/zekeep_bringup/config/zekeep_hardware.yaml)。
