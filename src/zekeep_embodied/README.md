# Zekeeparm 双相机底盘与 HDF5 数采入口

本目录保留供 `third_party/data_collection`、`third_party/aloha_act` 与 `third_party/openpi` 共用的双相机驱动与配置：
- `src/zekeep_embodied/cameras.py`、`orbbec_worker.py`：腕部 Orbbec 独立子进程 + 全局 C100 V4L2/OpenCV 采集。
- `configs/record.yaml`：双相机设备路径与画质参数。
- `tools/run.sh`、`tools/run_ros.sh`：分别运行 SDK 数采和 ROS 数采。标准安装中 SDK 数采使用 OpenPI 的 Python 3.11，ROS 数采使用 `zekeeparm` 的 Python 3.10。

## 常用命令

```bash
# 标准安装已包含数采。单独安装时执行
bash tools/install_optional.sh openpi
./tools/collect.sh doctor
./tools/collect.sh camera-check --seconds 5

# 纯 Python SDK 主从采集，直接保存 episode_*.hdf5 ([S]开始 / [E]保存 / [R]重录 / [Q]退出)
./tools/collect.sh record-h5

# 纯 Python SDK 手柄采集，无需 ROS 2，直接保存 episode_*.hdf5
./tools/collect.sh record-h5-joy

# HDF5 可视化与真机回放
./tools/collect.sh visualize-h5 --dataset_dir data/aloha_act/zekeep_pick_place --episode_idx 0 --fps 10
./tools/collect.sh replay-h5 --dataset_dir data/aloha_act/zekeep_pick_place --episode_idx 0 --fps 10
```

策略训练与真机推理见：
- ACT（`third_party/aloha_act`）：[src/zekeep_act/README.md](../zekeep_act/README.md)
- π0 / π0.5（`third_party/openpi`）：[docs/pi05.md](docs/pi05.md)
