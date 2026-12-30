# zekeep_shadow：网页视觉与 ROS 抓取后端

本包为网页控制台、任务编排与文本 AI 视觉提供共享的 RGB-D 预览和 ROS/MoveIt 抓取执行后端（原独立红色方块视觉跟随节点已移除）。

## 核心组件

- `web_vision`（可执行入口）：并行打开 RGB-D 相机与初始化视觉管线以缩短启动时间，直接校验相机驱动运行时内参（不依赖旧 `intrinsics.npz`），发布 `/zekeep/web/camera/image_raw` 和 `/zekeep/web/vision/detections`，不打开电机连接。
- `perception_pipeline.py`、`web_grasp.py`、`web_pipeline_grasp.py`、`stacking.py`、`tracking.py`：供 `zekeep_bringup`、`zekeep_teach` 与 `zekeep_llm` 调用的感知与抓放任务后端。

## 启动方式

网页一键启动见 `tools/start_web.sh` 与 [网页说明](../zekeep_bringup/web/README.md)；独立任务服务可通过 `zekeep_bringup web_tasks.launch.py start_vision:=true` 显式启动。
