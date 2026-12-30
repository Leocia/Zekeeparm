# 实训指导书定稿配套工程

基于 Zekeeparm-Practicum 的 final-draft 提交 `d2afbcca3bc915a39dc6663030667f1c39ace427` 对齐。学生工程部署在 `~/Desktop/Zekeeparm`，随书包单独解压为 `~/zk_lab`。项目一至三的隔离仿真构建方式见随书包 `说明_项目一至三.md`，完整 ROS、视觉、遥操作、数采和模型环境按 [安装指南](INSTALL_PORTABLE.md) 预先准备。

| 项目 | 课程工程入口 |
| --- | --- |
| 一 | `node src/zekeep_bringup/web/server.js` |
| 二、三 | `ros2 launch zekeep_moveit_config demo.launch.py`，`training_box_collision` |
| 四 | `tools/activate_ros.sh`、`driver.launch.py`、`hardware.launch.py`、`web.launch.py`、`teach_replay` |
| 五 | `src/zekeep_bringup/config/carry_params.yaml`、`carry_node.py`、`carry.launch.py`；随书 `p5/station.py` 为分段执行入口 |
| 六 | `src/zekeep_grasp/scripts/camera_preview.py`、`p6/capture.py`、`collect_handeye_eih.py` |
| 七 | `lab/detect.py`、`lab/candidates.py`、`p6/inspect_frame.py` 与 `p6/sample` |
| 八 | `tools/collect.sh`、`src/zekeep_embodied/configs/record.yaml`、主从遥操作配置 |
| 九 | `tools/act.sh`、`third_party/aloha_act/task_config.py` |
| 十 | `tools/pi05-model.sh` 与共用 ACT 导出数据 |

随书离线练习及历史数据保存在独立的 `zk_lab`。`p6/sample` 是定稿中项目七再次推理所需的固定 RGB-D 样本，其内参只供该帧使用。

交付标定的夹爪角度上限为 1.30 rad，对应总开口 62 mm。ROS 模型单指位移上限为 0.031 m。旧设备曾记录更早的停止点，真机运行前必须实测本机开合行程、间距及负载保护，再核准目标和设备配置。项目五 `approved.yaml` 仍由工位负责人建立，禁止使用仿真 YAML 代替。硬件模板将运动授权、重力试验授权及动力学验证状态设为 false。driver.launch.py 和一键网页入口会授予运动和监督试验权限。

定稿正文、随书项目五脚本与课程工程的夹爪软件上限统一为 1.30 rad。历史源码摘录和采样档案仍为对应实验的原始记录。
