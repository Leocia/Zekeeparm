# 第三方来源与安装边界

本文件记录依赖与来源，不替代上游完整许可，也不为未标注许可的文件补授许可。

- 网页随附 Three.js r128，保留 [MIT 许可证](../src/zekeep_bringup/web/public/lib/LICENSE-three.txt)，来源见 [Three.js r128](https://github.com/mrdoob/three.js/tree/r128)。网页内置 URDFLoader 的具体构建版本待核对。
- `web_mujoco` 的网页实现来自 [Rebot_Arm_AGV](https://github.com/Yang-Ci/Rebot_Arm_AGV/tree/445b48d5fd9fef8050c8a9ef5fd6ab32e3ace5cf/web_mujoco)，来源信息见 [仿真说明](../web_mujoco/README.md)。
- ROS 2、MoveIt、Pinocchio、MuJoCo、LeRobot、PyTorch 等按各自上游许可使用。
- Ultralytics YOLOE 与 MobileCLIP 模型由用户按需从官方发布下载；代码及模型许可分别以原发布者为准。
- GraspNet 源码、checkpoint 不随包分发，也不由基础安装器下载。下载前须阅读并接受 [GraspNet License](https://github.com/graspnet/graspnet-baseline/blob/main/LICENSE)，再从 [目录说明](../third_party/README.md)列出的官方原址自行下载。
- π0.5 与 tokenizer 可能需要登录和接受模型许可；凭据由部署者自行配置，不随源码保存。
- `third_party/openpi/` 基于 Physical Intelligence OpenPI 及 IMETA-Robotics/openpi（`imeta_robotics` 分支），保留其 `LICENSE` 与 `LICENSE_GEMMA.txt`，按上游许可使用。
- `third_party/aloha_act/` 基于 Tony Zhao ALOHA ACT、Facebook DETR 与 IMETA-Robotics 仓库，保留现有上游许可。
- `third_party/data_collection/` 基于 IMETA-Robotics 仓库的 `humble` 分支。该目录及所记录的上游提交未找到许可证，公开分发前须确认授权。

本仓库和原始源码交付包不包含模型权重、训练数据或用户凭据；部署时由使用者按文档获取所需依赖与模型。
