# 示范采集、模型与仿真

从项目根目录运行。完整实训须安装 `collect` 和 `models`；两类 MuJoCo 仿真按任务部署。安装命令不连接设备。若单独部署采集或模型环境且系统依赖未安装，先执行 `sudo apt-get install -y git ffmpeg build-essential`。

## 共用数采

**准备：** Conda、`git`、`ffmpeg`、`build-essential`。实际双相机采集还需 `ros` 和 `vision`；离线检查只需 `collect`。安装器会把主臂插件装进 `embodied`，无需额外的 `lerobot` 环境。

```bash
bash tools/install_optional.sh collect
./tools/collect.sh doctor
```

检查前在 `src/zekeep_embodied/configs/record.yaml` 填写任务、设备路径、`installation_id` 和工作区域。仅在现场确认后设置 `workspace.confirmed: true`。相机解释器优先取 `ZKEEP_VISION_PYTHON`，否则使用 `cameras.wrist.python`。图像与数据验收见 [示范采集说明](../src/zekeep_embodied/README.md)；`camera-check` 会打开相机。

## ACT 与 π0.5 模型

**准备：** Conda、`git`、`ffmpeg`、`build-essential`；GPU 训练还须完成 [GPU 配置](GPU_SETUP.md)。两类模型共用 `act` 环境。训练和离线导出无需真机；部署到真机另需 `ros`、`vision`、`collect`。

```bash
bash tools/install_optional.sh models
bash tools/env.sh model python -m pip check
./tools/pi05-model.sh doctor
```

通过标准：依赖检查与模型导入通过。按 [ACT](../src/zekeep_act/README.md) 或 [π0.5](../src/zekeep_embodied/docs/pi05.md) 准备训练数据和权重。π0.5 使用公开基础权重及受许可限制的 tokenizer，按上游要求登录或接受许可后下载：

```bash
bash tools/env.sh model hf download lerobot/pi05_base --local-dir "$HOME/.cache/zekeep/pi05_base"
bash tools/env.sh model python -c 'from transformers import AutoTokenizer; AutoTokenizer.from_pretrained("google/paligemma-3b-pt-224")'
```

## ROS MuJoCo

**准备：** 已安装 `ros`；离屏渲染需要 EGL。

```bash
bash tools/install_optional.sh sim
bash tools/env.sh ros ros2 launch zekeep_bringup web_sim.launch.py python_executable:="${ZKEEP_ROS_VENV:-$PWD/.venv-ros}/bin/python"
```

默认不发布 ROS 话题，启用后使用 `/zekeep_sim/*`。见 [ROS 仿真说明](../src/zekeep_sim/README.md)。

## 独立网页仿真

**准备：** 系统 `python3-venv`、`python3-pip`、Node.js 22+ 和 npm。无需 ROS 或 Conda。

```bash
bash tools/install_optional.sh web-sim
cd web_mujoco
export PATH="$PWD/.venv/bin:$PATH"
npm run dev
```

打开 `http://127.0.0.1:5174`。操作见 [独立网页仿真说明](../web_mujoco/README.md)。
