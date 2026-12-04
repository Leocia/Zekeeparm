# 视觉模块手动补装

正常安装只需执行 `bash setup.sh vision`。下面仅用于安装中断后分步恢复，不需要重装 ROS。两份基础权重为 `yoloe-26l-seg.pt` 和 `mobileclip2_b.ts`。

## 1. 创建 Conda 环境

```bash
source tools/environment.sh
"$ZKEEP_MINIFORGE_DIR/bin/conda" env create -p "$ZKEEP_MINIFORGE_DIR/envs/rebotarm" -f src/zekeep_grasp/environment.yml
```

已有视觉环境时，将 `env create` 改为 `env update`。

## 2. 安装依赖并验证权重

```bash
# 先按 src/zekeep_grasp/environment.yml 创建视觉 Conda 环境；以下命令使用仓库提供的版本约束。
bash tools/env.sh vision python -m pip install -c tools/constraints-vision.txt torch==2.7.1+cu128 torchvision==0.22.1+cu128 torchaudio==2.7.1+cu128 --index-url https://download.pytorch.org/whl/cu128 --extra-index-url https://pypi.org/simple
bash tools/env.sh vision python -m pip install -c tools/constraints-vision.txt -r tools/requirements-vision.txt
bash tools/env.sh vision python -m pip install -c tools/constraints-vision.txt ftfy regex tqdm pynput 'git+https://github.com/ultralytics/CLIP.git@c4b6ea0932a2c0f39a0fa528af5ec4982ff15cab'
bash tools/env.sh vision python -m pip install --no-deps -e ./zekeeparm_SDK
bash tools/env.sh vision python -m pip install -c tools/constraints-vision.txt ultralytics==8.4.35
bash tools/env.sh vision python -m pip install --force-reinstall --no-deps opencv-contrib-python==4.7.0.72
bash tools/env.sh vision python -c 'import ultralytics, numpy; from ultralytics import YOLO, YOLOE; assert ultralytics.__version__ == "8.4.35"; assert numpy.__version__ == "1.26.4"; print("Ultralytics / YOLO / YOLOE：OK")'
bash tools/download_models.sh base
bash tools/env.sh vision python -B tools/check_yolo.py
bash tools/env.sh vision python -m pip check
```

通过标准：两份权重的 SHA-256 校验、空白图像 CPU 推理和 `pip check` 均通过。此步骤不连接相机或机械臂，不安装 GraspNet。若通过 `ZKEEP_DOWNLOAD_MODELS=0` 跳过基础权重，须另运行下载和自检命令。
