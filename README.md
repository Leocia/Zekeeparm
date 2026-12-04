# Zekeeparm 源码交付包

本项目面向 Ubuntu 22.04 x86_64，ROS 模块使用 ROS 2 Humble。源码包包含程序源码、机器人模型（URDF、STL）及随包提供的手眼标定和颜色标定文件，不包含模型权重、训练数据、密钥、虚拟环境或编译产物。

## 首次安装

本节适用于完整实训环境。实训计算机须配备受支持的 NVIDIA GPU，依次准备 NVIDIA 驱动、CUDA Toolkit、项目模块和 GraspNet。软件安装期间无需连接机械臂或相机。

### 1. 获取并校验源码

安装需要网络连接和 `sudo` 权限。可从 GitHub 下载源码 ZIP 并解压；已安装 Git 时，也可执行：

```bash
git clone https://github.com/Leocia/Zekeeparm.git Zekeeparm_ws
cd Zekeeparm_ws
```

使用 ZIP 时，进入解压后包含 `setup.sh` 的目录。该目录即项目根目录，可放在空间充足的 Linux 文件系统中，不限于用户主目录。在项目根目录执行：

```bash
if [ -f MANIFEST.sha256 ]; then
  sha256sum -c MANIFEST.sha256 && python3 -B tools/check_delivery.py
else
  python3 -B tools/check_delivery.py
fi
```

`MANIFEST.sha256` 仅用于校验尚未安装或修改的源码。若校验失败，应停止安装并重新下载同一版本；仍然失败时，向交付方提供失败的文件名及错误信息。未附清单时，只能进行源码结构和语法检查，不能确认文件哈希与交付清单一致。

### 2. 准备 Miniforge

`ros`、`vision`、`teleop`、`collect` 和 `models` 模块需要 Conda。已有可用的 Miniforge 或 Miniconda 时，可跳过下载安装。首次安装 Miniforge 时执行下列命令；若系统尚未安装 `curl`，先执行 `sudo apt-get install -y curl`。

```bash
mkdir -p "$HOME/Downloads"
cd "$HOME/Downloads"
version=26.9.4-2
installer="Miniforge3-${version}-Linux-x86_64.sh"
base="https://github.com/conda-forge/miniforge/releases/download/$version"
curl -fLO --retry 3 "$base/$installer" &&
  curl -fLO --retry 3 "$base/$installer.sha256" &&
  sha256sum -c "$installer.sha256" &&
  bash "$installer" -b -p "$HOME/miniforge3"
```

安装脚本和校验文件须来自同一 [Miniforge 官方发行版](https://github.com/conda-forge/miniforge/releases/tag/26.9.4-2)，文件名须包含相同版本号。SHA-256 校验通过后才执行安装脚本。若使用非默认位置，请修改上面 `-p` 指定的目录，并在安装项目模块或运行项目前设置：

```bash
export ZKEEP_MINIFORGE_DIR="/实际/Miniforge目录"
"$ZKEEP_MINIFORGE_DIR/bin/conda" --version
```

默认目录为 `~/miniforge3`，使用该目录时无需设置变量。已有 Conda 可通过 `conda info --base` 查询安装目录。也可在 `tools/environment.sh` 中设置默认目录；终端中已导出的变量优先。无需执行 `conda init`。

### 3. 安装 NVIDIA 驱动与 CUDA Toolkit

按 [GPU 配置](docs/GPU_SETUP.md) 第 1–3 节操作：安装适配实际显卡的 NVIDIA 驱动，重启后用 `nvidia-smi` 确认驱动可以识别显卡；再安装 CUDA Toolkit 12.8.1 和 GCC/G++ 11，核对 `nvcc --version` 和编译器版本。已有符合要求的驱动或 Toolkit 时，验证后沿用，不重复安装。项目脚本不会安装或升级驱动与 Toolkit。

### 4. 安装实训模块

打开未加载其他 ROS 工作空间的终端，进入项目根目录。使用非默认 Conda 安装目录时，先确认当前终端中的 `ZKEEP_MINIFORGE_DIR` 指向该目录。安装前按 [空间与安装位置](docs/INSTALL_PORTABLE.md#空间与安装位置) 检查项目、Conda 和临时文件目录所在分区的可用空间。

按下表顺序逐项安装。每次只传入一个模块参数，当前步骤通过后再执行下一步。

| 顺序 | 安装内容 | 安装命令或说明 | 完成标准 |
| --- | --- | --- | --- |
| 1 | ROS、SDK 与 MoveIt | `bash setup.sh ros` | SDK 自检通过，MoveIt 仿真能收到关节反馈 |
| 2 | 视觉环境和基础权重 | `bash setup.sh vision` | YOLOE-26L 和 MobileCLIP 权重校验通过；按 [GPU 验证](docs/GPU_SETUP.md#4-项目安装后的检查) 确认 PyTorch 可以使用显卡 |
| 3 | GraspNet | 按 [GraspNet 安装说明](third_party/README.md) 准备源码、API 和权重，并在目标机编译 CUDA 扩展 | 抓取后端可导入，`checkpoint-rs.tar` 校验通过 |
| 4 | 独立主从遥操作 | `bash setup.sh teleop` | 依赖及主从插件导入通过；按 [舵机网页说明](src/zekeep_teleop/src/servo_gui/README.md) 验证模拟模式 |
| 5 | 示范采集 | `bash tools/install_optional.sh collect` | 采集程序和主臂插件可导入，按 [数采说明](docs/OPTIONAL_MODULES.md#共用数采) 运行配置检查 |
| 6 | ACT 与 π0.5 环境 | `bash tools/install_optional.sh models` | 依赖及模型接口导入通过，按 [模型说明](docs/OPTIONAL_MODULES.md#act-与-π05-模型) 准备课程所需的权重与数据 |

`collect` 和 `models` 使用独立环境。脚本名中的 `optional` 表示这些模块由单独的入口安装；完整实训流程仍需执行。两类 MuJoCo 仿真有独立安装入口，若课程使用其中一种，按 [仿真模块说明](docs/OPTIONAL_MODULES.md#ros-mujoco) 部署。

### 5. 验证软件环境

先运行下列命令，验证 ROS 环境和 MoveIt 仿真：

```bash
bash tools/env.sh ros python -B tools/check_sdk.py
bash tools/env.sh ros ros2 launch zekeep_moveit_config demo.launch.py
```

确认 RViz 显示机械臂模型，再按 [ROS 仿真基础检查](docs/INSTALL_PORTABLE.md#1-rossdkmoveit-与控制网页) 核对关节反馈和控制器状态。这是 ROS 模块的验证步骤，不代替其他模块自检。软件安装和上述自检无需连接机械臂或相机；进入真机实训前，按 [新设备配置与标定](#新设备配置与标定) 完成设备核验。

## 功能与模块对应关系

下表用于查找各功能所依赖的模块。完整实训的安装顺序以上一节为准；系统依赖、环境版本和验证方法见 [分模块安装说明](docs/INSTALL_PORTABLE.md)。安装器会更新目标位置已有的同名环境，安装前应核对 Conda 目录。

| 要使用的功能 | 需要安装 | 安装顺序 |
| --- | --- | --- |
| ROS 驱动、MoveIt、网页、固定点搬运、拖动示教、手柄、终端 LLM | `ros` | `bash setup.sh ros` |
| 相机、标定、YOLOE、直接 SDK 视觉功能 | `vision` | `bash setup.sh vision`；GraspNet 抓取另按下一行补齐 |
| 原 YOLO＋GraspNet 抓取后端 | `vision` + GraspNet | 先装 `vision`，再按 [GraspNet 步骤](third_party/README.md)安装源码、API、扩展和 checkpoint |
| 网页相机抓取、分拣、堆叠及对应的 LLM 任务 | `ros` + `vision` + GraspNet | 依次安装 `ros`、`vision` 和 GraspNet；见 [模块组合](docs/INSTALL_PORTABLE.md#按实际功能组合模块) |
| 视觉跟随 | `ros` + `vision` | 分别安装两个模块，并配置相机 |
| 独立主从遥操作、舵机配置工具 | `teleop` | `bash setup.sh teleop`；无需 ROS 或视觉环境 |
| 手柄/主臂示范采集 | `ros` + `vision` + `collect` | 先装前两个，再执行 `bash tools/install_optional.sh collect` |
| ACT / π0.5 离线导出、训练、模型推理服务 | `models` | `bash tools/install_optional.sh models`；执行真机策略再补 `ros`、`vision`、`collect` |
| ROS MuJoCo 仿真 | `ros` + `sim` | 先装 `ros`，再执行 `bash tools/install_optional.sh sim` |
| 独立网页 MuJoCo 仿真 | `web-sim` | 准备 Node.js 22+/npm、系统 Python venv，再执行 `bash tools/install_optional.sh web-sim`；无需 ROS、Conda 或机械臂 |

完整实训须先准备 NVIDIA 驱动、CUDA Toolkit 12.8.1 和 GCC/G++ 11。驱动提供 GPU 运行支持，Toolkit 与编译器用于构建 GraspNet 的 CUDA 扩展。安装命令及版本说明见 [GPU 配置](docs/GPU_SETUP.md)。
`vision` 安装 cu128 PyTorch、相机库、SDK、Ultralytics 8.4.35，默认下载并校验 YOLOE-26L 与 MobileCLIP，
不安装 GraspNet。模型、训练数据和设备配置仍按后文分别准备。

从项目根目录运行模块安装命令。`setup.sh` 使用 `sudo` 安装系统依赖并将当前用户加入 `dialout` 组；`vision` 还会安装 Orbbec USB 设备规则。选装脚本不使用 `sudo`，须事先准备相应的系统依赖。各安装入口均不连接设备或使能电机。

`setup.sh` 的安装日志位于 `log/setup-<模块>-*.log`。安装失败时，先检查日志，再单独重试失败的模块。使用旧命令 `bash tools/env.sh base bash setup.sh` 时，仍须在末尾指定 `ros`、`vision` 或 `teleop`；`base` 是环境参数，不是安装模块。

环境分别为 `.venv-ros`（Conda / Python 3.10）、`rebotarm`（3.10）、`lerobot`（3.12）、
`embodied`（3.10）、`act`（3.10）、`web_mujoco/.venv`（系统 Python），不能把各环境依赖混装。
`apps/` 是另行交付的应用目录，不上传 GitHub，也不属于以上安装流程。

先按 [安装验证](docs/INSTALL_PORTABLE.md#最小基准检查) 核对课程所需模块，再按后续章节配置设备并开展现场验收。软件环境通过自检，不代表相机、GPU 或真机功能已经通过验收。

## SDK 依赖与安装顺序

SDK 源码保留在 `zekeeparm_SDK/`；ROS 和视觉分别安装依赖，并以 editable 方式关联同一份 SDK 源码。
两套环境是按 ROS 驱动和视觉功能隔离，并非 SDK 自身要求；只部署其中一类功能时，只需准备对应环境。分别用 `bash setup.sh ros` 和 `bash setup.sh vision` 安装，按需选择。
两个 SDK 环境统一使用 **Python 3.10、NumPy 1.26.4、Pinocchio 3.9.0、MotorBridge 0.5.1**。
先用 Conda 安装 Pinocchio 及其原生库，再安装 pip 依赖，最后安装 SDK。不要直接执行未限定版本的 `pip install pin`，也不要在准备好环境之前由 SDK 自动解析依赖。
Pinocchio 3.9 的 PyPI wheel 与 Conda 包使用不同的 NumPy/原生库依赖组合，旧脚本的 ROS 清单会把 NumPy 升到 2.2.6；本包已移除该安装组合。

`ros` 和 `vision` 安装入口分别按此顺序安装对应环境；分步操作和 MotorBridge 补装命令见 [SDK 安装说明](docs/SDK_INSTALL.md)。
SDK 的 `--no-deps` 命令不会补装 MotorBridge，必须先完成对应环境的依赖安装。安装后分别检查：

```bash
bash tools/env.sh ros python -c 'import numpy, pinocchio; from importlib.metadata import version; from motorbridge import Controller, Mode, CallError; assert numpy.__version__ == "1.26.4"; assert pinocchio.__version__ == "3.9.0"; assert version("motorbridge") == "0.5.1"; print("ROS SDK 依赖：OK")'
bash tools/env.sh vision python -c 'import numpy, pinocchio; from importlib.metadata import version; from motorbridge import Controller, Mode, CallError; assert numpy.__version__ == "1.26.4"; assert pinocchio.__version__ == "3.9.0"; assert version("motorbridge") == "0.5.1"; print("视觉 SDK 依赖：OK")'
```

**已用旧包创建 `.venv-ros` 的接收方：** 先按 [旧环境迁移步骤](docs/SDK_INSTALL.md#旧包环境迁移)备份旧环境，再按新清单创建。
安装器遇到旧 venv 会停止并提示，不会覆盖。不要只在旧环境内强行降级 NumPy。
遥操作、数采和模型环境独立管理依赖，不安装本 SDK；其中需要 NumPy 2.x 的环境不与 SDK 混用。

## 新设备配置与标定

部署到新机械臂或新相机时，应填写实际设备的识别信息，不沿用原设备的配置。

三个字段都位于 `src/zekeep_grasp/config/default.yaml`，用途和获取方式如下：

| 字段 | 作用 | 如何填写、何时更新 |
| --- | --- | --- |
| `camera.serial` | 标识实际使用的相机；运行时与设备读出的序列号核对 | 由下面的脚本读取并自动写入，无需手动抄写；更换相机后重新读取 |
| `robot.id` | 为这台实体机械臂提供稳定的标定身份标签 | 人工填写，可用铭牌编号或自定编号，如 `zekeep_arm_01`；同一台机械臂保持不变，不同机械臂使用不同编号 |
| `calibration.installation_id` | 标识相机、机械臂和工作区的本次安装布局，供标定配置核对与记录使用 | 人工命名，如 `desk_A_v1`；重新安装相机或机械臂、改变工作区布局后更新，如 `desk_A_v2`；仅换电脑且设备与布局未变时可保持不变 |

`robot.id` 和 `calibration.installation_id` 都无法从设备自动读取。当前视觉标定校验要求二者非空，
建议使用字母、数字、下划线或连字符，并加双引号。`robot.id` 不负责指令寻址；多机械臂还须分别配置串口和 ROS 命名空间。
设备编号仅用于标识，不作为标定结果或运动授权。以下命令均在项目根目录执行。

1. **读取并自动填写相机序列号。** 先完成 `vision` 安装，重新登录使串口组权限生效，相机按安装提示拔插一次。
   只连接本次要配置的一台相机，关闭其他占用相机的软件，再执行：

   ```bash
   bash tools/env.sh vision python src/zekeep_grasp/scripts/read_camera_serial.py
   ```

   脚本会打开相机、打印真实序列号，并自动写入 `default.yaml` 的 `camera.serial`；不会连接机械臂。

2. **手动填写机械臂编号和安装布局编号。** 在同一份 `default.yaml` 的现有 `robot` 和 `calibration` 节点下修改 `id`、`installation_id`。
   以下仅展示这两个字段，不要用它覆盖整个配置文件，也不要重复添加同名节点：

   ```yaml
   robot:
     id: "zekeep_arm_01"
   calibration:
     installation_id: "desk_A_v1"
   ```

   示例名称可自行替换；新设备应使用自己的编号。两台机械臂可分别命名为 `zekeep_left`、`zekeep_right`。

3. **保存当前相机内参。** 确认 `default.yaml` 中的图像尺寸和相机预设符合后续使用方式，再执行：

   ```bash
   bash tools/env.sh vision python src/zekeep_grasp/scripts/save_orbbec_intrinsics.py
   ```

   脚本只打开相机，将当前内参保存到 `src/zekeep_grasp/config/calibration/orbbec_gemini2/intrinsics.npz`；
   已有文件会先备份。更换相机或改变图像配置后，重新保存并核验内参。该步骤不会计算手眼标定。

4. **核验标定和机械臂参数。** 核对串口、方向、零位、夹爪行程、TCP 和桌面几何。
   手眼与颜色标定按要求保留，**保留文件不代表新安装已经验证**；安装位置、曝光或光照变化时先核验，必要时重新标定。
   硬件 YAML 的运动授权与监督重力试验授权默认关闭，经验力矩修正为 1；完成现场核验后再明确开启所需授权。

5. **按所用功能补齐配置。** 遥操作还需在对应配置中填写主从设备 ID 并完成设备零位标定，这些字段与上述视觉配置的 `robot.id` 分开管理。
   ACT/VLA 还需选择全局相机路径，填写 `src/zekeep_embodied/configs/record.yaml` 的 `installation_id` 和工作区域，
   现场核验后将 `workspace.confirmed` 设为 `true`。采集配置不会自动复制视觉配置中的安装标识；同一安装布局使用一致的标识。

自动标定姿态也提供空模板，须按新现场生成并验证后使用。独立 SDK 抓取入口执行完整抓取放置循环，未现场确认 `place.enabled` 时拒绝启动。固定放置功能默认关闭；源代码的放置点与工作台尺寸仅为待现场核对的参考值。

## Ultralytics 与 YOLO26 模型

视觉环境为 Conda `rebotarm`。Ultralytics 是运行库；本包默认模型文件是 `yoloe-26l-seg.pt`，文本提示还需要 `mobileclip2_b.ts`。
安装完成应同时具备这三项。只有 Python 包或只有权重文件都不算视觉安装完成。
`bash setup.sh vision` 会依次执行 Ultralytics 独立安装、导入检查、模型下载和自检；任何一步报错会停止，并将失败步骤记录在 `log/setup-*.log`。
若另一台电脑曾安装中断，在项目根目录按以下顺序补齐，不必重装整套 ROS：

若视觉环境尚未创建，先执行以下一次性步骤；该 Conda 清单只安装基础库，之后仍须执行下面的 pip 步骤：

```bash
source tools/environment.sh
"$ZKEEP_MINIFORGE_DIR/bin/conda" env create -p "$ZKEEP_MINIFORGE_DIR/envs/rebotarm" -f src/zekeep_grasp/environment.yml
```

已有视觉环境时，用 `env update` 替代上述命令中的 `env create`，再执行以下步骤：

```bash
# 先按 src/zekeep_grasp/environment.yml 创建视觉 Conda 环境；以下命令使用本包约束。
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

`check_yolo.py` 校验两份权重的 SHA-256，加载模型、设置配置中的文本类别，并用空白图像做 CPU 推理；不打开相机或机械臂。
权重位置分别为 `src/zekeep_grasp/models/yoloe-26l-seg.pt` 和项目根目录的 `mobileclip2_b.ts`；下载脚本同时建立视觉模块目录中的文本权重链接。
CLIP 等视觉依赖须先按 `vision` 模块步骤准备；不要对 Ultralytics 使用 `--no-deps` 来掩盖缺失依赖。
`bash setup.sh vision` 默认下载 YOLOE 与 MobileCLIP 权重。仅准备源码依赖时可执行 `ZKEEP_DOWNLOAD_MODELS=0 bash setup.sh vision` 跳过，但安装器会提示视觉模型尚未就绪；之后必须执行上面的下载和自检命令。
该开关不安装或下载 GraspNet。

## 其他模型下载

GraspNet 直接从官方 GitHub 原址手动下载，路径相对于项目根目录：

| 内容 | 官方原址 | 放置位置 |
| --- | --- | --- |
| baseline 源码 | [graspnet/graspnet-baseline](https://github.com/graspnet/graspnet-baseline) | `third_party/graspnet-baseline/` |
| API 源码 | [graspnet/graspnetAPI](https://github.com/graspnet/graspnetAPI) | `third_party/graspnet-baseline/graspnetAPI/` |
| `checkpoint-rs.tar` | [baseline 官方 README 的权重链接](https://github.com/graspnet/graspnet-baseline#training-and-testing) | `third_party/graspnet-baseline/checkpoints/checkpoint-rs.tar` |

ZIP 解压后须去掉目录名的 `-main` / `-master` 后缀；权重不解压。完整目录结构和后续安装见 [第三方目录说明](third_party/README.md)。

π0.5 基础权重、tokenizer、ACT 用户模型及训练结果按 [模型与数据说明](docs/OPTIONAL_MODULES.md) 单独准备。
下载脚本不连接相机或机械臂。

## 功能与入口

| 功能 | 模块 / 入口 |
| --- | --- |
| 驱动、MoveIt、网页 | `zekeepcontroller`、`zekeep_bringup`、`zekeep_moveit_config` |
| 视觉抓取、跟随、LLM | `zekeep_grasp`、`zekeep_shadow`、`zekeep_llm` |
| 示教、手柄、遥操作 | `zekeep_teach`、`zekeep_joystick`、`zekeep_teleop` |
| 共用数采 | `tools/collect.sh` |
| ACT、π0.5 | `tools/act.sh`、`tools/pi05-model.sh`；兼容 `tools/pi05.sh` |
| ROS MuJoCo（选装） | `zekeep_sim`，独立命名空间 `/zekeep_sim` |
| 独立网页仿真（选装） | `web_mujoco/`，不依赖真机或 ROS |
| 底层 SDK | `zekeeparm_SDK/` |

```bash
# ROS 环境；以下 demo 使用模拟关节，不连接真机。
bash tools/env.sh ros ros2 launch zekeep_moveit_config demo.launch.py
# 网页与只读 AI 后端，不启动机械臂驱动或相机；还须检查 rosbridge（见安装说明）。
bash tools/env.sh ros ros2 launch zekeep_bringup web.launch.py
# 保留原交付入口；--preview 不启动真机驱动，仍打开相机和视觉。
./tools/start_web_sim.sh --preview
```

网页默认 `http://127.0.0.1:3001`。`start_web_sim.sh` 是原网页控制台的历史入口名；独立 MuJoCo 仿真见选装说明。
真机 SDK、ROS、遥操作不能同时占用同一机械臂串口。所有运动都需要新设备现场配置、标定及人工授权。

环境入口：`bash tools/env.sh ros|vision|teleop|vla|model|act [命令]`。
`vla` 用于数采，`model` 与 `act` 均选择共用 LeRobot `act` 环境。完整安装与操作见各模块 README。

接口见 [ROS API](API_zh.md)，第三方来源见 [许可说明](docs/THIRD_PARTY_NOTICES.md)。
