# Zekeeparm 实训环境

**安装条件：** Ubuntu 22.04 x86_64、受支持的 NVIDIA 显卡、网络和 `sudo` 权限。安装不需要连接机械臂或相机。

## 首次安装

### 1. 获取并校验源码

下载并解压 GitHub 源码 ZIP，进入包含 `setup.sh` 的目录。已安装 Git 时，也可执行：

```bash
git clone https://github.com/Leocia/Zekeeparm.git Zekeeparm_ws
cd Zekeeparm_ws
```

在项目根目录校验交付包。清单缺失或校验不通过时，重新获取完整包，暂不安装：

```bash
sha256sum -c MANIFEST.sha256 && python3 -B tools/check_delivery.py
```

### 2. 准备 Miniforge

有可用的 Conda 时直接复用；没有时按 [Miniforge 安装步骤](docs/INSTALL_PORTABLE.md#miniforge) 下载、校验并安装。

### 3. 安装 NVIDIA 驱动与 CUDA Toolkit

按 [GPU 安装说明](docs/GPU_SETUP.md) 安装 **NVIDIA 驱动、CUDA Toolkit 12.8.1、GCC/G++ 11**。重启后，`nvidia-smi` 应列出显卡，`nvcc --version` 应显示 CUDA 12.8。

### 4. 安装实训模块

返回项目根目录，按表中顺序安装。当前模块安装及自检通过后，再执行下一项。安装前先查 [磁盘空间](docs/INSTALL_PORTABLE.md#空间与安装位置)。

| 模块 | 安装命令 | 安装检查 |
| --- | --- | --- |
| 1. ROS、SDK、MoveIt | `bash setup.sh ros` | [SDK 自检与仿真关节反馈](docs/INSTALL_PORTABLE.md#1-rossdkmoveit-与控制网页) |
| 2. 视觉环境与基础权重 | `bash setup.sh vision` | [权重校验与 CPU 自检](docs/INSTALL_PORTABLE.md#2-视觉相机sdk-与-yoloe)、[GPU 识别](docs/GPU_SETUP.md#4-项目安装后的检查) |
| 3. GraspNet | [安装 API、编译扩展并下载权重](third_party/README.md) | 后端导入、权重校验通过 |
| 4. 独立遥操作 | `bash setup.sh teleop` | [依赖和插件导入通过](docs/INSTALL_PORTABLE.md#4-独立主从遥操作与舵机工具) |
| 5. 示范采集 | `bash tools/install_optional.sh collect` | [采集插件与配置检查通过](docs/OPTIONAL_MODULES.md#共用数采) |
| 6. ACT 与 π0.5 | `bash tools/install_optional.sh models` | [模型依赖和导入检查通过](docs/OPTIONAL_MODULES.md#act-与-π05-模型) |

表中六项均为完整实训的安装步骤。课程使用 MuJoCo 时，另见 [仿真模块](docs/OPTIONAL_MODULES.md#ros-mujoco)。

## 新设备配置与标定

软件自检通过后，进入 [新设备配置与标定](docs/DEVICE_SETUP.md) 核对相机、机械臂及安装参数，再进行现场验收。

## 参考文档

- [分模块安装与故障排查](docs/INSTALL_PORTABLE.md)
- [SDK 安装、迁移与验证](docs/SDK_INSTALL.md) · [视觉环境手动补装](docs/VISION_RECOVERY.md)
- [搬运与控制网页](src/zekeep_bringup/README.md) · [独立遥操作](src/zekeep_teleop/README.md) · [ROS API](API_zh.md) · [第三方许可](docs/THIRD_PARTY_NOTICES.md)
