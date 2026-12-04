# NVIDIA 驱动与 CUDA Toolkit

适用：Ubuntu 22.04 x86_64。先完成第 1–3 步，再按 [完整实训安装顺序](../README.md#首次安装) 安装项目模块。项目脚本不会安装或升级驱动和 Toolkit。

## 1. 安装 NVIDIA 驱动

已有可用驱动时直接验证，不重复安装。新机可在 Ubuntu「软件和更新 → 附加驱动」选择适配驱动，或运行：

```bash
sudo apt-get update
sudo apt-get install -y ubuntu-drivers-common
ubuntu-drivers devices
sudo ubuntu-drivers install
sudo reboot
```

重启后验证：

```bash
nvidia-smi
nvidia-smi --query-gpu=name,driver_version --format=csv
```

通过标准：`nvidia-smi` 能列出显卡和驱动版本。部署基线为 570.124.06 或支持实际 GPU 的更新驱动；见 [NVIDIA 版本表](https://docs.nvidia.com/cuda/archive/12.8.1/cuda-toolkit-release-notes/index.html#cuda-driver)。启用 Secure Boot 时，按驱动安装提示完成模块签名或密钥注册。

## 2. 安装 CUDA Toolkit 12.8.1

从 [NVIDIA 下载页](https://developer.nvidia.com/cuda-12-8-1-download-archive) 选择 Ubuntu 22.04 x86_64 的 `runfile (local)`，或断点续传：

```bash
mkdir -p "$HOME/Downloads/zekeeparm-installers"
cd "$HOME/Downloads/zekeeparm-installers"
wget -c https://developer.download.nvidia.com/compute/cuda/12.8.1/local_installers/cuda_12.8.1_570.124.06_linux.run
```

下载文件约 5.4 GB。阅读许可后安装 Toolkit 与编译器；只安装 Toolkit，不覆盖 NVIDIA 驱动。已有通过 apt 安装且可用的 12.8 Toolkit 时直接复用。

```bash
sudo apt-get install -y build-essential gcc-11 g++-11
sudo sh cuda_12.8.1_570.124.06_linux.run --toolkit --toolkitpath=/usr/local/cuda-12.8
```

## 3. 核对 Toolkit 和编译器

默认路径为 `/usr/local/cuda-12.8`。非默认位置请修改项目 `tools/environment.sh` 中的 `CUDA_HOME` 默认值；终端已导出的值优先。从项目根目录执行：

```bash
source tools/environment.sh
"$CUDA_HOME/bin/nvcc" --version
gcc-11 --version
g++-11 --version
```

通过标准：`nvcc` 显示 `release 12.8`，GCC 和 G++ 均为 11。不要将 CUDA 的 `lib64` 加入全局 `LD_LIBRARY_PATH`。

## 4. 项目安装后的检查

安装 `vision` 后，从项目根目录验证 PyTorch 能否识别目标显卡：

```bash
bash tools/env.sh vision python -c 'import torch; print("PyTorch:", torch.__version__); print("wheel CUDA:", torch.version.cuda); print("GPU:", torch.cuda.is_available()); assert torch.__version__ == "2.7.1+cu128"; assert torch.version.cuda == "12.8"; assert torch.cuda.is_available(); print(torch.cuda.get_device_name(0))'
```

`nvidia-smi` 显示驱动支持的 CUDA 版本上限，`nvcc` 显示本地 Toolkit 版本，`torch.version.cuda` 显示 PyTorch 构建版本，三者不必相同。确认 GPU 可用后再编译 [GraspNet](../third_party/README.md) 扩展，不复制其他机器编译的 `.so`。
