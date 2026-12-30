#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$workspace_dir/tools/environment.sh"
module="${1:-help}"
case "$module" in
  help|-h|--help)
    printf '%s\n' '用法：bash tools/install_optional.sh collect|models|openpi|sim|web-sim' \
      '按需安装依赖；不会下载模型权重、连接设备或执行 sudo。' \
      'collect：轻量 HDF5 数采环境（无 PyTorch，仅 pyserial/h5py/SDK；若已装 openpi 或 models 则可直接共用无需另装）。' \
      'models：ACT + HDF5 数采二合一环境（PyTorch + DETR + pyserial + zekeeparm_SDK，不用 π0.5 时只装这 1 个）。' \
      'openpi：单环境通吃（π0/π0.5 + ACT + HDF5 数采 + zekeeparm_SDK，客户机全功能只需装这 1 个）。' \
      'sim：先运行 bash setup.sh ros，再安装 ROS MuJoCo。' \
      'web-sim：独立网页仿真，使用系统 Python venv 和 Node.js 22+/npm。' \
      '完整步骤与系统依赖：docs/INSTALL_PORTABLE.md；apps/ 独立交付，不随 GitHub 发布。'
    exit 0 ;;
  collect|models|openpi|sim|web-sim|studio) ;;
  *) printf '未知选装模块：%s\n' "$module" >&2; exit 2 ;;
esac
[[ $# -eq 1 ]] || { printf '每次只接受一个选装模块。\n' >&2; exit 2; }
cd -- "$workspace_dir"
if [[ "$module" == studio && ! -f apps/studio/environment.yml ]]; then
  printf 'Studio 未随 GitHub 仓库发布；请先另行准备 apps/studio 源码。\n' >&2
  exit 1
fi
if [[ "$module" == web-sim || "$module" == studio ]]; then
  for tool in node npm; do
    command -v "$tool" >/dev/null || { printf '先在当前终端安装 Node.js 和 npm：缺少 %s\n' "$tool" >&2; exit 1; }
  done
fi
unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
export PYTHONNOUSERSITE=1
forge="${ZKEEP_MINIFORGE_DIR:-$HOME/miniforge3}"
conda="$forge/bin/conda"
conda_forge="${ZKEEP_CONDA_FORGE_CHANNEL:-conda-forge}"
create_conda() {
  local prefix="$1"
  [[ -x "$conda" ]] || { printf '缺少 Conda：%s\n' "$conda" >&2; exit 1; }
  if [[ ! -f "$prefix/conda-meta/history" ]]; then
    "$conda" create --override-channels -c "$conda_forge" -p "$prefix" python=3.10 -y
  fi
}
case "$module" in
  collect)
    prefix="$forge/envs/embodied"
    create_conda "$prefix"
    "$conda" run --no-capture-output -p "$prefix" python -m pip install --upgrade pip
    "$conda" run --no-capture-output -p "$prefix" python -m pip install \
      -r src/zekeep_embodied/requirements-embodied.txt -e src/zekeep_embodied
    "$conda" run --no-capture-output -p "$prefix" python -m pip install -e zekeeparm_SDK
    "$conda" run --no-capture-output -p "$prefix" python -c \
      'import h5py, omegaconf, serial; from zekeeparm_SDK.actuator import RebotArm; import zekeep_embodied.cameras; print("轻量数采、HDF5 与 SDK 导入：OK")'
    ;;
  models)
    prefix="$forge/envs/act"
    create_conda "$prefix"
    "$conda" run --no-capture-output -p "$prefix" python -m pip install --upgrade pip
    "$conda" run --no-capture-output -p "$prefix" python -m pip install \
      torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu128
    "$conda" run --no-capture-output -p "$prefix" python -m pip install \
      "numpy<2" h5py omegaconf pynput pyserial einops opencv-python matplotlib scikit-learn pyyaml packaging ipython pyquaternion motorbridge==0.6.1 \
      -e third_party/aloha_act/detr
    "$conda" run --no-capture-output -p "$prefix" python -m pip install -e zekeeparm_SDK
    "$conda" run --no-capture-output -p "$prefix" python -c \
      'import sys; sys.path.insert(0, "third_party/aloha_act"); import torch, torchvision, h5py, omegaconf, serial; from detr.main import build_ACT_model_and_optimizer; from zekeeparm_SDK.actuator import RebotArm; print("ACT + HDF5 数采 + zekeeparm_SDK imports: OK")'
    ;;
  openpi)
    prefix="$forge/envs/openpi"
    [[ -x "$conda" ]] || { printf '缺少 Conda：%s\n' "$conda" >&2; exit 1; }
    if [[ ! -f "$prefix/conda-meta/history" ]]; then
      "$conda" create --override-channels -c "$conda_forge" -p "$prefix" python=3.11 ffmpeg=7.1.1 -y
    fi
    "$conda" run --no-capture-output -p "$prefix" python -m pip install --upgrade pip uv
    (
      cd "$workspace_dir/third_party/openpi"
      export PATH="$prefix/bin:$PATH"
      export PKG_CONFIG_PATH="$prefix/lib/pkgconfig:${PKG_CONFIG_PATH:-}"
      export LD_LIBRARY_PATH="$prefix/lib:${LD_LIBRARY_PATH:-}"
      export GIT_LFS_SKIP_SMUDGE=1
      uv sync --locked --python "$prefix/bin/python"
      uv pip install h5py omegaconf pynput pyserial scikit-learn pyyaml motorbridge==0.6.1
      uv pip install -e "$workspace_dir/third_party/aloha_act/detr"
      uv pip install -e "$workspace_dir/zekeeparm_SDK"
      uv pip check
      uv run --no-sync python - <<'PY'
import torch
import torchvision
if torch.version.cuda != "12.8" or torchvision.__version__ != "0.22.1+cu128":
    raise RuntimeError(f"预期 CUDA 12.8，实际为 {torch.__version__} / {torchvision.__version__}")
if torch.cuda.is_available():
    if (torch.ones(1, device="cuda") + 1).item() != 2:
        raise RuntimeError("ACT CUDA 运算结果异常")
    print("ACT CUDA 运算通过", torch.cuda.get_device_name(0))
else:
    print("未检测到 CUDA 设备，未验证 ACT GPU 运算")
PY
      uv run --no-sync python -c 'import sys; sys.path.insert(0, "../../third_party/aloha_act"); import openpi, openpi_client, torch, torchvision, h5py, omegaconf, serial; from detr.main import build_ACT_model_and_optimizer; from zekeeparm_SDK.actuator import RebotArm; print("OpenPI + ACT + HDF5 数采 + zekeeparm_SDK imports: OK")'
    )
    ;;
  sim)
    set +u
    source tools/activate_ros.sh
    set -u
    python -m pip install mujoco==3.10.0
    python -m pip check
    python -m colcon build --base-paths src --packages-select zekeep_sim --symlink-install
    ;;
  web-sim)
    node -e 'if (Number(process.versions.node.split(".")[0]) < 22) { console.error("需要 Node.js 22+"); process.exit(1); }'
    /usr/bin/python3 -m venv web_mujoco/.venv
    web_mujoco/.venv/bin/python -m pip install -r web_mujoco/requirements.txt
    export PATH="$workspace_dir/web_mujoco/.venv/bin:$PATH"
    (cd web_mujoco && npm ci --engine-strict && npm run build)
    ;;
  studio)
    [[ -x "$conda" ]] || { printf '缺少 Conda：%s\n' "$conda" >&2; exit 1; }
    prefix="$forge/envs/zekeep-studio"
    if [[ -f "$prefix/conda-meta/history" ]]; then
      "$conda" env update -p "$prefix" -f apps/studio/environment.yml
    else
      "$conda" env create -p "$prefix" -f apps/studio/environment.yml
    fi
    (cd apps/studio && npm ci --engine-strict)
    ;;
esac
printf '选装依赖已完成：%s；模型权重仍需按文档单独准备。\n' "$module"
