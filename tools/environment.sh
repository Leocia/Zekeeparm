# Set the manually installed Conda root here; an exported value takes precedence.
if [[ -z "${ZKEEP_MINIFORGE_DIR:-}" ]]; then
  for _zekeep_conda_root in "$HOME/miniforge3" "$HOME/miniconda3" "$HOME/mambaforge" "$HOME/anaconda3"; do
    if [[ -x "$_zekeep_conda_root/bin/conda" ]]; then
      export ZKEEP_MINIFORGE_DIR="$_zekeep_conda_root"
      break
    fi
  done
  unset _zekeep_conda_root
fi
export ZKEEP_MINIFORGE_DIR="${ZKEEP_MINIFORGE_DIR:-$HOME/miniforge3}"
# Install the NVIDIA driver and CUDA Toolkit separately; this only sets the path.
export CUDA_HOME="${CUDA_HOME:-/usr/local/cuda-12.8}"
export ZKEEP_VISION_PYTHON="${ZKEEP_VISION_PYTHON:-$ZKEEP_MINIFORGE_DIR/envs/zekeeparm/bin/python}"
# Leave EMBODIED_PYTHON unset by default so src/zekeep_embodied/tools/run.sh can auto-select openpi / act / embodied.
export EMBODIED_PYTHON="${EMBODIED_PYTHON:-}"

# DeepSeek / LLM 配置：使用者请在此填入自己的 API Key（制作镜像或打包发布前保持为空）。
# 若外部终端已 export 同名变量，以外部值为准。
export ZKEEP_LLM_API_KEY="${ZKEEP_LLM_API_KEY:-}"
export ZKEEP_LLM_BASE_URL="${ZKEEP_LLM_BASE_URL:-https://api.deepseek.com/chat/completions}"
export ZKEEP_LLM_MODEL="${ZKEEP_LLM_MODEL:-deepseek-flash}"
export ZKEEP_LLM_PROXY_URL="${ZKEEP_LLM_PROXY_URL:-}"
