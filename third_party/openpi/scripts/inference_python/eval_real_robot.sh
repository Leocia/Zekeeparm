#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OPENPI_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
cd "${OPENPI_DIR}"

GPU_ID="${GPU_ID:-0}"
export CUDA_VISIBLE_DEVICES="${GPU_ID}"

if [[ -n "${OPENPI_CONDA_LIB:-}" ]]; then
  export LD_LIBRARY_PATH="${OPENPI_CONDA_LIB}:${LD_LIBRARY_PATH:-}"
elif [[ -n "${CONDA_PREFIX:-}" && -d "${CONDA_PREFIX}/lib" ]]; then
  export LD_LIBRARY_PATH="${CONDA_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
fi

CONFIG_NAME="${CONFIG_NAME:-pi05_base_full_zekeep}"
CHECKPOINT_DIR="${CHECKPOINT_DIR:-checkpoints/pi05_base_full_zekeep/zekeep_pick_place/30000}"
ROBOT_TYPE="${ROBOT_TYPE:-zekeep}"
CAMERA_TYPE="${CAMERA_TYPE:-zekeep}"
CONTROL_FREQUENCY="${CONTROL_FREQUENCY:-10}"

CMD=(
  uv run --no-sync scripts/inference_python/eval_real_robot.py
  --robot-type="${ROBOT_TYPE}"
  --camera-type="${CAMERA_TYPE}"
  --control-frequency="${CONTROL_FREQUENCY}"
)

if [[ -n "${PROMPT:-}" ]]; then
  CMD+=(--default-prompt="${PROMPT}")
fi
if [[ -n "${REPO_ID:-}" ]]; then
  CMD+=(--repo-id="${REPO_ID}")
fi

CMD+=(
  policy:checkpoint
  --policy.config="${CONFIG_NAME}"
  --policy.dir="${CHECKPOINT_DIR}"
)

"${CMD[@]}" "$@"
