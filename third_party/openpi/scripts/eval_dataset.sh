#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OPENPI_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${OPENPI_DIR}"

GPU_ID="${GPU_ID:-0}"
export CUDA_VISIBLE_DEVICES="${GPU_ID}"

CONFIG_NAME="${CONFIG_NAME:-pi05_base_full_zekeep}"
CHECKPOINT_DIR="${CHECKPOINT_DIR:-checkpoints/pi05_base_full_zekeep/zekeep_pick_place/30000}"
EPISODE_IDX="${EPISODE_IDX:-0}"
OUTPUT_PNG="${OUTPUT_PNG:-eval_dataset.png}"

CMD=(
  uv run --no-sync scripts/eval_dataset.py policy:checkpoint
  --policy.config="${CONFIG_NAME}"
  --policy.dir="${CHECKPOINT_DIR}"
  --episode-idx="${EPISODE_IDX}"
  --output="${OUTPUT_PNG}"
)

if [[ -n "${REPO_ID:-}" ]]; then
  CMD+=(--repo-id="${REPO_ID}")
fi

"${CMD[@]}" "$@"
