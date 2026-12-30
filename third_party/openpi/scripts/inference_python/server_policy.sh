#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OPENPI_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
cd "${OPENPI_DIR}"

GPU_ID="${GPU_ID:-0}"
PORT="${PORT:-8000}"
CONFIG_NAME="${CONFIG_NAME:-pi05_rtc_inference_zekeep}"
CHECKPOINT_DIR="${CHECKPOINT_DIR:-checkpoints/pi05_base_full_zekeep/zekeep_pick_place/30000}"

export CUDA_VISIBLE_DEVICES="${GPU_ID}"

uv run --no-sync scripts/serve_policy.py \
    --port="${PORT}" \
    policy:checkpoint \
    --policy.config="${CONFIG_NAME}" \
    --policy.dir="${CHECKPOINT_DIR}" \
    "$@"
