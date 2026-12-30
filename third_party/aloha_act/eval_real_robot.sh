#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

task_name="${TASK_NAME:-zekeep_pick_place}"
gpu_id="${GPU_ID:-0}"

export CUDA_VISIBLE_DEVICES="${gpu_id}"

python3 eval_real_robot.py \
    --task_name "${task_name}" \
    --ckpt_dir "./output/act_ckpt/act-${task_name}/" \
    --ckpt_name policy_best.ckpt \
    --policy_class ACT \
    --chunk_size 30 \
    --control_rate 10 \
    --seed 0 \
    --temporal_agg \
    "$@"
