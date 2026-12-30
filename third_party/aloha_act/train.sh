#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

task_name="${TASK_NAME:-zekeep_pick_place}"
gpu_id="${GPU_ID:-0}"

export CUDA_VISIBLE_DEVICES="${gpu_id}"

python3 train.py \
    --task_name "${task_name}" \
    --ckpt_dir "./output/act_ckpt/act-${task_name}/" \
    --policy_class ACT \
    --kl_weight 10 \
    --chunk_size 30 \
    --hidden_dim 512 \
    --batch_size 16 \
    --dim_feedforward 3200 \
    --num_epochs 10000 \
    --lr 2e-5 \
    --seed 0 \
    "$@"
