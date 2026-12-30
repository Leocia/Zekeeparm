#!/usr/bin/env bash
# AutoDL / cloud training cache paths. Source this before running compute_norm_stats.py or train.py:
#   source third_party/openpi/scripts/set_env.sh

AUTODL_BASE="${AUTODL_BASE:-/root/autodl-tmp}"

export OPENPI_DATA_HOME="${OPENPI_DATA_HOME:-${AUTODL_BASE}/openpi_base_model/openpi}"
export XDG_CACHE_HOME="${XDG_CACHE_HOME:-${AUTODL_BASE}/.cache}"
export HF_HOME="${HF_HOME:-${AUTODL_BASE}/.cache/huggingface_hub}"
export HF_LEROBOT_HOME="${HF_LEROBOT_HOME:-${AUTODL_BASE}/lerobot_dataset}"
export HF_DATASETS_CACHE="${HF_DATASETS_CACHE:-${AUTODL_BASE}/.cache/huggingface/datasets}"
