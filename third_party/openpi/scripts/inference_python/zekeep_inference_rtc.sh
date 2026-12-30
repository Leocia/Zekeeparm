#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

HOST="${HOST:-127.0.0.1}"
PORT="${PORT:-8000}"
PROMPT="${PROMPT:-把红色方块放入托盘}"
ROBOT_TYPE="${ROBOT_TYPE:-zekeep}"
CAMERA_TYPE="${CAMERA_TYPE:-zekeep}"
CAMERA_NAMES=("cam_high" "cam_right_wrist")
# Match Zekeeparm record.yaml capture FPS (default 10 Hz; use 30 if dataset was recorded at 30 Hz).
CONTROL_FREQUENCY="${CONTROL_FREQUENCY:-10}"
INFERENCE_RATE="${INFERENCE_RATE:-4}"
CHUNK_SIZE="${CHUNK_SIZE:-30}"
MAX_PUBLISH_STEP="${MAX_PUBLISH_STEP:-10000000}"

SINGLE_ARM="${SINGLE_ARM:-true}"
VISUAL="${VISUAL:-false}"
VISUAL_FPS="${VISUAL_FPS:-30}"
INTERPOLATION="${INTERPOLATION:-true}"
RTC_MASK_PREFIX_DELAY="${RTC_MASK_PREFIX_DELAY:-false}"
RTC_DISABLE_SMOOTHING="${RTC_DISABLE_SMOOTHING:-false}"
RTC_MODEL_CHUNK_SIZE="${RTC_MODEL_CHUNK_SIZE:-50}"

INTERP_STEPS="${INTERP_STEPS:-10}"
INTERP_FREQUENCY="${INTERP_FREQUENCY:-100}"
RTC_EXECUTE_HORIZON="${RTC_EXECUTE_HORIZON:-8}"
RTC_MAX_GUIDANCE_WEIGHT="${RTC_MAX_GUIDANCE_WEIGHT:-0.3}"
LATENCY_K="${LATENCY_K:-8}"
MIN_SMOOTH_STEPS="${MIN_SMOOTH_STEPS:-8}"
BUFFER_MAX_CHUNKS="${BUFFER_MAX_CHUNKS:-10}"

# Optional 7D initial joint pose in radians (empty = start from current pose).
INIT_STATE="${INIT_STATE:-}"

CMD=(
  uv run --no-sync python y1_openpi_inference_rtc.py
  --host "${HOST}"
  --port "${PORT}"
  --prompt "${PROMPT}"
  --robot_type "${ROBOT_TYPE}"
  --camera_type "${CAMERA_TYPE}"
  --camera_names "${CAMERA_NAMES[@]}"
  --visual_fps "${VISUAL_FPS}"
  --control_frequency "${CONTROL_FREQUENCY}"
  --inference_rate "${INFERENCE_RATE}"
  --chunk_size "${CHUNK_SIZE}"
  --max_publish_step "${MAX_PUBLISH_STEP}"
  --interp_steps "${INTERP_STEPS}"
  --interp_frequency "${INTERP_FREQUENCY}"
  --latency_k "${LATENCY_K}"
  --min_smooth_steps "${MIN_SMOOTH_STEPS}"
  --buffer_max_chunks "${BUFFER_MAX_CHUNKS}"
  --rtc_model_chunk_size "${RTC_MODEL_CHUNK_SIZE}"
  --rtc_execute_horizon "${RTC_EXECUTE_HORIZON}"
  --rtc_max_guidance_weight "${RTC_MAX_GUIDANCE_WEIGHT}"
)

if [[ "${SINGLE_ARM}" == "true" ]]; then
  CMD+=(--single_arm)
fi
if [[ "${VISUAL}" == "true" ]]; then
  CMD+=(--visual)
fi
if [[ "${INTERPOLATION}" == "true" ]]; then
  CMD+=(--interpolation)
fi
if [[ "${RTC_MASK_PREFIX_DELAY}" == "true" ]]; then
  CMD+=(--rtc_mask_prefix_delay)
fi
if [[ "${RTC_DISABLE_SMOOTHING}" == "true" ]]; then
  CMD+=(--rtc_disable_smoothing)
fi
if [[ -n "${RECORD_CONFIG:-}" ]]; then
  CMD+=(--record_config "${RECORD_CONFIG}")
fi
if [[ -n "${HW_YAML:-}" ]]; then
  CMD+=(--hw_yaml "${HW_YAML}")
fi
if [[ -n "${INIT_STATE}" ]]; then
  # shellcheck disable=SC2206
  INIT_STATE_ARR=(${INIT_STATE})
  CMD+=(--init_state "${INIT_STATE_ARR[@]}")
fi

echo "[INFO] Starting Zekeeparm OpenPI RTC inference"
echo "[INFO] HOST=${HOST}:${PORT}"
echo "[INFO] PROMPT=${PROMPT}"
echo "[INFO] ROBOT_TYPE=${ROBOT_TYPE} CAMERA_TYPE=${CAMERA_TYPE} CAMERA_NAMES=${CAMERA_NAMES[*]}"
echo "[INFO] CONTROL_FREQUENCY=${CONTROL_FREQUENCY}Hz INFERENCE_RATE=${INFERENCE_RATE}Hz CHUNK_SIZE=${CHUNK_SIZE}"
echo "[INFO] RTC_MODEL_CHUNK_SIZE=${RTC_MODEL_CHUNK_SIZE} RTC_EXECUTE_HORIZON=${RTC_EXECUTE_HORIZON}"

"${CMD[@]}" "$@"
