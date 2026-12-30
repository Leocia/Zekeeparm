#!/usr/bin/env bash
set -euo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
openpi_dir="$workspace_dir/third_party/openpi"
source "$workspace_dir/tools/environment.sh"

command="${1:-help}"
if (($#)); then shift; fi

usage() {
    cat <<'HELP'
用法：./tools/pi05-model.sh <子命令> [参数]

基于 OpenPI (JAX) + 纯 Python SDK (zekeeparm_SDK) 的 π0 / π0.5 训练、评估与真机推理入口。
环境安装：bash tools/install_optional.sh openpi

子命令：
  doctor
      检查 OpenPI Python 3.11 环境、uv、JAX/CUDA、zekeeparm_SDK 与配置文件；不连接真机。

  convert SOURCE_DIR --repo-id openpi/<数据集名> [--fps 10] [--task "任务描述"]
      将 HDF5 数采目录、旧版 raw 目录或 LeRobot v3 目录转换为 OpenPI LeRobot v2.1。
      HDF5 默认使用电机弧度 (rad)，角度 (deg) 数据自动转为弧度。相机映射为 global->cam_high、wrist->cam_right_wrist。
      (别名：export)

  stats [--config-name pi05_base_full_zekeep] [--repo-id openpi/<数据集名>]
      计算归一化统计量，输出 assets/<config>/<repo_id>/norm_stats.json。

  train [--config-name pi05_base_full_zekeep] --exp-name <实验名> [--data.repo-id openpi/<数据集名>] [其他 train.py 参数]
      启动 OpenPI 全参微调（建议在 AutoDL 云端 GPU 上先 source third_party/openpi/scripts/set_env.sh 后执行）。

  eval-dataset --policy.dir <checkpoint目录> [--policy.config pi05_base_full_zekeep] [--repo-id openpi/<数据集名>] [--episode-idx 0] [--output eval_dataset.png]
      在数据集上离线评估并生成 Ground Truth vs Predicted 对比曲线图。

  eval-real --policy.dir <checkpoint目录> [--policy.config pi05_base_full_zekeep] [--default-prompt "任务描述"] [--camera-type zekeep|v4l2|orbbec]
      纯 Python SDK 同步真机推理（直连 zekeeparm_SDK，不经过 ROS 2；Ctrl+C 安全断开）。

  serve --policy.dir <checkpoint目录> [--policy.config pi05_rtc_inference_zekeep] [--port 8000]
      启动 OpenPI RTC WebSocket 策略服务端（供 rtc 客户端连接）。

  rtc [--prompt "任务描述"] [--host 127.0.0.1] [--port 8000] [--camera_type zekeep|v4l2|orbbec] [--control_frequency 10]
      启动纯 Python SDK RTC 异步推理客户端（高频插值控制 + 后台异步推理；Ctrl+C 安全断开）。

  bind-cameras
      （可选）运行 V4L2 相机 udev 规则绑定脚本，生成 /dev/cam_high、/dev/cam_right_wrist。

详细步骤：src/zekeep_embodied/docs/pi05.md
HELP
}

prepare_openpi_env() {
    local forge="${ZKEEP_MINIFORGE_DIR:-$HOME/miniforge3}"
    local openpi_env="${OPENPI_CONDA_ENV:-$forge/envs/openpi}"
    if [[ -d "$openpi_env/bin" ]]; then
        export PATH="$openpi_env/bin:$PATH"
        if [[ -d "$openpi_env/lib" ]]; then
            export LD_LIBRARY_PATH="$openpi_env/lib:${LD_LIBRARY_PATH:-}"
        fi
    fi
    command -v uv >/dev/null || {
        printf '未找到 uv；请先运行：bash tools/install_optional.sh openpi\n' >&2
        exit 1
    }
}

openpi_uv() {
    prepare_openpi_env
    (cd "$openpi_dir" && uv "$@")
}

has_option() {
    local opt="$1" arg
    shift
    for arg in "$@"; do
        case "$arg" in
            "$opt"|"$opt"=*) return 0 ;;
        esac
    done
    return 1
}

resolve_path_args() {
    local caller_pwd="$1"
    shift
    RESOLVED_ARGS=()
    local opt val
    while (($#)); do
        case "$1" in
            --policy.dir|--config.source-dir|--output|--hw-yaml|--record-config)
                opt="$1"
                val="${2:-}"
                if [[ -n "$val" && "$val" != /* && "$val" != ~* && ! -e "$openpi_dir/$val" ]]; then
                    val="$caller_pwd/$val"
                fi
                RESOLVED_ARGS+=("$opt" "$val")
                shift 2 || shift
                ;;
            --policy.dir=*|--config.source-dir=*|--output=*|--hw-yaml=*|--record-config=*)
                opt="${1%%=*}"
                val="${1#*=}"
                if [[ -n "$val" && "$val" != /* && "$val" != ~* && ! -e "$openpi_dir/$val" ]]; then
                    val="$caller_pwd/$val"
                fi
                RESOLVED_ARGS+=("$opt=$val")
                shift
                ;;
            *)
                RESOLVED_ARGS+=("$1")
                shift
                ;;
        esac
    done
}

case "$command" in
    help|-h|--help)
        usage
        ;;
    doctor)
        [[ -d "$openpi_dir" ]] || { printf '缺少 %s\n' "$openpi_dir" >&2; exit 1; }
        openpi_uv run --no-sync python -c '
import json, pathlib, sys
info = {"python": sys.version.split()[0], "executable": sys.executable}
for mod in ("openpi", "openpi_client", "jax", "lerobot", "zekeeparm_SDK", "cv2", "yaml"):
    try:
        __import__(mod)
        info[mod] = "ok"
    except Exception as exc:
        info[mod] = f"error: {exc}"
try:
    import jax
    info["jax_devices"] = [str(d) for d in jax.devices()]
except Exception as exc:
    info["jax_devices"] = f"error: {exc}"
root = pathlib.Path(".").resolve().parents[1]
info["record_yaml_exists"] = (root / "src/zekeep_embodied/configs/record.yaml").is_file()
info["hardware_yaml_exists"] = (root / "src/zekeep_bringup/config/zekeep_hardware.yaml").is_file()
print(json.dumps(info, ensure_ascii=False, indent=2))
'
        ;;
    convert|export)
        if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
            openpi_uv run --no-sync examples/zekeeparm/convert_zekeep_to_lerobot.py --help
            exit 0
        fi
        src_dir=""
        if [[ "$1" != --* ]]; then
            src_dir="$1"
            if [[ "$src_dir" != /* && "$src_dir" != ~* && ! -e "$openpi_dir/$src_dir" ]]; then
                src_dir="$PWD/$src_dir"
            fi
            shift
        fi
        args=()
        if [[ -n "$src_dir" ]]; then
            args+=(--config.source-dir "$src_dir")
        fi
        while (($#)); do
            case "$1" in
                --repo-id) args+=(--config.repo-id "$2"); shift 2 ;;
                --repo-id=*) args+=(--config.repo-id "${1#*=}"); shift ;;
                --fps) args+=(--config.fps "$2"); shift 2 ;;
                --fps=*) args+=(--config.fps "${1#*=}"); shift ;;
                --task) args+=(--config.task "$2"); shift 2 ;;
                --task=*) args+=(--config.task "${1#*=}"); shift ;;
                --input-units) args+=(--config.input-units "$2"); shift 2 ;;
                --input-units=*) args+=(--config.input-units "${1#*=}"); shift ;;
                --allow-simulated) args+=(--config.allow-simulated); shift ;;
                *) args+=("$1"); shift ;;
            esac
        done
        resolve_path_args "$PWD" "${args[@]}"
        openpi_uv run --no-sync examples/zekeeparm/convert_zekeep_to_lerobot.py "${RESOLVED_ARGS[@]}"
        ;;
    stats)
        args=()
        if ! has_option --config-name "$@" && ! has_option --help "$@" && ! has_option -h "$@"; then
            args+=(--config-name "${CONFIG_NAME:-pi05_base_full_zekeep}")
        fi
        openpi_uv run --no-sync scripts/compute_norm_stats.py "${args[@]}" "$@"
        ;;
    train)
        if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
            openpi_uv run --no-sync scripts/train.py --help
            exit 0
        fi
        config_name="${CONFIG_NAME:-pi05_base_full_zekeep}"
        if [[ "$1" != --* ]]; then
            config_name="$1"
            shift
        else
            new_args=()
            while (($#)); do
                case "$1" in
                    --config-name) config_name="$2"; shift 2 ;;
                    --config-name=*) config_name="${1#*=}"; shift ;;
                    *) new_args+=("$1"); shift ;;
                esac
            done
            set -- "${new_args[@]}"
        fi
        export XLA_PYTHON_CLIENT_MEM_FRACTION="${XLA_PYTHON_CLIENT_MEM_FRACTION:-0.9}"
        openpi_uv run --no-sync scripts/train.py "$config_name" "$@"
        ;;
    eval-dataset)
        if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
            openpi_uv run --no-sync scripts/eval_dataset.py --help
            exit 0
        fi
        resolve_path_args "$PWD" "$@"
        extra=()
        if ! has_option --policy.config "${RESOLVED_ARGS[@]}"; then
            extra+=(--policy.config "${CONFIG_NAME:-pi05_base_full_zekeep}")
        fi
        openpi_uv run --no-sync scripts/eval_dataset.py policy:checkpoint "${extra[@]}" "${RESOLVED_ARGS[@]}"
        ;;
    eval-real)
        if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
            openpi_uv run --no-sync scripts/inference_python/eval_real_robot.py --help
            exit 0
        fi
        resolve_path_args "$PWD" "$@"
        pre_args=()
        if ! has_option --robot-type "${RESOLVED_ARGS[@]}"; then pre_args+=(--robot-type zekeep); fi
        if ! has_option --camera-type "${RESOLVED_ARGS[@]}"; then pre_args+=(--camera-type zekeep); fi
        if ! has_option --control-frequency "${RESOLVED_ARGS[@]}"; then pre_args+=(--control-frequency "${CONTROL_FREQUENCY:-10}"); fi
        post_args=()
        if ! has_option --policy.config "${RESOLVED_ARGS[@]}"; then
            post_args+=(--policy.config "${CONFIG_NAME:-pi05_base_full_zekeep}")
        fi
        openpi_uv run --no-sync scripts/inference_python/eval_real_robot.py "${pre_args[@]}" policy:checkpoint "${post_args[@]}" "${RESOLVED_ARGS[@]}"
        ;;
    serve)
        if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
            openpi_uv run --no-sync scripts/serve_policy.py --help
            exit 0
        fi
        resolve_path_args "$PWD" "$@"
        pre_args=()
        if ! has_option --port "${RESOLVED_ARGS[@]}"; then pre_args+=(--port "${PORT:-8000}"); fi
        post_args=()
        if ! has_option --policy.config "${RESOLVED_ARGS[@]}"; then
            post_args+=(--policy.config "${CONFIG_NAME:-pi05_rtc_inference_zekeep}")
        fi
        openpi_uv run --no-sync scripts/serve_policy.py "${pre_args[@]}" policy:checkpoint "${post_args[@]}" "${RESOLVED_ARGS[@]}"
        ;;
    rtc)
        if has_option --help "$@" || has_option -h "$@"; then
            openpi_uv run --no-sync python scripts/inference_python/zekeep_rtc.py --help
            exit 0
        fi
        prepare_openpi_env
        exec bash "$openpi_dir/scripts/inference_python/zekeep_inference_rtc.sh" "$@"
        ;;
    bind-cameras)
        sudo env "PATH=$PATH" bash -c "cd '$openpi_dir' && uv run --no-sync scripts/inference_python/utils/set_v4l2_camera_rules.py"
        ;;
    *)
        printf '未知子命令：%s\n' "$command" >&2
        usage >&2
        exit 2
        ;;
esac
