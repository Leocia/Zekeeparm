#!/usr/bin/env bash
set -euo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
aloha_dir="$workspace_dir/third_party/aloha_act"
source "$workspace_dir/tools/environment.sh"

command="${1:-help}"
if (($#)); then shift; fi

usage() {
    cat <<'HELP'
用法：./tools/act.sh <子命令> [参数]

基于 IMETA-Robotics/aloha_act (DETR-VAE) + 纯 Python SDK (zekeeparm_SDK) 的 ACT 训练与真机推理入口。
环境安装：bash tools/install_optional.sh openpi（独立 ACT 环境可用 models）

子命令：
  doctor
      检查 ACT 解释器、PyTorch/CUDA 实际运算、detr、h5py、zekeeparm_SDK 与配置文件；不连接真机。

  convert --source_dir <RAW或V3目录> --output_dir data/aloha_act/<任务名>
      将 collect.sh 原始目录或 LeRobot v3 数据转换为 aloha_act 所需的 episode_*.hdf5（自动 deg->rad）。
      （若直接使用 ./tools/collect.sh record-h5 采集，已直接输出 HDF5，无需转换。）

  train [--task_name zekeep_pick_place ...]
      启动 ACT 训练（默认调用 third_party/aloha_act/train.sh，可传任意 train.py 参数覆盖）。

  eval-dataset [--task_name zekeep_pick_place --episode_idx 0 ...]
      在 HDF5 数据集上离线评估，打印 MSE/RMSE/MAE/R² 并生成预测对比曲线 figure.png。

  eval-real [--task_name zekeep_pick_place --control_rate 10 --temporal_agg ...]
      纯 Python SDK 真机推理（直连 zekeeparm_SDK + record.yaml 双相机，无需 ROS 2；Ctrl+C 安全断开）。

  driver / joy / moveit
      兼容快捷入口：转发启动 ROS 2 驱动/MoveIt。

详细说明：src/zekeep_act/README.md
HELP
}

case "$command" in
    driver|joy|moveit)
        set +u
        source "$workspace_dir/tools/activate_ros.sh"
        set -u
        export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
        if [[ "$command" == driver ]]; then
            exec ros2 launch zekeep_bringup driver.launch.py auto_enable:=false "$@"
        elif [[ "$command" == moveit ]]; then
            exec ros2 launch zekeep_moveit_config hardware.launch.py arm_namespace:=zekeep use_rviz:=false "$@"
        else
            exec ros2 run joy joy_node --ros-args -p autorepeat_rate:=20.0 "$@"
        fi
        ;;
esac

resolve_act_python() {
    local forge="${ZKEEP_MINIFORGE_DIR:-$HOME/miniforge3}"
    local conda_root="${ZKEEP_MINICONDA_DIR:-$HOME/miniconda3}"
    local candidate
    if [[ -n "${ACT_PYTHON:-}" ]]; then
        printf '%s\n' "$ACT_PYTHON"
        return 0
    fi
    for candidate in \
        "$workspace_dir/third_party/openpi/.venv/bin/python" \
        "$forge/envs/act/bin/python" \
        "$conda_root/envs/zekeeparm/bin/python"; do
        if [[ -x "$candidate" ]] && env -u PYTHONHOME PYTHONNOUSERSITE=1 \
            PYTHONPATH="$aloha_dir:${PYTHONPATH:-}" \
            LD_LIBRARY_PATH="$(dirname "$(dirname "$candidate")")/lib:${LD_LIBRARY_PATH:-}" \
            "$candidate" -c 'import torch, h5py, detr; assert (not torch.cuda.is_available()) or (torch.zeros(1, device="cuda") + 1).item() == 1' 2>/dev/null; then
            printf '%s\n' "$candidate"
            return 0
        fi
    done
    printf '%s\n' "$forge/envs/act/bin/python"
}

export_act_env() {
    local runtime="$1"
    local env_lib
    env_lib="$(dirname "$(dirname "$runtime")")/lib"
    export PATH="$(dirname "$runtime"):$PATH"
    export PYTHONNOUSERSITE=1
    export PYTHONPATH="$aloha_dir:${PYTHONPATH:-}"
    if [[ -d "$env_lib" ]]; then
        export LD_LIBRARY_PATH="$env_lib:${LD_LIBRARY_PATH:-}"
    fi
}

act_python() {
    local runtime
    runtime="$(resolve_act_python)"
    [[ -x "$runtime" ]] || {
        printf '未找到 ACT Python：%s；请先运行 bash tools/install_optional.sh openpi 或 models\n' "$runtime" >&2
        exit 1
    }
    export_act_env "$runtime"
    (cd "$aloha_dir" && "$runtime" "$@")
}

resolve_path_args() {
    local caller_pwd="$1"
    shift
    RESOLVED_ARGS=()
    local opt val
    while (($#)); do
        case "$1" in
            --source_dir|--output_dir|--ckpt_dir|--dataset_dir|--hw_yaml|--record_config|--hardware_config)
                opt="$1"
                val="${2:-}"
                if [[ -n "$val" && "$val" != /* && "$val" != ~* ]]; then
                    val="$caller_pwd/$val"
                fi
                RESOLVED_ARGS+=("$opt" "$val")
                shift 2 || shift
                ;;
            --source_dir=*|--output_dir=*|--ckpt_dir=*|--dataset_dir=*|--hw_yaml=*|--record_config=*|--hardware_config=*)
                opt="${1%%=*}"
                val="${1#*=}"
                if [[ -n "$val" && "$val" != /* && "$val" != ~* ]]; then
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
        [[ -d "$aloha_dir" ]] || { printf '缺少 %s\n' "$aloha_dir" >&2; exit 1; }
        act_python -c '
import json, pathlib, sys
info = {"python": sys.version.split()[0], "executable": sys.executable}
for mod in ("torch", "torchvision", "detr", "h5py", "cv2", "einops", "sklearn", "zekeeparm_SDK"):
    try:
        __import__(mod)
        info[mod] = "ok"
    except Exception as exc:
        info[mod] = f"error: {exc}"
try:
    import torch
    info["torch_version"] = torch.__version__
    info["cuda_version"] = torch.version.cuda
    info["cuda_available"] = bool(torch.cuda.is_available())
    if torch.cuda.is_available():
        info["cuda_device"] = torch.cuda.get_device_name(0)
        if (torch.ones(1, device="cuda") + 1).item() != 2:
            raise RuntimeError("CUDA 运算结果异常")
        info["cuda_operation"] = "ok"
    else:
        info["cuda_operation"] = "skipped"
except Exception as exc:
    info["cuda_operation"] = f"error: {exc}"
root = pathlib.Path(".").resolve().parents[1]
info["record_yaml_exists"] = (root / "src/zekeep_embodied/configs/record.yaml").is_file()
info["hardware_yaml_exists"] = (root / "src/zekeep_bringup/config/zekeep_hardware.yaml").is_file()
print(json.dumps(info, ensure_ascii=False, indent=2))
if any(isinstance(value, str) and value.startswith("error:") for value in info.values()):
    sys.exit(1)
'
        ;;
    convert)
        resolve_path_args "$PWD" "$@"
        # LeRobot v3 requires PyArrow, which may only be present in the OpenPI environment.
        converter="$workspace_dir/third_party/openpi/.venv/bin/python"
        if [[ -z "${ACT_PYTHON:-}" && -x "$converter" ]] && "$converter" -c 'import cv2, h5py, pyarrow' 2>/dev/null; then
            ACT_PYTHON="$converter"
        fi
        act_python convert_zekeep_to_hdf5.py "${RESOLVED_ARGS[@]}"
        ;;
    train)
        if [[ $# -gt 0 && ("$1" == "-h" || "$1" == "--help") ]]; then
            act_python train.py --help
            exit 0
        fi
        resolve_path_args "$PWD" "$@"
        runtime="$(resolve_act_python)"
        export_act_env "$runtime"
        exec bash "$aloha_dir/train.sh" "${RESOLVED_ARGS[@]}"
        ;;
    eval-dataset)
        if [[ $# -gt 0 && ("$1" == "-h" || "$1" == "--help") ]]; then
            act_python eval_dataset.py --help
            exit 0
        fi
        resolve_path_args "$PWD" "$@"
        runtime="$(resolve_act_python)"
        export_act_env "$runtime"
        exec bash "$aloha_dir/eval_dataset.sh" "${RESOLVED_ARGS[@]}"
        ;;
    eval-real)
        if [[ $# -gt 0 && ("$1" == "-h" || "$1" == "--help") ]]; then
            act_python eval_real_robot.py --help
            exit 0
        fi
        resolve_path_args "$PWD" "$@"
        runtime="$(resolve_act_python)"
        export_act_env "$runtime"
        exec bash "$aloha_dir/eval_real_robot.sh" "${RESOLVED_ARGS[@]}"
        ;;
    *)
        printf '未知子命令：%s\n' "$command" >&2
        usage >&2
        exit 2
        ;;
esac
