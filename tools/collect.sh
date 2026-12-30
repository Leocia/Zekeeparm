#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
package_dir="$workspace_dir/src/zekeep_embodied"
config="$package_dir/configs/record.yaml"
command="${1:-help}"
if (($#)); then shift; fi

usage() {
    cat <<'HELP'
用法：./tools/collect.sh <子命令> [参数]

基于 third_party/data_collection 的统一 HDF5 数采入口（直接输出 episode_*.hdf5，供 ACT 与 π0.5 共用）。

  doctor                         检查数采环境、HDF5/SDK 依赖与相机/遥操配置文件；不连接设备
  camera-check [--seconds 5]     打开 record.yaml 双相机并检查取流与分辨率
  record-h5 [config_file=cfg/zekeep_master_slave.yaml ...]
                                 纯 Python SDK 主从采集，直接保存 episode_*.hdf5 ([S]/[E]/[R]/[Q])
  record-h5-joy [config_file=cfg/zekeep_joystick.yaml ...]
                                 纯 Python SDK 手柄遥操 + HDF5 采集，无需 ROS 2 ([S]/[E]/[R]/[Q])
  joy-teleop [--device /dev/input/js0] [--joystick_config PATH]
                                 纯 Python SDK 手柄单独遥操（不开相机、不录数据，Ctrl+C 失能退出）
  joy-check [--device /dev/input/js0]
                                 检测手柄摇杆/按键编号，不连接电机
  record-h5-ros [config_file=cfg/zekeep_ros.yaml ...]
                                 ROS 2 只读采集（监听驱动与轨迹话题），直接保存 episode_*.hdf5 ([S]/[E]/[R]/[Q])
  visualize-h5 --dataset_dir DIR --episode_idx 0 [--fps 10]
                                 可视化 HDF5 示范（双摄视频 + 关节状态/动作/误差曲线）
  replay-h5 --dataset_dir DIR --episode_idx 0 [--fps 10]
                                 纯 Python SDK 真机回放 HDF5 示范

ROS 2 快捷入口：
  driver [ROS launch 参数]        启动真机驱动，默认不使能电机
  moveit [ROS launch 参数]        启动 TF 与 MoveIt
  joy [ROS launch 参数]           启动手柄消息节点

详细步骤：src/zekeep_embodied/README.md
HELP
}

export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

resolve_path_args() {
    local caller_pwd="$1"
    shift
    RESOLVED_ARGS=()
    local opt val
    while (($#)); do
        case "$1" in
            --dataset_dir|--hw_yaml|--hardware_config|--joystick_config)
                opt="$1"
                val="${2:-}"
                if [[ -n "$val" && "$val" != /* && "$val" != ~* ]]; then
                    val="$caller_pwd/$val"
                fi
                RESOLVED_ARGS+=("$opt" "$val")
                shift 2 || shift
                ;;
            --dataset_dir=*|--hw_yaml=*|--hardware_config=*|--joystick_config=*)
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
        exec bash "$package_dir/tools/run.sh" -c '
import json, pathlib, sys
info = {"python": sys.version.split()[0], "executable": sys.executable}
for mod in ("h5py", "omegaconf", "cv2", "yaml", "serial", "zekeep_embodied.cameras", "zekeeparm_SDK"):
    try:
        __import__(mod)
        info[mod] = "ok"
    except Exception as exc:
        info[mod] = f"error: {exc}"
root = pathlib.Path(sys.argv[1])
info["record_yaml_exists"] = (root / "src/zekeep_embodied/configs/record.yaml").is_file()
info["hardware_yaml_exists"] = (root / "src/zekeep_bringup/config/zekeep_hardware.yaml").is_file()
info["teleop_yaml_exists"] = (root / "src/zekeep_teleop/configs/zhongling_b601_teleop.yaml").is_file()
info["data_collection_exists"] = (root / "third_party/data_collection/scripts/record_data.py").is_file()
print(json.dumps(info, ensure_ascii=False, indent=2))
' "$workspace_dir"
        ;;
    camera-check)
        seconds="${2:-5}"
        if [[ "${1:-}" == "--seconds" ]]; then seconds="${2:-5}"; fi
        exec bash "$package_dir/tools/run.sh" -c '
import pathlib, sys, time, yaml
from zekeep_embodied.cameras import Camera
cfg_path = pathlib.Path(sys.argv[1]).resolve()
seconds = float(sys.argv[2])
cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
cams = {}
try:
    for name, ccfg in (cfg.get("cameras") or {}).items():
        cams[name] = Camera(ccfg, cfg_path.parent)
    deadline = time.monotonic() + seconds
    counts = {name: 0 for name in cams}
    last_seq = {name: 0 for name in cams}
    shapes = {}
    while time.monotonic() < deadline:
        for name, cam in cams.items():
            try:
                img, _, seq = cam.snapshot()
            except RuntimeError:
                continue
            if seq != last_seq[name]:
                last_seq[name] = seq
                counts[name] += 1
                shapes[name] = list(img.shape)
        time.sleep(0.01)
    for name in cams:
        print(f"camera={name} frames={counts[name]} fps={counts[name]/max(seconds,1e-6):.1f} shape={shapes.get(name)}")
finally:
    for cam in cams.values():
        cam.close()
' "$config" "$seconds"
        ;;
    driver|moveit|joy)
        set +u
        source "$workspace_dir/tools/activate_ros.sh"
        set -u
        case "$command" in
            driver) exec ros2 launch zekeep_bringup driver.launch.py auto_enable:=false "$@" ;;
            moveit) exec ros2 launch zekeep_moveit_config hardware.launch.py arm_namespace:=zekeep use_rviz:=false "$@" ;;
            joy) exec ros2 run joy joy_node --ros-args -p autorepeat_rate:=20.0 "$@" ;;
        esac
        ;;
    record-h5)
        h5_dir="$workspace_dir/third_party/data_collection"
        cfg_arg=()
        has_cfg=0
        for arg in "$@"; do
            [[ "$arg" == config_file=* ]] && has_cfg=1
        done
        if [[ "$has_cfg" -eq 0 ]]; then
            cfg_arg=(config_file=cfg/zekeep_master_slave.yaml)
        fi
        cd "$h5_dir"
        exec bash "$package_dir/tools/run.sh" -m scripts.record_data "${cfg_arg[@]}" "$@"
        ;;
    record-h5-joy)
        h5_dir="$workspace_dir/third_party/data_collection"
        cfg_arg=()
        has_cfg=0
        for arg in "$@"; do
            [[ "$arg" == config_file=* ]] && has_cfg=1
        done
        if [[ "$has_cfg" -eq 0 ]]; then
            cfg_arg=(config_file=cfg/zekeep_joystick.yaml)
        fi
        cd "$h5_dir"
        exec bash "$package_dir/tools/run.sh" -m scripts.record_data "${cfg_arg[@]}" "$@"
        ;;
    joy-teleop)
        resolve_path_args "$PWD" "$@"
        cd "$workspace_dir/third_party/data_collection"
        exec bash "$package_dir/tools/run.sh" -m utils.joystick_input --teleop "${RESOLVED_ARGS[@]}"
        ;;
    joy-check)
        cd "$workspace_dir/third_party/data_collection"
        exec bash "$package_dir/tools/run.sh" -m utils.joystick_input --probe "$@"
        ;;
    record-h5-ros)
        h5_dir="$workspace_dir/third_party/data_collection"
        cfg_arg=()
        has_cfg=0
        for arg in "$@"; do
            [[ "$arg" == config_file=* ]] && has_cfg=1
        done
        if [[ "$has_cfg" -eq 0 ]]; then
            cfg_arg=(config_file=cfg/zekeep_ros.yaml)
        fi
        cd "$h5_dir"
        exec bash "$package_dir/tools/run_ros.sh" -m scripts.record_data "${cfg_arg[@]}" "$@"
        ;;
    visualize-h5)
        resolve_path_args "$PWD" "$@"
        cd "$workspace_dir/third_party/data_collection"
        exec bash "$package_dir/tools/run.sh" -m scripts.visualize_h5_episode "${RESOLVED_ARGS[@]}"
        ;;
    replay-h5)
        resolve_path_args "$PWD" "$@"
        cd "$workspace_dir/third_party/data_collection"
        exec bash "$package_dir/tools/run.sh" -m scripts.replay_data "${RESOLVED_ARGS[@]}"
        ;;
    *) printf '未知子命令：%s\n' "$command" >&2; usage >&2; exit 2 ;;
esac
