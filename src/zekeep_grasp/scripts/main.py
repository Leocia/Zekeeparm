"""Minimal direct-SDK visual grasp route.

Pipeline: YOLO target -> single-frame GraspNet -> gripper point-cloud filter
-> TCP floor check -> three-pose SDK IK precheck -> grasp/retreat/place/ready.

This script deliberately does not start ROS or MoveIt. It owns the motor port
through ``OfficialSdkRobot`` and must not run beside a ROS driver or Gateway.
"""

from __future__ import annotations

import argparse
import csv
import signal
import os
import re
import sys
import threading
import time
from pathlib import Path
from typing import Any

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
os.environ.setdefault("QT_QPA_FONTDIR", "/usr/share/fonts/truetype")

PROJECT_ROOT = Path(__file__).resolve().parents[1]
SDK_ROOT = PROJECT_ROOT.parents[1] / "zekeeparm_SDK"
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))
if str(SDK_ROOT) not in sys.path:
    sys.path.insert(1, str(SDK_ROOT))

from utils.native_runtime import configure_opencv_qt, preload_environment_libstdcpp  # noqa: E402

preload_environment_libstdcpp()

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from drivers.camera import make_camera  # noqa: E402
from drivers.robot.official_sdk_robot import OfficialSdkRobot  # noqa: E402
from utils.camera_utils import (  # noqa: E402
    camera_to_base_from_hand_eye_reference,
    configure_camera,
    load_config,
    load_hand_eye,
)
from utils.cube_perception import (  # noqa: E402
    assess_cube_geometry,
)
from utils.graspnet_utils import (  # noqa: E402
    build_net,
    draw_detections_overlay,
    grasp_to_base_poses,
    infer_frame,
    resolve_checkpoint_path,
    select_target,
    target_status_text,
)
import utils.graspnet_utils as graspnet_utils  # noqa: E402
from utils.orientation_constraints import OrientationConstraint, constrain_rotation  # noqa: E402
from utils.transforms import pose6d_to_mat4  # noqa: E402
from utils.urdf_gripper_collision import (  # noqa: E402
    UrdfGripperCollisionModel,
    transform_points,
)
from utils.official_grasp_runtime import mask_obb  # noqa: E402
from utils.official_execution import (  # noqa: E402
    MotionGateError,
    validate_execution_targets,
)
from utils.shape_orientation import masked_depth_points_base  # noqa: E402
from utils.fixed_placement import (  # noqa: E402
    PlacementSafetyError,
    confirm_placement,
    validate_placement_before_motion,
)
from utils.yolo_utils import (  # noqa: E402
    detect_objects, load_yolo, select_target_at_pixel, target_mask_iou,
)
try:  # noqa: E402
    from scripts.grasp_candidates import (
        _anchor_grasps_to_measured_center,
        _choose_candidate,
        _command_grasp_z,
        _far_pregrasp_offset_candidates,
        _joint_transition_waypoints,
        _offset_candidate_values,
        _pose_variants,
        _pregrasp_offset_candidates,
        _project_base_point_to_pixel,
        _rotation_within_downward_tilt,
        _save_snapshot,
        _simple_cfg,
        _snapshot_feedback,
        _sorted_grasps,
        _target_ray_at_base_z,
        _validated_solutions_with_transit,
    )
except ImportError:
    from grasp_candidates import (
        _anchor_grasps_to_measured_center,
        _choose_candidate,
        _command_grasp_z,
        _far_pregrasp_offset_candidates,
        _joint_transition_waypoints,
        _offset_candidate_values,
        _pose_variants,
        _pregrasp_offset_candidates,
        _project_base_point_to_pixel,
        _rotation_within_downward_tilt,
        _save_snapshot,
        _simple_cfg,
        _snapshot_feedback,
        _sorted_grasps,
        _target_ray_at_base_z,
        _validated_solutions_with_transit,
    )


def _args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Minimal direct-SDK visual grasp")
    parser.add_argument("--config", default=str(PROJECT_ROOT / "config" / "default.yaml"))
    parser.add_argument("--target-class", default=None)
    parser.add_argument("--camera-type", default=None)
    parser.add_argument("--checkpoint", default=None)
    parser.add_argument("--record-j4-csv", type=Path,
                        help="record 10 seconds of J4 feedback after reaching the ready pose")
    return parser.parse_args()


def _record_j4(robot: OfficialSdkRobot, path: Path, stop: threading.Event) -> None:
    try:
        motor = robot._arm._motor_map["joint4"]
        mapping = robot._arm._rebot_joint_mapping
        index = mapping.names.index("joint4")
        direction = mapping.directions[index]
        with path.open("x", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("elapsed_s", "control_mode", "target_rad", "position_rad",
                             "velocity_rad_s", "feedback_torque_nm", "feedback_age_s",
                             "feedback_sequence", "motor_status"))
            started = time.monotonic()
            while not stop.is_set():
                elapsed = time.monotonic() - started
                if elapsed >= 10.0:
                    break
                snapshot = motor.get_state_snapshot()
                if snapshot is not None:
                    state = snapshot.state
                    position = direction * (state.pos - mapping.encoder_zeros[index]) + mapping.model_zeros[index]
                    writer.writerow((elapsed, robot.arm_control_mode, robot._controller._q_target[index],
                                     position, direction * state.vel, direction * state.torq,
                                     snapshot.feedback_age_s, snapshot.feedback_sequence,
                                     state.status_code))
                stop.wait(0.01)
        status = "采集中止，已保存部分数据" if stop.is_set() else "10 秒采集完成"
        print(f"[J4] {status} {path.resolve()}", flush=True)
    except Exception as exc:
        print(f"[J4] 采集失败 {exc}", flush=True)


def _target_class(cfg: dict[str, Any], args: argparse.Namespace) -> str:
    value = args.target_class
    if value is None:
        value = (cfg.get("graspnet") or {}).get("target_class")
    value = str(value or "").strip()
    if not value:
        raise ValueError("target class required: pass --target-class or set graspnet.target_class")
    return value


def _execute_candidate(
    robot: OfficialSdkRobot,
    poses: tuple[tuple[float, ...], ...],
    solutions: list[np.ndarray],
    cfg: dict[str, Any],
    *,
    class_name: str = "",
) -> bool:
    place = cfg.get("place") or {}
    # Defence in depth: the caller already validated + confirmed before
    # calling, but re-check here, still before open_gripper/any motion.
    # PlacementSafetyError must not trigger recovery motion in the caller.
    place_name, place_target = validate_placement_before_motion(place, class_name)
    official_cfg = cfg.get("official_sdk") or {}
    grasp_duration = float(official_cfg.get("segment_duration_s", 2.0))
    if grasp_duration <= 0.0:
        grasp_duration = 2.0
    transit_duration = float(
        official_cfg.get("transit_duration_s", grasp_duration)
    )
    if transit_duration <= 0.0:
        transit_duration = grasp_duration
    robot.open_gripper()
    transit_count = max(0, len(solutions) - 3)
    for index, transit_target in enumerate(solutions[:transit_count], start=1):
        print(f"[Grasp] move transit {index}/{transit_count}")
        robot.move_joints_and_wait(np.asarray(transit_target), transit_duration)
    grasp_solutions = solutions[transit_count:]
    if len(grasp_solutions) != 3:
        raise MotionGateError("candidate must contain pregrasp, grasp, and retreat joints")
    print("[Grasp] move pregrasp")
    robot.move_to_traj_and_wait(
        np.asarray(poses[0]), grasp_solutions[0], transit_duration
    )

    wait_before = max(0.0, float(place.get("pre_grasp_wait_s", 1.0)))
    print(f"[Grasp] wait before closing {wait_before:.1f}s")
    time.sleep(wait_before)
    print("[Grasp] move grasp")
    robot.move_to_traj_and_wait(
        np.asarray(poses[1]), grasp_solutions[1], grasp_duration
    )
    holding = robot.grasp()
    print("[Grasp] holding object" if holding else "[Grasp] empty grasp")
    post_grasp_wait = max(0.0, float(place.get("post_grasp_wait_s", 1.0)))
    print(f"[Grasp] wait for hold confirmation {post_grasp_wait:.1f}s")
    time.sleep(post_grasp_wait)
    if not holding:
        # Empty grasp: retreat along the validated retreat pose first
        # (gripper still closed/empty), only then release and return
        # ready. Never sweep from grasp height straight to ready.
        print("[Grasp] empty grasp; move retreat before release")
        robot.move_to_traj_and_wait(
            np.asarray(poses[2]), grasp_solutions[2], transit_duration
        )
        robot.release()
        robot.move_ready()
        return False
    print("[Grasp] move retreat")
    robot.move_to_traj_and_wait(
        np.asarray(poses[2]), grasp_solutions[2], transit_duration
    )

    print(f"[Place] move {place_name} for {class_name or 'unclassified object'}")
    robot.move_joints_and_wait(place_target, float(place.get("joint_duration_s", 4.0)))
    time.sleep(float(place.get("pre_release_wait_s", 1.0)))
    robot.release()
    time.sleep(float(place.get("post_release_wait_s", 1.0)))
    print("[Place] return ready")
    robot.move_joints_and_wait(
        robot.ready_joints(), float(place.get("return_duration_s", 4.0))
    )
    print("[Idle] gripper released; robot is at ready pose, waiting for next G command")
    return True


def infer_configured_frame(net, color, depth, camera_K, cfg, yolo, yolo_opts, target_class, selected_target_override=None):
    """Use the same GraspNet ROI, depth and candidate filters for CLI and web."""
    gp_cfg = cfg.get("graspnet") or {}
    collision_thresh, voxel = _simple_cfg(cfg)[4:]
    return infer_frame(
        net,
        color,
        depth,
        np.asarray(camera_K, dtype=np.float64),
        num_point=int(gp_cfg.get("num_point", 20000)),
        min_depth=float(gp_cfg.get("min_depth", 0.05)),
        max_depth=float(gp_cfg.get("max_depth", 1.0)),
        collision_thresh=collision_thresh,
        voxel_size=voxel,
        yolo_model=yolo,
        yolo_opts=yolo_opts,
        target_class=target_class,
        target_margin_px=int(gp_cfg.get("target_margin_px", 12)),
        target_expand_ratio=float(gp_cfg.get("target_expand_ratio", 1.0)),
        target_depth_tolerance_m=float(gp_cfg.get("target_depth_tolerance_m", 0.040)),
        target_min_edge_distance_px=float(gp_cfg.get("target_min_edge_distance_px", 6.0)),
        target_center_score_weight=float(gp_cfg.get("target_center_score_weight", 0.20)),
        target_depth_window_radius_px=int(gp_cfg.get("target_depth_window_radius_px", 4)),
        target_min_mask_support=float(gp_cfg.get("target_min_mask_support", 0.80)),
        target_min_valid_depth_fraction=float(gp_cfg.get("target_min_valid_depth_fraction", 0.80)),
        target_max_local_depth_deviation_m=float(gp_cfg.get("target_max_local_depth_deviation_m", 0.005)),
        target_max_center_depth_error_m=float(gp_cfg.get("target_max_center_depth_error_m", 0.015)),
        max_grasp_width_m=float((cfg.get("robot") or {}).get("gripper_max_width_m", 0.062)),
        selected_target_override=selected_target_override,
    )


def main(*, click_to_grasp: bool = False, continuous: bool = False) -> int:
    args = _args()
    if args.record_j4_csv is not None and (args.record_j4_csv.exists()
                                          or not args.record_j4_csv.parent.is_dir()):
        raise ValueError("--record-j4-csv requires a new file in an existing directory")
    cfg = load_config(args.config)
    cfg = configure_camera(cfg, args)
    if click_to_grasp:
        target_class = None
    elif continuous:
        target_class = args.target_class or (cfg.get("graspnet") or {}).get("target_class") or "cube"
        target_class = " ".join(str(target_class).casefold().replace("cube", " block").split())
        if not target_class:
            raise ValueError("continuous grasp target class must not be empty")
    else:
        target_class = _target_class(cfg, args)
    min_z, pre_offset, retreat_offset, insertion_depth, _, _ = _simple_cfg(cfg)
    gp_cfg = cfg.get("graspnet") or {}
    checkpoint = args.checkpoint or gp_cfg.get("checkpoint", "checkpoint-rs.tar")
    checkpoint_path = resolve_checkpoint_path(str(checkpoint), project_root=PROJECT_ROOT)
    if not (cfg.get("place") or {}).get("enabled", False):
        # Intercepted before camera/robot connection: no motion at all.
        print("[Config] place.enabled=false: placement is off by default.")
        print("[Config] Verify place.named_joint_targets_rad on site under "
              "supervision, check place.class_targets, then set "
              "place.enabled=true in config/default.yaml and restart.")
        return 1
    camera = make_camera(cfg)
    robot = OfficialSdkRobot(cfg)
    collision_model = None
    yolo = None
    faulted = False
    normal_shutdown = False
    record_stop = threading.Event()
    recorder = None
    previous_signals = {sig: signal.signal(sig, signal.default_int_handler)
                        for sig in (signal.SIGTERM, signal.SIGHUP)}
    try:
        # Initialize the preview before camera workers or motor connection.
        window = (
            "Click Target Grasp" if click_to_grasp else
            "Continuous Direct SDK Grasp" if continuous else "Simple Direct SDK Grasp"
        )
        configure_opencv_qt()
        print("[Startup] 正在创建预览窗口（尚未连接机械臂）", flush=True)
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        cv2.imshow(window, np.zeros((480, 640, 3), dtype=np.uint8))
        cv2.waitKey(1)
        print("[Startup] 预览窗口已就绪", flush=True)
        hand_eye_reference_frame = str(
            (cfg.get("robot") or {}).get("end_effector_frame", "")
        ).strip()
        if not hand_eye_reference_frame:
            raise RuntimeError("robot.end_effector_frame is required for hand-eye FK")
        T_hand_eye, mode = load_hand_eye(
            PROJECT_ROOT,
            str(cfg["camera"]["type"]).lower(),
            expected_reference_frame=hand_eye_reference_frame,
        )
        if T_hand_eye is None or mode != "eye_in_hand":
            raise RuntimeError("eye-in-hand calibration required")
        yolo, yolo_opts = load_yolo(
            cfg,
            project_root=PROJECT_ROOT,
            extra_classes=[target_class] if target_class else [],
        )
        net = build_net(checkpoint_path, num_view=int(gp_cfg.get("num_view", 300)))
        # Load every fallible perception asset before enabling or moving the
        # arm. A missing model must never leave the robot suddenly disabled at
        # the ready pose.
        camera.open()
        camera.warm_up(20)
        robot.connect()
        safety_cfg = cfg.get("safety") or {}
        if bool(safety_cfg.get("table_collision_enabled", True)):
            robot_cfg = cfg.get("robot") or {}
            urdf_path = Path(str(robot_cfg.get("urdf_path", "")))
            if not urdf_path.is_absolute():
                urdf_path = (PROJECT_ROOT / urdf_path).resolve()
            collision_model = UrdfGripperCollisionModel(
                urdf_path,
                open_width_m=float(robot_cfg.get("gripper_max_width_m", 0.062)),
                end_frame="grasp_tcp",
            )
            print("[Safety] MoveIt worktable geometry mirrored by local URDF swept-path check")
        print("[Startup] 相机预热完成，准备移动到预备位", flush=True)
        try:
            robot.move_ready()
        except Exception as exc:
            # Cleanup can wait for operator input before the traceback is shown.
            print(f"[Startup] 预备位运动失败：{type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
            raise
        print("[Startup] 预备位运动完成，进入主循环", flush=True)
        if args.record_j4_csv is not None:
            print("[J4] 开始采集 10 秒", flush=True)
            recorder = threading.Thread(target=_record_j4, args=(robot, args.record_j4_csv, record_stop))
            recorder.start()
        frozen = False
        last_display = None
        live_detections = []
        live_selected = None
        target_miss_count = 0
        target_miss_hold = 5
        frame_index = 0
        click_frame = None
        clicked_target = None
        resume_clicked = False
        source_targets = None

        def on_mouse(event, x, y, flags, param):
            nonlocal clicked_target, resume_clicked
            if event == cv2.EVENT_RBUTTONDOWN and frozen:
                resume_clicked = True
            if event == cv2.EVENT_LBUTTONDOWN and not frozen and clicked_target is None:
                clicked_target = select_target_at_pixel(live_detections, x, y)
                if clicked_target is None:
                    print("[Click] no detected target at this pixel; click inside an object mask")

        if click_to_grasp:
            cv2.setMouseCallback(window, on_mouse)
            print("[Click] left-click object to grasp; right-click/R resumes; Q/Esc exits")
        if continuous:
            print(f"[Continuous] grasping {target_class}; stops when none remain or a grasp fails")
        while True:
            color, depth = camera.get_frame()
            if color is None or depth is None:
                continue
            frame_index += 1
            display = color
            detected_this_frame = False
            if frame_index % max(1, int(yolo_opts.get("infer_every", 3))) == 0 and not frozen:
                _, new_detections = detect_objects(yolo, color, yolo_opts)
                detected_this_frame = True
                if continuous:
                    if source_targets is None:
                        source_targets = [
                            target for target in new_detections
                            if select_target([target], target_class) is not None
                        ]
                    # Only revisit unfinished source regions, never objects already placed.
                    new_detections = [
                        target for target in new_detections
                        if any(target_mask_iou(target, source) >= 0.5 for source in source_targets)
                    ]
                new_selected = None if click_to_grasp else select_target(new_detections, target_class)
                if click_to_grasp or continuous or new_selected is not None:
                    live_detections = new_detections
                    live_selected = new_selected
                    target_miss_count = 0
                    if click_to_grasp:
                        # Keep RGB, depth and instance masks from the same displayed frame.
                        click_frame = (color.copy(), depth.copy())
                else:
                    target_miss_count += 1
                    if target_miss_count >= target_miss_hold:
                        live_detections = new_detections
                        live_selected = None
            if not frozen:
                if click_to_grasp and click_frame is not None:
                    color, depth = click_frame
                display = draw_detections_overlay(
                    color,
                    live_detections,
                    live_selected,
                    target_class,
                )
                cv2.putText(
                    display,
                    target_status_text(
                        live_selected,
                        live_detections,
                        target_class,
                    ),
                    (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (255, 255, 255),
                    2,
                )
                if click_to_grasp:
                    cv2.putText(display, "Left-click object = grasp | Q = quit", (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
            if frozen and last_display is not None:
                display = last_display.copy()
                help_text = "[FROZEN] Right-click/R=resume Q=quit" if click_to_grasp else "[FROZEN] G=grasp R=resume Q=quit"
                cv2.putText(display, help_text, (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 215, 255), 2)
            cv2.imshow(window, display)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                break
            if key in (ord("r"), ord("R")) or resume_clicked:
                frozen = False
                last_display = None
                resume_clicked = False
                clicked_target = None
                if click_to_grasp:
                    click_frame = None
                    live_detections = []
                continue
            if continuous and detected_this_frame and live_selected is None:
                print(f"[Continuous] no matching target in remaining source regions; stopped ({len(source_targets)} unresolved)")
                if source_targets:
                    normal_shutdown = True
                    return 1
                break
            if click_to_grasp:
                if clicked_target is None or click_frame is None:
                    continue
                color, depth = click_frame
                live_selected = clicked_target
                clicked_target = None
            elif continuous:
                if not detected_this_frame:
                    continue
            elif key not in (ord("g"), ord("G")):
                continue
            frozen = True
            if not click_to_grasp and not continuous:
                color, depth = camera.get_frame()
            selected_target_override = live_selected
            if selected_target_override is not None:
                print(
                    "[G] reuse live target: "
                    f"{selected_target_override.class_name} "
                    f"{selected_target_override.conf:.2f}"
                )
            result = infer_configured_frame(
                net, color, depth, camera.K, cfg, yolo, yolo_opts,
                target_class, selected_target_override,
            )
            if result.best is None:
                print(f"[G] no valid target/grasp: {result.status}")
                last_display = _snapshot_feedback(
                    color, live_detections, live_selected, None,
                    camera.K.astype(np.float64),
                    f"GRASP FAILED: {result.status}", target_class
                )
                _save_snapshot(last_display, cfg, "failed_no_grasp")
                frozen = True
                if continuous:
                    normal_shutdown = True
                    return 1
                continue
            q_capture = robot.current_joints()
            T_cam2base = camera_to_base_from_hand_eye_reference(
                robot.kinematics,
                q_capture,
                T_hand_eye,
                cfg,
                hand_eye_reference_frame,
            )
            if not _anchor_grasps_to_measured_center(
                result,
                depth,
                camera.K.astype(np.float64),
                T_cam2base,
                cfg,
                min_z=min_z,
            ):
                print("[G] no reliable measured object center")
                last_display = _snapshot_feedback(
                    color, live_detections, live_selected, None,
                    camera.K.astype(np.float64),
                    "GRASP FAILED: no reliable center", target_class
                )
                _save_snapshot(last_display, cfg, "failed_no_center")
                frozen = True
                if continuous:
                    normal_shutdown = True
                    return 1
                continue
            candidate = _choose_candidate(
                result,
                robot,
                T_cam2base,
                min_z=min_z,
                pre_offset=pre_offset,
                retreat_offset=retreat_offset,
                insertion_depth=insertion_depth,
                config=cfg,
                collision_model=collision_model,
            )
            if candidate is None:
                print("[G] no candidate passed Z floor and three-pose IK")
                last_display = _snapshot_feedback(
                    color,
                    live_detections,
                    live_selected,
                    None,
                    camera.K.astype(np.float64),
                    "GRASP FAILED: no executable candidate",
                    target_class,
                )
                _save_snapshot(last_display, cfg, "failed_no_ik")
                frozen = True
                if continuous:
                    normal_shutdown = True
                    return 1
                continue
            selected_grasp, poses, solutions = candidate
            snapshot = _snapshot_feedback(
                color,
                live_detections,
                live_selected,
                selected_grasp,
                camera.K.astype(np.float64),
                "GRASP PLANNED",
                target_class,
            )
            # Placement safety gate, before any motion, for G-key, click
            # and continuous modes alike (all reach execution here):
            # place disabled or class unmapped -> stop this cycle with
            # the arm unmoved; otherwise show class + placement point
            # and require terminal confirmation (focus the terminal;
            # the preview window is frozen while input() waits).
            class_name = (
                result.selected_target.class_name if result.selected_target else ""
            )
            try:
                place_name, _place_target = validate_placement_before_motion(
                    cfg.get("place") or {}, class_name
                )
            except PlacementSafetyError as exc:
                print(f"[Place] blocked before motion: {exc}")
                last_display = _snapshot_feedback(
                    snapshot, live_detections, live_selected, selected_grasp,
                    camera.K.astype(np.float64),
                    "GRASP BLOCKED: placement not configured", target_class
                )
                _save_snapshot(last_display, cfg, "blocked_placement")
                frozen = True
                if continuous:
                    normal_shutdown = True
                    return 1
                continue
            if not confirm_placement(class_name, place_name):
                last_display = _snapshot_feedback(
                    snapshot, live_detections, live_selected, selected_grasp,
                    camera.K.astype(np.float64),
                    "GRASP CANCELLED by operator", target_class
                )
                _save_snapshot(last_display, cfg, "cancelled_by_operator")
                frozen = True
                if continuous:
                    # Cancelling stops this continuous run rather than
                    # re-detecting the same object and asking again.
                    print("[Continuous] cancelled by operator; stopped, no motion")
                    normal_shutdown = True
                    return 1
                continue
            try:
                executed = _execute_candidate(
                    robot,
                    poses,
                    solutions,
                    cfg,
                    class_name=class_name,
                )
            except PlacementSafetyError as exc:
                # Raised before motion inside _execute_candidate; do NOT
                # run the release+move_ready recovery below.
                print(f"[Place] blocked before motion: {exc}")
                last_display = _snapshot_feedback(
                    snapshot, live_detections, live_selected, selected_grasp,
                    camera.K.astype(np.float64),
                    f"GRASP BLOCKED: {exc}", target_class
                )
                _save_snapshot(last_display, cfg, "blocked_placement")
                frozen = True
                if continuous:
                    normal_shutdown = True
                    return 1
                continue
            except MotionGateError as exc:
                print(f"[Align] failed; aborting grasp: {exc}")
                last_display = _snapshot_feedback(
                    snapshot, live_detections, live_selected, selected_grasp,
                    camera.K.astype(np.float64), f"GRASP FAILED: {exc}", target_class
                )
                _save_snapshot(last_display, cfg, "failed_alignment")
                try:
                    robot.release()
                    robot.move_ready()
                except Exception as recovery_exc:
                    print(f"[ERROR] alignment recovery failed: {recovery_exc}")
                    faulted = True
                    robot.hold_current()
                    return 1
                frozen = True
                if continuous:
                    normal_shutdown = True
                    return 1
                continue
            except Exception as exc:
                print(f"[ERROR] grasp route failed: {exc}")
                last_display = _snapshot_feedback(
                    snapshot, live_detections, live_selected, None,
                    camera.K.astype(np.float64), f"GRASP FAILED: {exc}", target_class
                )
                _save_snapshot(last_display, cfg, "failed_execution")
                frozen = True
                faulted = True
                try:
                    robot.hold_current()
                except Exception as recovery_exc:
                    print(f"[ERROR] hold failed; disconnecting without more motion: {recovery_exc}")
                print("[ERROR] fault latched; operator recovery is required")
                return 1
            last_display = _snapshot_feedback(
                color,
                live_detections,
                live_selected,
                selected_grasp,
                camera.K.astype(np.float64),
                "GRASP SUCCESS" if executed else "EMPTY GRASP",
                target_class,
            )
            # Keep the completed snapshot visible.  R resumes live view;
            # G can still start the next grasp cycle while this frame stays.
            frozen = True
            _save_snapshot(last_display, cfg, "success" if executed else "empty_grasp")
            if continuous:
                if not executed:
                    print("[Continuous] empty grasp; stopped for operator inspection")
                    normal_shutdown = True
                    return 1
                source_targets = [
                    source for source in source_targets
                    if target_mask_iou(source, live_selected) < 0.5
                ]
                frozen = False
                live_detections = []
                live_selected = None
                camera.warm_up(5)
                continue
            if executed:
                print("[Idle] waiting for next grasp command (G)")
        normal_shutdown = True
        return 0
    finally:
        if recorder is not None:
            record_stop.set()
            recorder.join()
        try:
            for cleanup in (camera.close, cv2.destroyAllWindows):
                try:
                    cleanup()
                except Exception:
                    pass
        except BaseException:
            normal_shutdown = False
            raise
        finally:
            try:
                robot.close(return_to_zero=normal_shutdown and not faulted)
            finally:
                for sig, handler in previous_signals.items():
                    signal.signal(sig, handler)


if __name__ == "__main__":
    raise SystemExit(main())
