import sys
from pathlib import Path
import threading
import time
from typing import Union

import cv2
import numpy as np

FILE_DIR = Path(__file__).resolve().parent
if str(FILE_DIR) not in sys.path:
    sys.path.insert(0, str(FILE_DIR))

# Camera & robot defaults (kept for IMETA-Y1 v4l2/orbbec compatibility as well as Zekeeparm).
Orbbec_CAMERA_SERIALS = {
    "cam_high": "CH8R554001M",
    "cam_left_wrist": "CH8G65200Z9",
    "cam_right_wrist": "CH8G65200Y4",
}

V4l2_CAMERA_DEV = {
    "cam_high": "/dev/cam_high",
    "cam_left_wrist": "/dev/cam_left_wrist",
    "cam_right_wrist": "/dev/cam_right_wrist",
}

ZEKEEP_CAMERA_MAP = {
    "cam_high": "global",
    "cam_right_wrist": "wrist",
}

ARM_CAN_DEV = {
    "left_arm": "can0",
    "right_arm": "can1",
}


class RealRobotEnv:
    def __init__(
        self,
        single_arm: bool = True,
        cam_names: list[str] | None = None,
        visual: bool = False,
        camera_type: str = "zekeep",
        visual_fps: float = 30.0,
        robot_type: str = "zekeep",
        record_config: str | None = None,
        hw_yaml: str | None = None,
        hardware_limits_yaml: str | None = None,
    ):
        self.single_arm = single_arm
        self.camera_names = list(cam_names or ["cam_high", "cam_right_wrist"])
        self.camera_type = camera_type
        self.robot_type = robot_type
        self.visual = visual
        self.visual_fps = visual_fps
        self.record_config = record_config
        self._visualizer_running = False
        self._visualizer_thread = None
        self._visualizer_step = 0
        self._rr = None

        if self.robot_type == "zekeep":
            if not self.single_arm:
                raise ValueError("Zekeeparm currently supports single-arm 7-DOF mode (--single_arm)")
            from robot.zekeeparm import ZekeepController

            self.controllers = {
                "arm": {
                    "right_arm": ZekeepController(
                        "right_arm",
                        hw_yaml=hw_yaml,
                        hardware_limits_yaml=hardware_limits_yaml,
                    )
                }
            }
        elif self.robot_type == "imeta_y1":
            from robot.imeta_y1 import Y1Controller

            arm_names = ["right_arm"] if self.single_arm else ["left_arm", "right_arm"]
            self.controllers = {
                "arm": {arm_name: Y1Controller(arm_name) for arm_name in arm_names}
            }
        else:
            raise ValueError(f"Unsupported robot_type: {self.robot_type}")

        if self.camera_type == "zekeep":
            from camera.zekeep_camera import ZekeepCamera

            self.camera_devices = ZEKEEP_CAMERA_MAP
            self.cameras = {
                "images": {
                    cam_name: ZekeepCamera(cam_name, record_yaml=self.record_config, visual=False)
                    for cam_name in self.camera_names
                }
            }
        elif self.camera_type == "orbbec":
            from camera.orbbec_camera import OrbbecCamera

            self.camera_devices = Orbbec_CAMERA_SERIALS
            self.cameras = {
                "images": {cam_name: OrbbecCamera(cam_name, visual=False) for cam_name in self.camera_names}
            }
        elif self.camera_type == "v4l2":
            from camera.v4l2_camera import V4l2Camera

            self.camera_devices = V4l2_CAMERA_DEV
            self.cameras = {
                "images": {cam_name: V4l2Camera(cam_name, visual=False) for cam_name in self.camera_names}
            }
        else:
            raise ValueError(f"Unsupported camera_type: {self.camera_type}")

    def _compose_display_image(self, frames: dict[str, np.ndarray]):
        display_order = ["cam_left_wrist", "cam_high", "cam_right_wrist"]
        ordered_frames = []

        for cam_name in display_order:
            if cam_name in self.camera_names and cam_name in frames:
                ordered_frames.append(frames[cam_name])

        for cam_name in self.camera_names:
            if cam_name not in display_order and cam_name in frames:
                ordered_frames.append(frames[cam_name])

        if not ordered_frames:
            return None

        target_height = min(frame.shape[0] for frame in ordered_frames)
        resized_frames = []
        for frame in ordered_frames:
            height, width = frame.shape[:2]
            if height != target_height:
                target_width = max(1, int(round(width * target_height / height)))
                frame = cv2.resize(frame, (target_width, target_height), interpolation=cv2.INTER_LINEAR)
            resized_frames.append(frame)

        return np.concatenate(resized_frames, axis=1)

    def set_up(self, teleop: bool = False):
        for arm_name, controller in self.controllers["arm"].items():
            if self.robot_type == "zekeep":
                controller.set_up(enable_arm=True, teleop=teleop)
            else:
                controller.set_up(ARM_CAN_DEV[arm_name], teleop=teleop)

        for cam_name, camera in self.cameras["images"].items():
            if cam_name not in self.camera_devices:
                raise RuntimeError(f"No device config found for camera {cam_name}!")
            camera.set_up(self.camera_devices[cam_name])

        if self.visual:
            self.start_visualizer()
        print("set up success!")

    def start_visualizer(self):
        if self._visualizer_running:
            return
        import rerun as rr

        self._rr = rr
        rr.init("openpi_real_robot_inference", spawn=True)
        self._visualizer_running = True
        self._visualizer_thread = threading.Thread(
            target=self._visualizer_loop,
            name="real_robot_visualizer",
            daemon=True,
        )
        self._visualizer_thread.start()
        print(f"rerun visualizer started at {self.visual_fps:.1f} FPS")

    def _visualizer_loop(self):
        rr = self._rr
        sleep_time = 1.0 / self.visual_fps if self.visual_fps > 0 else 0.0
        while self._visualizer_running:
            try:
                frame_bundle = {}
                for cam_name in self.camera_names:
                    image = self.cameras["images"][cam_name].get_image(timeout=0.0)
                    if image is not None:
                        frame_bundle[cam_name] = image

                if frame_bundle and rr is not None:
                    rr.set_time("frame", sequence=self._visualizer_step)
                    for cam_name, image in frame_bundle.items():
                        rr.log(f"camera/{cam_name}", rr.Image(image))

                    display_image = self._compose_display_image(frame_bundle)
                    if display_image is not None:
                        rr.log("camera/stitched", rr.Image(display_image))

                    self._visualizer_step += 1

                if sleep_time > 0:
                    time.sleep(sleep_time)
            except KeyboardInterrupt:
                self._visualizer_running = False
                break
            except Exception as exc:
                self._visualizer_running = False
                print(f"visualizer stopped: {exc}")
                break

    def get_observation(self):
        observation = {}

        if "arm" in self.controllers:
            arm_controller = self.controllers["arm"]
            if len(arm_controller) == 1:
                right_arm_state = arm_controller["right_arm"].get_state()
                observation["state"] = np.concatenate(
                    [right_arm_state["joint_position"], [right_arm_state["gripper"]]]
                )
            elif len(arm_controller) == 2:
                left_arm_state = arm_controller["left_arm"].get_state()
                right_arm_state = arm_controller["right_arm"].get_state()
                left_joint_and_gripper = np.concatenate(
                    [left_arm_state["joint_position"], [left_arm_state["gripper"]]]
                )
                right_joint_and_gripper = np.concatenate(
                    [right_arm_state["joint_position"], [right_arm_state["gripper"]]]
                )
                observation["state"] = np.concatenate([left_joint_and_gripper, right_joint_and_gripper])
            else:
                raise RuntimeError(f"arm controller size is {len(arm_controller)}")
        else:
            raise RuntimeError("No arm controller found!")

        camera_images = self.cameras["images"]
        images = {}
        for cam_name in self.camera_names:
            if cam_name not in camera_images:
                raise RuntimeError(f"Camera {cam_name} not found!")

            image_start = time.time()
            image = camera_images[cam_name].get_image(timeout=0.0)
            if image is None:
                image = camera_images[cam_name].get_image()
            if image is None:
                print(
                    f"not receive {cam_name} image data "
                    f"after {(time.time() - image_start) * 1000:.1f} ms"
                )
                return None

            images[cam_name] = np.transpose(image, (2, 0, 1))

        observation["images"] = images
        return observation

    def step(self, action: Union[list, np.ndarray]):
        if self.single_arm:
            assert len(action) >= 7
            right_arm_controller = self.controllers["arm"]["right_arm"]
            right_arm_controller.set_joint_position(action[0:6])
            right_arm_controller.set_gripper(action[6])
        else:
            assert len(action) >= 14
            left_arm_controller = self.controllers["arm"]["left_arm"]
            left_arm_controller.set_joint_position(action[0:6])
            left_arm_controller.set_gripper(action[6])

            right_arm_controller = self.controllers["arm"]["right_arm"]
            right_arm_controller.set_joint_position(action[7:13])
            right_arm_controller.set_gripper(action[13])

    def stop(self):
        self._visualizer_running = False
        if self._visualizer_thread is not None:
            try:
                self._visualizer_thread.join(timeout=1.0)
            except BaseException:
                pass
            self._visualizer_thread = None

        for camera in self.cameras["images"].values():
            try:
                camera.stop()
            except BaseException:
                pass

        for controller in self.controllers.get("arm", {}).values():
            if hasattr(controller, "stop"):
                try:
                    controller.stop()
                except BaseException:
                    pass


if __name__ == "__main__":
    env = RealRobotEnv(
        single_arm=True,
        cam_names=["cam_high", "cam_right_wrist"],
        camera_type="zekeep",
        robot_type="zekeep",
        visual=False,
    )
    env.set_up()
    try:
        while True:
            obs = env.get_observation()
            if obs is not None:
                print("state (rad):", np.round(obs["state"], 4))
            time.sleep(1.0 / 10)
    except KeyboardInterrupt:
        pass
    finally:
        env.stop()
