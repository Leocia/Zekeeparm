"""Save collected demonstrations to Zekeeparm HDF5 format (`episode_0.hdf5`, ...)."""

import os
import time

import h5py
import numpy as np

from utils.data_collection_cfg import DataCollectionCfg


class H5Dataset:
    def __init__(self, cfg: DataCollectionCfg) -> None:
        self.cfg = cfg
        self.hdf5_cfg = cfg.hdf5_cfg

        dataset_dir = os.path.abspath(self.hdf5_cfg.dataset_dir)
        self.dataset_dir = os.path.join(dataset_dir, self.hdf5_cfg.task_name)

        if self.hdf5_cfg.start_episode is None:
            self.episode_idx = self.get_auto_index()
        else:
            self.episode_idx = self.get_auto_index(self.hdf5_cfg.start_episode)
        print("HDF5: start episode index is ", self.episode_idx)

    def get_auto_index(self, start_episode=0, dataset_name_prefix="", data_suffix="hdf5"):
        max_idx = 10000
        if not os.path.isdir(self.dataset_dir):
            os.makedirs(self.dataset_dir, exist_ok=True)
        for i in range(int(start_episode), max_idx + 1):
            if not os.path.isfile(os.path.join(self.dataset_dir, f"{dataset_name_prefix}episode_{i}.{data_suffix}")):
                return i
        raise RuntimeError(f"Error getting auto index, or more than {max_idx} episodes")

    def save_to_hdf5(self, timesteps, actions):
        ts_copy = list(timesteps)
        action_copy = list(actions)

        len_episode = len(action_copy)
        if len_episode == 0:
            print("H5 not save, this episode data is empty!")
            return None

        print(f"episode length: {len_episode}. Start save to hdf5 format file!")
        states = []
        velocities = []
        act_list = []
        cam_buffers = {cam_name: [] for cam_name in self.cfg.camera_cfg.camera_names}

        for action, ts in zip(action_copy, ts_copy):
            states.append(ts.observation["state"])
            if self.cfg.robotic_arm_cfg.use_joint_velocity and "velocity" in ts.observation:
                velocities.append(ts.observation["velocity"])
            act_list.append(action)
            for cam_name in self.cfg.camera_cfg.camera_names:
                cam_buffers[cam_name].append(np.frombuffer(ts.observation["cameras"][cam_name], dtype=np.uint8))

        states = np.asarray(states, dtype=np.float32)
        act_list = np.asarray(act_list, dtype=np.float32)
        if states.shape != (len_episode, 7) or act_list.shape != states.shape:
            raise ValueError("Expected matching [T, 7] states and actions.")
        if not np.isfinite(states).all() or not np.isfinite(act_list).all():
            raise ValueError("States and actions must contain finite motor positions.")

        start_time = time.time()
        vlen_dtype = h5py.vlen_dtype(np.dtype("uint8"))
        # Write to a hidden temp file first so an interrupted save never leaves a half-written episode_N.hdf5.
        os.makedirs(self.dataset_dir, exist_ok=True)
        tmp_path = os.path.join(self.dataset_dir, f".episode_tmp_{os.getpid()}.hdf5")
        with h5py.File(tmp_path, "w") as root:
            root.attrs["sim"] = False
            root.attrs["task"] = str(self.cfg.task_description)
            root.attrs["units"] = "radians"

            obs = root.create_group("observation")
            obs.create_dataset("state", data=states)
            if velocities:
                obs.create_dataset("velocity", data=np.asarray(velocities, dtype=np.float32))

            images = obs.create_group("images")
            for cam_name in self.cfg.camera_cfg.camera_names:
                ds = images.create_dataset(cam_name, (len(cam_buffers[cam_name]),), dtype=vlen_dtype)
                for idx, buf in enumerate(cam_buffers[cam_name]):
                    ds[idx] = buf

            root.create_dataset("action", data=act_list)

        # Re-scan for a free index on every save and claim it with os.link, which fails instead of
        # overwriting if the file already exists (gaps in numbering, or another collector running).
        try:
            while True:
                self.episode_idx = self.get_auto_index(self.episode_idx)
                dataset_path = os.path.join(self.dataset_dir, f"episode_{self.episode_idx}.hdf5")
                try:
                    os.link(tmp_path, dataset_path)
                    break
                except FileExistsError:
                    continue
        finally:
            os.unlink(tmp_path)

        self.episode_idx += 1
        print(f"Save episode to {dataset_path}.")
        print(f"Save time: {time.time() - start_time:.3f} secs.")
        return dataset_path
