import argparse
import os

import cv2
import h5py
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_hdf5(dataset_dir, dataset_name):
    """Load episode data from hdf5 file."""
    dataset_path = os.path.join(dataset_dir, dataset_name + ".hdf5")
    if not os.path.isfile(dataset_path):
        raise FileNotFoundError(f"Dataset file {dataset_path} not found.")

    with h5py.File(dataset_path, "r") as root:
        joint_position = root["/observation/state"][()]
        image_dict = {}
        images_grp = root["/observation/images/"]
        for cam_name in images_grp.keys():
            img_bytes_seq = images_grp[cam_name][()]
            frames = []
            for frame_bytes in img_bytes_seq:
                buf = np.frombuffer(frame_bytes, dtype=np.uint8)
                img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
                if img is None:
                    raise ValueError(f"Failed to decode frame from camera '{cam_name}'.")
                frames.append(img)
            image_dict[cam_name] = frames
        action = root["/action"][()]
        if joint_position.ndim != 2 or joint_position.shape[1] != 7 or action.shape != joint_position.shape:
            raise ValueError("Expected matching [T, 7] states and actions.")

    return joint_position, image_dict, action


def visualize_joints(obs_list, command_list, plot_path):
    obs = np.array(obs_list)
    command = np.array(command_list)
    _, len_dim = obs.shape
    _, axs = plt.subplots(len_dim, 1, figsize=(max(8, len_dim), 2 * len_dim))
    if len_dim == 1:
        axs = [axs]

    for idx in range(len_dim):
        ax = axs[idx]
        ax.plot(obs[:, idx], label="observation")
        ax.plot(command[:, idx], label="command")
        ax.set_title(f"Joint {idx + 1}")
        ax.legend()

    plt.tight_layout()
    plt.savefig(plot_path)
    print(f"Saved joints plot to: {plot_path}")
    plt.close()


def visualize_single_data(joint_list, label, plot_path):
    joint_data = np.array(joint_list)
    _, len_dim = joint_data.shape
    _, axs = plt.subplots(len_dim, 1, figsize=(max(8, len_dim), 2 * len_dim))
    if len_dim == 1:
        axs = [axs]

    for idx in range(len_dim):
        ax = axs[idx]
        ax.plot(joint_data[:, idx], label=label)
        ax.set_title(f"Joint {idx + 1}")
        ax.legend()

    plt.tight_layout()
    plt.savefig(plot_path)
    print(f"Saved {label} data plot to: {plot_path}")
    plt.close()


def save_video(image_dict: dict, video_fps: int, video_path: str):
    """Concatenate cameras (auto-matching heights) and save BGR frames to mp4."""
    cam_names = list(image_dict.keys())
    num_frames = min(len(image_dict[c]) for c in cam_names)
    target_h = min(image_dict[c][0].shape[0] for c in cam_names)

    stitched_frames = []
    for t in range(num_frames):
        row = []
        for cam_name in cam_names:
            frame = image_dict[cam_name][t]
            h, w = frame.shape[:2]
            if h != target_h:
                new_w = max(1, int(round(w * target_h / h)))
                frame = cv2.resize(frame, (new_w, target_h), interpolation=cv2.INTER_LINEAR)
            row.append(frame)
        stitched_frames.append(np.concatenate(row, axis=1))

    h, w = stitched_frames[0].shape[:2]
    out = cv2.VideoWriter(video_path, cv2.VideoWriter_fourcc(*"mp4v"), video_fps, (w, h))
    if not out.isOpened():
        raise RuntimeError(f"cv2.VideoWriter failed to open: {video_path}")

    print(f"Start to save video, fps:{video_fps}, frames:{num_frames}")
    for frame in stitched_frames:
        out.write(frame)
    out.release()
    print(f"Success save video to: {video_path}.")


def main(args):
    dataset_dir = os.path.abspath(args["dataset_dir"])
    episode_idx = args["episode_idx"]
    dataset_name = f"episode_{episode_idx}"

    joint_position, image_dict, action = load_hdf5(dataset_dir, dataset_name)
    save_video(image_dict, args["fps"], video_path=os.path.join(dataset_dir, dataset_name + "_video.mp4"))
    visualize_joints(
        joint_position, action, plot_path=os.path.join(dataset_dir, dataset_name + "_state_and_action.png")
    )
    visualize_single_data(
        action - joint_position,
        "state_and_action_error",
        plot_path=os.path.join(dataset_dir, dataset_name + "_state_and_action_error.png"),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Visualize episodes from a given HDF5 dataset directory.")
    parser.add_argument("--dataset_dir", type=str, help="Path to the dataset directory.", required=True)
    parser.add_argument("--episode_idx", type=int, help="Episode index to visualize.", required=True)
    parser.add_argument("--fps", type=int, default=10, help="Output video FPS (match capture rate).")
    main(vars(parser.parse_args()))
