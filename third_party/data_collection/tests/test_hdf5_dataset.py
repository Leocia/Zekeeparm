"""Run: cd third_party/data_collection && PYTHONPATH=. python tests/test_hdf5_dataset.py"""

import os
import tempfile
from types import SimpleNamespace as NS

import h5py
import numpy as np

from dataset.hdf5_dataset import H5Dataset
from scripts.replay_data import load_actions_hdf5


def _cfg(root):
    return NS(
        hdf5_cfg=NS(dataset_dir=root, task_name="t", start_episode=None),
        camera_cfg=NS(camera_names=["c"]),
        robotic_arm_cfg=NS(use_joint_velocity=False),
        task_description="x",
    )


def test_never_overwrites_existing_episode():
    ts = [NS(observation={"state": np.zeros(7, np.float32), "cameras": {"c": b"\xff"}})] * 2
    with tempfile.TemporaryDirectory() as root:
        task = os.path.join(root, "t")
        os.makedirs(task)
        for i in (0, 2):
            with open(os.path.join(task, f"episode_{i}.hdf5"), "w") as f:
                f.write("PRECIOUS")

        ds = H5Dataset(_cfg(root))
        paths = [ds.save_to_hdf5(ts, [np.zeros(7)]) for _ in range(2)]

        assert [os.path.basename(p) for p in paths] == ["episode_1.hdf5", "episode_3.hdf5"], paths
        with open(os.path.join(task, "episode_2.hdf5")) as f:
            assert f.read() == "PRECIOUS"
        with h5py.File(paths[1], "r") as f:
            assert f["action"].shape == (1, 7)
        assert sorted(os.listdir(task)) == [f"episode_{i}.hdf5" for i in range(4)], os.listdir(task)


def test_single_arm_only():
    with tempfile.TemporaryDirectory() as root:
        ds = H5Dataset(_cfg(root))
        ts = [NS(observation={"state": np.zeros(7), "cameras": {"c": b"\xff"}})]
        for invalid in [np.zeros(14), np.full(7, np.nan)]:
            try:
                ds.save_to_hdf5(ts, [invalid])
            except ValueError:
                assert not os.listdir(ds.dataset_dir)
            else:
                raise AssertionError("Invalid action was saved")
        with h5py.File(os.path.join(ds.dataset_dir, "episode_0.hdf5"), "w") as f:
            f.create_dataset("action", data=np.zeros((2, 14)))
        try:
            load_actions_hdf5(ds.dataset_dir, 0)
        except ValueError:
            return
        raise AssertionError("Replay accepted a dual-arm episode")


if __name__ == "__main__":
    test_never_overwrites_existing_episode()
    test_single_arm_only()
    print("ok")
