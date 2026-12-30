### Task parameters
import os
from pathlib import Path

WORKSPACE_ROOT = Path(__file__).resolve().parents[2]
DATA_DIR = os.environ.get("ALOHA_DATA_DIR", str(WORKSPACE_ROOT / "data" / "aloha_act"))

TASK_CONFIGS = {
    # Zekeeparm single arm (6 joints + 1 gripper = 7D, raw motor radians)
    "zekeep_pick_place": {
        "dataset_dir": os.path.join(DATA_DIR, "zekeep_pick_place"),
        "num_episodes": 0,  # 0 = auto-detect episode_*.hdf5 count in dataset_dir
        "camera_names": ["cam_right_wrist", "cam_high"],
        "state_dim": 7,
    },
}
