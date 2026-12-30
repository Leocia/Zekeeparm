from dataclasses import dataclass, field
from typing import List, Optional

from omegaconf import MISSING, OmegaConf


@dataclass
class Hdf5Cfg:
    dataset_dir: Optional[str] = None
    """Directory to save the dataset."""

    task_name: Optional[str] = None
    """Task name."""

    start_episode: Optional[int] = None


@dataclass
class RoboticArmCfg:
    """Configuration for robotic arm."""

    collection_type: Optional[str] = None
    """Collection type: zekeep_master_slave, zekeep_ros, one_master, two_master, one_master_slave, two_master_slave."""

    # Zekeeparm pure-SDK / ROS fields
    teleop_config: Optional[str] = None
    joystick_device: str = "/dev/input/js0"
    joystick_config: Optional[str] = None
    hardware_config: Optional[str] = None
    hw_yaml: Optional[str] = None
    arm_namespace: str = "zekeep"

    # Upstream IMETA-Y1 ROS topic fields
    master_arm_right_topic: Optional[str] = None
    puppet_arm_right_topic: Optional[str] = None
    enable_left_arm: bool = False
    master_arm_left_topic: Optional[str] = None
    puppet_arm_left_topic: Optional[str] = None
    use_joint_velocity: bool = False
    use_joint_effort: bool = False


@dataclass
class CameraCfg:
    """Configuration for camera."""

    camera_names: List[str] = field(default_factory=list)
    """Camera names in saved HDF5 data."""

    # Zekeeparm record.yaml dual-camera config
    record_config: Optional[str] = None

    # Upstream IMETA-Y1 ROS topic fields
    img_right_topic: Optional[str] = None
    img_left_topic: Optional[str] = None
    img_high_topic: Optional[str] = None
    img_low_topic: Optional[str] = None
    depth_right_topic: Optional[str] = None
    depth_left_topic: Optional[str] = None
    depth_high_topic: Optional[str] = None
    depth_low_topic: Optional[str] = None


@dataclass
class DataCollectionCfg:
    """Configuration for robotic arm data collection."""

    task_description: str = MISSING
    num_episodes: int = 1
    save_rate: int = 10
    skip_static_data: bool = True

    hdf5_cfg: Hdf5Cfg = field(default_factory=Hdf5Cfg)
    robotic_arm_cfg: RoboticArmCfg = field(default_factory=RoboticArmCfg)
    camera_cfg: CameraCfg = field(default_factory=CameraCfg)


def build_config(cli_args: Optional[List[str]] = None) -> DataCollectionCfg:
    """Parse configuration from command line arguments and YAML file."""
    base_cfg = OmegaConf.structured(DataCollectionCfg)
    cli_cfg = OmegaConf.from_cli(cli_args) if cli_args is not None else OmegaConf.from_cli()
    if "config_file" not in cli_cfg:
        raise ValueError("arg config_file=your_path must be provided.")

    yaml_cfg = OmegaConf.load(cli_cfg["config_file"])
    base_cfg = OmegaConf.merge(base_cfg, yaml_cfg)
    del cli_cfg["config_file"]
    return OmegaConf.merge(base_cfg, cli_cfg)
