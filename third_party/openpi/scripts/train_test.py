import dataclasses
import os
import pathlib

os.environ["JAX_PLATFORMS"] = "cpu"

from openpi.models import pi0_config
from openpi.training import config as _config

from . import train


def test_train(tmp_path: pathlib.Path):
    config = _config.TrainConfig(
        name="test",
        model=pi0_config.Pi0Config(paligemma_variant="dummy", action_expert_variant="dummy"),
        wandb_enabled=False,
        num_workers=0,
        batch_size=2,
        checkpoint_base_dir=str(tmp_path / "checkpoint"),
        exp_name="test",
        overwrite=False,
        resume=False,
        num_train_steps=2,
        log_interval=1,
    )
    train.main(config)

    # test resuming
    config = dataclasses.replace(config, resume=True, num_train_steps=4)
    train.main(config)
