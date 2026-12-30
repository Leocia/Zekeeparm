import os

import numpy as np
from openpi_client import action_chunk_broker
import pytest

from openpi.policies import policy_config
from openpi.policies import zekeep_policy
from openpi.training import config


def _example():
    return {
        "state": np.arange(7, dtype=np.float32),
        "images": {
            "cam_high": np.zeros((3, 32, 48), dtype=np.uint8),
            "cam_right_wrist": np.ones((3, 32, 48), dtype=np.float32),
        },
        "prompt": "pick up the block",
    }


def test_single_arm_transforms():
    sample = _example()
    inputs = zekeep_policy.ZekeepInputs()(sample)
    assert np.array_equal(inputs["state"], sample["state"])
    assert inputs["image"]["right_wrist_0_rgb"].shape == (32, 48, 3)
    assert np.all(inputs["image"]["right_wrist_0_rgb"] == 255)
    assert not inputs["image_mask"]["left_wrist_0_rgb"]
    assert not inputs["image"]["left_wrist_0_rgb"].any()
    actions = np.arange(50 * 32).reshape(50, 32)
    result = zekeep_policy.ZekeepOutputs()({"actions": actions})
    assert np.array_equal(result["actions"], actions[:, :7])


@pytest.fixture(scope="module")
def trained_policy():
    checkpoint = os.getenv("ZEKEEP_CHECKPOINT")
    if not checkpoint:
        pytest.skip("Set ZEKEEP_CHECKPOINT to a local pi05_base_full_zekeep checkpoint.")
    return policy_config.create_trained_policy(config.get_config("pi05_base_full_zekeep"), checkpoint)


@pytest.mark.manual
def test_infer(trained_policy):
    result = trained_policy.infer(_example())
    assert result["actions"].shape == (config.get_config("pi05_base_full_zekeep").model.action_horizon, 7)


@pytest.mark.manual
def test_broker(trained_policy):
    horizon = config.get_config("pi05_base_full_zekeep").model.action_horizon
    broker = action_chunk_broker.ActionChunkBroker(trained_policy, action_horizon=horizon // 2)
    for _ in range(horizon):
        assert broker.infer(_example())["actions"].shape == (7,)
