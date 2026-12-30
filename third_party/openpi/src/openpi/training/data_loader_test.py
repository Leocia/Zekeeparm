import dataclasses

import jax
import numpy as np

from openpi.models import pi0_config
from openpi.models import tokenizer
from openpi.training import config as _config
from openpi.training import data_loader as _data_loader


def test_torch_data_loader():
    config = pi0_config.Pi0Config(action_dim=24, action_horizon=50, max_token_len=48)
    dataset = _data_loader.FakeDataset(config, 16)

    loader = _data_loader.TorchDataLoader(
        dataset,
        local_batch_size=4,
        num_batches=2,
    )
    batches = list(loader)

    assert len(batches) == 2
    for batch in batches:
        assert all(x.shape[0] == 4 for x in jax.tree.leaves(batch))


def test_torch_data_loader_infinite():
    config = pi0_config.Pi0Config(action_dim=24, action_horizon=50, max_token_len=48)
    dataset = _data_loader.FakeDataset(config, 4)

    loader = _data_loader.TorchDataLoader(dataset, local_batch_size=4)
    data_iter = iter(loader)

    for _ in range(10):
        _ = next(data_iter)


def test_torch_data_loader_parallel():
    config = pi0_config.Pi0Config(action_dim=24, action_horizon=50, max_token_len=48)
    dataset = _data_loader.FakeDataset(config, 10)

    loader = _data_loader.TorchDataLoader(dataset, local_batch_size=4, num_batches=2, num_workers=2)
    batches = list(loader)

    assert len(batches) == 2

    for batch in batches:
        assert all(x.shape[0] == 4 for x in jax.tree.leaves(batch))


def test_with_fake_dataset():
    config = _config.TrainConfig(name="test", batch_size=2, num_workers=0)

    loader = _data_loader.create_data_loader(config, skip_norm_stats=True, num_batches=2)
    batches = list(loader)

    assert len(batches) == 2

    for batch in batches:
        assert all(x.shape[0] == config.batch_size for x in jax.tree.leaves(batch))

    for _, actions in batches:
        assert actions.shape == (config.batch_size, config.model.action_horizon, config.model.action_dim)


def test_with_zekeep_dataset(monkeypatch, tmp_path):
    config = _config.get_config("pi05_base_full_zekeep")
    config = dataclasses.replace(config, batch_size=2, num_workers=0, assets_base_dir=str(tmp_path))
    sample = {
        "observation.images.cam_high": np.zeros((3, 32, 48), dtype=np.uint8),
        "observation.images.cam_right_wrist": np.ones((3, 32, 48), dtype=np.uint8),
        "observation.state": np.arange(7, dtype=np.float32),
        "action": np.ones((config.model.action_horizon, 7), dtype=np.float32),
        "prompt": "pick up the block",
    }
    monkeypatch.setattr(_data_loader, "create_torch_dataset", lambda *args: [sample] * 4)

    class TestTokenizer:
        def __init__(self, max_len):
            self.max_len = max_len

        def tokenize(self, prompt, state):
            return np.zeros(self.max_len, dtype=np.int32), np.ones(self.max_len, dtype=bool)

    monkeypatch.setattr(tokenizer, "PaligemmaTokenizer", TestTokenizer)

    loader = _data_loader.create_data_loader(
        config,
        skip_norm_stats=True,
        num_batches=2,
        shuffle=True,
    )
    # Make sure that we can get the data config.
    assert loader.data_config().repo_id == config.data.repo_id

    batches = list(loader)

    assert len(batches) == 2

    for _, actions in batches:
        assert actions.shape == (config.batch_size, config.model.action_horizon, config.model.action_dim)
        assert np.all(np.asarray(actions[..., :7]) == 1)
        assert np.all(np.asarray(actions[..., 7:]) == 0)
    observation, _ = batches[0]
    assert not np.any(observation.image_masks["left_wrist_0_rgb"])
    assert np.all(observation.image_masks["right_wrist_0_rgb"])
