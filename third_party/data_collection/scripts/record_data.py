"""Collect Zekeeparm demonstrations using a YAML profile and optional overrides."""

from omegaconf import OmegaConf

from utils.data_collection import DataCollection
from utils.data_collection_cfg import build_config


def main():
    cfg = build_config()
    print("cfg:\n", OmegaConf.to_yaml(cfg))
    DataCollection(cfg).run()


if __name__ == "__main__":
    main()
