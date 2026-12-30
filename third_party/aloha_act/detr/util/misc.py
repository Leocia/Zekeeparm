# Copyright (c) Facebook, Inc. and its affiliates. All Rights Reserved
"""
Misc functions, including distributed helpers.

Mostly copy-paste from torchvision references.
"""
import torch.distributed as dist


def is_main_process():
    """Only rank zero downloads the pretrained backbone."""
    return not dist.is_available() or not dist.is_initialized() or dist.get_rank() == 0
