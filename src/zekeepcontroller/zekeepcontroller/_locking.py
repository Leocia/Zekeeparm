"""Shared command-lock decorator for HardwareManager and its mixins."""
from __future__ import annotations

import functools


def _locked(method):
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        with self._cmd_lock:
            return method(self, *args, **kwargs)

    return wrapper
