"""Independent random streams derived from one configured seed."""

from __future__ import annotations

import zlib

import numpy as np


def make_rng(seed: int | None, stream: str) -> np.random.Generator:
    """Return a generator for `stream`, so different effects never share draws."""
    if seed is None:
        return np.random.default_rng()
    return np.random.default_rng([seed, zlib.crc32(stream.encode())])
