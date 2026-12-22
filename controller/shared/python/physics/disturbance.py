"""Slowly varying random disturbance force and torque on the satellite."""

from __future__ import annotations

import math

import numpy as np

from controller.shared.python.utils.seeding import make_rng

# Drag, solar pressure and similar effects change over minutes, not milliseconds.
# Independent noise at every 1 ms physics step would average out to nothing.
CORRELATION_TIME_S = 60.0


class RandomDisturbance:
    """First-order Gauss-Markov force (LVLH) and torque (body), per axis."""

    def __init__(self, force_std: float, torque_std: float, seed: int | None):
        self._std = np.array([force_std] * 3 + [torque_std] * 3, dtype=float)
        self._rng = make_rng(seed, "disturbance")
        self._value = self._std * self._rng.standard_normal(6)

    def sample(self) -> tuple[np.ndarray, np.ndarray]:
        """Return the current force [N] and torque [N·m]."""
        return self._value[:3], self._value[3:]

    def advance(self, dt: float) -> None:
        """Move the disturbance forward by dt seconds."""
        keep = math.exp(-dt / CORRELATION_TIME_S)
        spread = math.sqrt(1.0 - keep * keep)
        self._value = (
            keep * self._value + spread * self._std * self._rng.standard_normal(6)
        )
