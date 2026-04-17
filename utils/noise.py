"""
Noise and Disturbance Generators
================================
Utilities for adding realism to simulations.
"""
from __future__ import annotations

import numpy as np


class NoiseGenerator:
    """
    Generates stochastic noise or deterministic disturbances.
    """

    def __init__(self, seed: int = 42) -> None:
        self.rng = np.random.default_rng(seed)

    def gaussian(self, mean: float = 0.0, std: float = 0.01) -> float:
        """Additive Gaussian white noise."""
        return float(self.rng.normal(mean, std))

    def uniform(self, low: float = -0.01, high: float = 0.01) -> float:
        """Additive uniform noise."""
        return float(self.rng.uniform(low, high))

    def step_disturbance(self, t: float, start_t: float, magnitude: float) -> float:
        """A jump in disturbance force at a specific time."""
        return magnitude if t >= start_t else 0.0


class DisturbanceConfig:
    """Config object for easy injection into the engine."""
    def __init__(self, noise_std: float = 0.0, step_t: float = float('inf'), step_mag: float = 0.0) -> None:
        self.noise_std = noise_std
        self.step_t = step_t
        self.step_mag = step_mag
