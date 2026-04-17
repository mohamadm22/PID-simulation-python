"""
Auto-Tuner
==========
Optimization-based PID auto-tuning using SciPy's Nelder-Mead minimizer.

Objective: minimize ITAE (Integral of Time-weighted Absolute Error)
over a simulated step-response trajectory.

This module is deliberately decoupled from the UI — it runs a headless
simulation internally and returns the optimal {Kp, Ki, Kd} dictionary.
"""
from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import TYPE_CHECKING, Callable, Optional

import numpy as np
from scipy.optimize import minimize

if TYPE_CHECKING:
    from simulation.engine import SimulationEngine

logger = logging.getLogger(__name__)


@dataclass
class TuningResult:
    """Result returned by any auto-tuner."""
    params: dict[str, float]
    itae: float
    success: bool
    message: str
    n_iterations: int


class OptimizationTuner:
    """
    Optimization-based PID tuner using Nelder-Mead.

    The tuner clones the simulation engine (headless, no GUI), runs a full
    step-response simulation for each candidate (Kp, Ki, Kd), computes the
    ITAE cost, and reports the minimizer's best result.

    Parameters
    ----------
    engine_factory : Callable[[], SimulationEngine]
        Zero-argument callable that creates a fresh SimulationEngine.
        This factory pattern ensures the tuner never mutates the live engine.
    duration : float
        Simulation duration in seconds for each evaluation.
    dt : float
        Time step in seconds.
    setpoint : float
        Step setpoint to track.
    param_bounds : dict[str, tuple[float, float]]
        Search bounds for each PID parameter.
    progress_callback : Optional[Callable[[int, float], None]]
        Called on each evaluation with (iteration, current_cost).
    """

    def __init__(
        self,
        engine_factory: "Callable[[], SimulationEngine]",
        duration: float = 10.0,
        dt: float = 0.01,
        setpoint: float = 1.0,
        param_bounds: Optional[dict[str, tuple[float, float]]] = None,
        progress_callback: Optional[Callable[[int, float], None]] = None,
    ) -> None:
        self._engine_factory = engine_factory
        self.duration = duration
        self.dt = dt
        self.setpoint = setpoint
        self.param_bounds = param_bounds or {
            "Kp": (0.01, 200.0),
            "Ki": (0.0,  100.0),
            "Kd": (0.0,   50.0),
        }
        self.progress_callback = progress_callback
        self._iteration = 0

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def tune(self, initial_guess: Optional[dict[str, float]] = None) -> TuningResult:
        """
        Run the optimization.

        Parameters
        ----------
        initial_guess : dict, optional
            Starting (Kp, Ki, Kd). Defaults to (1.0, 0.1, 0.01).

        Returns
        -------
        TuningResult
        """
        x0_map = initial_guess or {"Kp": 1.0, "Ki": 0.1, "Kd": 0.01}
        keys = list(self.param_bounds.keys())
        x0 = np.array([x0_map.get(k, 1.0) for k in keys])
        bounds = [self.param_bounds[k] for k in keys]

        self._iteration = 0
        logger.info("Auto-tuning started with x0=%s", dict(zip(keys, x0)))

        result = minimize(
            fun=self._objective,
            x0=x0,
            method="Nelder-Mead",
            options={
                "maxiter": 500,
                "xatol": 1e-4,
                "fatol": 1e-4,
                "disp": False,
            },
        )

        # Clamp result to bounds
        x_opt = np.clip(result.x, [b[0] for b in bounds], [b[1] for b in bounds])
        params = dict(zip(keys, x_opt.tolist()))

        logger.info(
            "Auto-tuning finished: success=%s, ITAE=%.4f, params=%s",
            result.success, result.fun, params
        )

        return TuningResult(
            params=params,
            itae=float(result.fun),
            success=result.success,
            message=result.message,
            n_iterations=self._iteration,
        )

    # ------------------------------------------------------------------
    # Objective function
    # ------------------------------------------------------------------

    def _objective(self, x: np.ndarray) -> float:
        """ITAE cost function for a given PID parameter vector."""
        keys = list(self.param_bounds.keys())
        params = dict(zip(keys, x.tolist()))

        # Hard-constraint: penalize out-of-bounds values
        for k, (lo, hi) in self.param_bounds.items():
            if not (lo <= params[k] <= hi):
                return 1e9

        engine = self._engine_factory()
        engine.primary_controller.reset()
        engine.primary_controller.set_params(**params)
        engine.system_template.reset()

        times = np.arange(0, self.duration, self.dt)
        itae = 0.0

        state = engine.system_template.initial_state()
        for t in times:
            y = engine.system_template.output(state)
            error = self.setpoint - y
            u = engine.primary_controller.compute(error, self.dt)
            state = engine.system_template.step(state, u, t, self.dt)
            itae += t * abs(error) * self.dt   # ITAE integral

        self._iteration += 1

        if self.progress_callback:
            self.progress_callback(self._iteration, itae)

        return itae
