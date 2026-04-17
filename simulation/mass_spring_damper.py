"""
Mass-Spring-Damper System
=========================
A classic second-order linear dynamic system.
ODE: m*x'' + c*x' + k*x = u
"""
from __future__ import annotations

import numpy as np
from simulation.base_system import DynamicSystem


class MassSpringDamper(DynamicSystem):
    """
    Mass-Spring-Damper ODE model.
    State: [position, velocity]
    """

    def __init__(self, mass: float = 1.0, damping: float = 0.5, spring_k: float = 2.0) -> None:
        super().__init__(mass=mass, damping=damping, spring_k=spring_k)

    def initial_state(self) -> np.ndarray:
        return np.array([0.0, 0.0])  # [pos, vel]

    def step(self, state: np.ndarray, u: float, t: float, dt: float) -> np.ndarray:
        """
        Integrate using 4th order Runge-Kutta (RK4) for better stability than Euler.
        """
        m = self._params["mass"]
        c = self._params["damping"]
        k = self._params["spring_k"]

        def f(s, _u):
            pos, vel = s
            accel = (_u - c * vel - k * pos) / m
            return np.array([vel, accel])

        # RK4 Integration
        k1 = f(state, u)
        k2 = f(state + 0.5 * dt * k1, u)
        k3 = f(state + 0.5 * dt * k2, u)
        k4 = f(state + dt * k3, u)

        return state + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)

    def output(self, state: np.ndarray) -> float:
        return float(state[0])  # Position is the measured output

    def reset(self) -> None:
        pass

    @property
    def state_names(self) -> list[str]:
        return ["position", "velocity"]
