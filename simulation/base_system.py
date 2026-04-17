"""
Base Dynamic System Interface
=============================
All physical models must inherit from DynamicSystem.
"""
from __future__ import annotations

import abc
from typing import Any


class DynamicSystem(abc.ABC):
    """
    Abstract base class for dynamic systems (ODEs).
    
    A system is defined by its state vector and its derivative function.
    """

    def __init__(self, **params: float) -> None:
        self._params: dict[str, float] = {}
        self.set_params(**params)

    @abc.abstractmethod
    def initial_state(self) -> Any:
        """Return the default starting state vector."""

    @abc.abstractmethod
    def step(self, state: Any, u: float, t: float, dt: float) -> Any:
        """
        Integrate the system one time step forward.
        
        Parameters
        ----------
        state : Any
            Current state vector.
        u : float
            Control input (force/torque).
        t : float
            Current time.
        dt : float
            Time step.
            
        Returns
        -------
        Any
            New state vector.
        """

    @abc.abstractmethod
    def output(self, state: Any) -> float:
        """Extract the controlled variable (the 'y' measurement) from the state."""

    @abc.abstractmethod
    def reset(self) -> None:
        """Reset internal system state if any (e.g. integrators if used)."""

    def set_params(self, **params: float) -> None:
        """Update physical parameters (mass, damping, etc.)."""
        self._params.update(params)

    def get_params(self) -> dict[str, float]:
        """Return current physical parameters."""
        return dict(self._params)

    @property
    @abc.abstractmethod
    def state_names(self) -> list[str]:
        """Names of variables in the state vector (for logging)."""
