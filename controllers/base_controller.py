"""
Base Controller Interface
=========================
All controllers must inherit from BaseController and implement compute().
This enables the Strategy Pattern: swap any controller at runtime.
"""
from __future__ import annotations

import abc
from dataclasses import dataclass, field
from typing import Any


@dataclass
class ControllerState:
    """Snapshot of a controller's internal state at any point in time."""
    integral: float = 0.0
    prev_error: float = 0.0
    prev_output: float = 0.0
    extras: dict = field(default_factory=dict)


class BaseController(abc.ABC):
    """
    Abstract base class for all control algorithms.

    Strategy Pattern contract — every concrete controller must:
      1. Accept its tunable parameters via set_params().
      2. Produce a control signal via compute(error, dt).
      3. Allow full state reset via reset().

    This design allows the SimulationEngine to remain completely
    decoupled from any specific control algorithm.
    """

    # Subclasses declare which parameters they expose (for GUI / auto-tuner).
    PARAM_NAMES: list[str] = []

    def __init__(self, **params: float) -> None:
        self._params: dict[str, float] = {}
        self.set_params(**params)

    # ------------------------------------------------------------------
    # Core Contract
    # ------------------------------------------------------------------

    @abc.abstractmethod
    def compute(self, error: float, dt: float) -> float:
        """
        Compute the control output.

        Parameters
        ----------
        error : float
            Setpoint minus measured output (e = r - y).
        dt    : float
            Time step in seconds.

        Returns
        -------
        float
            Control signal u(t).
        """

    @abc.abstractmethod
    def reset(self) -> None:
        """Reset all internal state (integrators, memory, etc.)."""

    # ------------------------------------------------------------------
    # Parameter Management
    # ------------------------------------------------------------------

    def get_params(self) -> dict[str, float]:
        """Return a copy of current tunable parameters."""
        return dict(self._params)

    def set_params(self, **params: float) -> None:
        """
        Update one or more tunable parameters.

        Raises
        ------
        KeyError
            If a parameter name is not in PARAM_NAMES.
        """
        for key, value in params.items():
            if self.PARAM_NAMES and key not in self.PARAM_NAMES:
                raise KeyError(
                    f"Parameter '{key}' is not valid for {self.__class__.__name__}. "
                    f"Valid params: {self.PARAM_NAMES}"
                )
            self._params[key] = float(value)
        self._on_params_changed()

    def _on_params_changed(self) -> None:
        """
        Hook called after set_params(). Subclasses may override to
        recompute derived quantities (e.g., filter coefficients).
        """

    # ------------------------------------------------------------------
    # Introspection
    # ------------------------------------------------------------------

    def get_state(self) -> ControllerState:
        """Return a snapshot of internal state (for logging/debugging)."""
        return ControllerState()

    @property
    def name(self) -> str:
        """Human-readable controller name."""
        return self.__class__.__name__

    def __repr__(self) -> str:
        return f"{self.name}({self._params})"
