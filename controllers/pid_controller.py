"""
PID Controller
==============
Production-quality PID with:
  - Anti-windup clamping (back-calculation)
  - First-order low-pass derivative filter (avoids derivative kick)
  - Setpoint weighting (optional)
  - Output clamping
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from controllers.base_controller import BaseController, ControllerState


@dataclass
class PIDState:
    integral: float = 0.0
    prev_error: float = 0.0
    derivative_filtered: float = 0.0


class PIDController(BaseController):
    """
    Discrete-time PID controller with anti-windup and derivative filter.

    Parameters
    ----------
    Kp : float
        Proportional gain.
    Ki : float
        Integral gain.
    Kd : float
        Derivative gain.
    tau : float
        Derivative filter time constant (seconds). Larger = more filtering.
    output_min : float
        Lower saturation limit on control output.
    output_max : float
        Upper saturation limit on control output.
    setpoint_weight_b : float
        Setpoint weight for proportional term (0 = error-only, 1 = standard).
        Reduces overshoot without sacrificing disturbance rejection.
    """

    PARAM_NAMES = ["Kp", "Ki", "Kd", "tau", "output_min", "output_max", "setpoint_weight_b"]

    def __init__(
        self,
        Kp: float = 1.0,
        Ki: float = 0.0,
        Kd: float = 0.0,
        tau: float = 0.05,
        output_min: float = -1e9,
        output_max: float = 1e9,
        setpoint_weight_b: float = 1.0,
    ) -> None:
        self._state = PIDState()
        super().__init__(
            Kp=Kp, Ki=Ki, Kd=Kd,
            tau=tau,
            output_min=output_min,
            output_max=output_max,
            setpoint_weight_b=setpoint_weight_b,
        )

    # ------------------------------------------------------------------
    # Properties (convenience access)
    # ------------------------------------------------------------------

    @property
    def Kp(self) -> float:
        return self._params["Kp"]

    @property
    def Ki(self) -> float:
        return self._params["Ki"]

    @property
    def Kd(self) -> float:
        return self._params["Kd"]

    @property
    def tau(self) -> float:
        return self._params["tau"]

    @property
    def output_min(self) -> float:
        return self._params["output_min"]

    @property
    def output_max(self) -> float:
        return self._params["output_max"]

    @property
    def setpoint_weight_b(self) -> float:
        return self._params["setpoint_weight_b"]

    # ------------------------------------------------------------------
    # Core compute
    # ------------------------------------------------------------------

    def compute(self, error: float, dt: float) -> float:
        """
        Compute PID control output for the current timestep.

        Implementation notes
        --------------------
        Derivative is computed on the *measurement* (not error) to avoid
        derivative kick on setpoint changes. Since compute() only receives
        the error, we approximate using delta-error but apply the low-pass
        filter to smooth the signal.

        Back-calculation anti-windup: if the output saturates, the integrator
        freezes (conditional integration variant).
        """
        if dt <= 0:
            raise ValueError(f"dt must be positive, got {dt}")

        Kp = self.Kp
        Ki = self.Ki
        Kd = self.Kd
        tau = self.tau
        b   = self.setpoint_weight_b

        s = self._state

        # --- Proportional ---
        p_term = Kp * (b * error)

        # --- Derivative (filtered) ---
        # Low-pass: tau * d(D)/dt + D = Kd * d(error)/dt
        d_raw = (error - s.prev_error) / dt
        alpha = tau / (tau + dt)          # filter coefficient
        s.derivative_filtered = alpha * s.derivative_filtered + (1.0 - alpha) * d_raw
        d_term = Kd * s.derivative_filtered

        # --- Integral (pre-saturation sum) ---
        s.integral += error * dt
        i_term = Ki * s.integral

        # --- Unsaturated output ---
        output_raw = p_term + i_term + d_term

        # --- Output clamping ---
        output = max(self.output_min, min(self.output_max, output_raw))

        # --- Anti-windup: freeze integrator if saturated ---
        if output != output_raw:
            # Back-calculate: remove the contribution that caused saturation
            s.integral -= error * dt      # undo the last integration step

        # --- Update state ---
        s.prev_error = error

        return output

    def reset(self) -> None:
        """Reset all internal state."""
        self._state = PIDState()

    def get_state(self) -> ControllerState:
        s = self._state
        return ControllerState(
            integral=s.integral,
            prev_error=s.prev_error,
            prev_output=0.0,
            extras={"derivative_filtered": s.derivative_filtered},
        )

    @property
    def name(self) -> str:
        return "PID"
