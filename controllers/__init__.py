"""controllers package"""
from controllers.base_controller import BaseController, ControllerState
from controllers.pid_controller import PIDController
from controllers.auto_tuner import OptimizationTuner, TuningResult

# Controller registry — add new controllers here, zero other changes needed.
CONTROLLER_REGISTRY: dict[str, type[BaseController]] = {
    "PID": PIDController,
    # "LQR": LQRController,     ← add when implemented
    # "MPC": MPCController,     ← add when implemented
    # "RL":  RLController,      ← add when implemented
}


def create_controller(name: str, **params) -> BaseController:
    """Factory function: create a controller by registry name."""
    if name not in CONTROLLER_REGISTRY:
        available = list(CONTROLLER_REGISTRY.keys())
        raise ValueError(f"Unknown controller '{name}'. Available: {available}")
    return CONTROLLER_REGISTRY[name](**params)


__all__ = [
    "BaseController",
    "ControllerState",
    "PIDController",
    "OptimizationTuner",
    "TuningResult",
    "CONTROLLER_REGISTRY",
    "create_controller",
]
