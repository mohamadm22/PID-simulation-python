"""
Simulation Engine
=================
Orchestrates the control loop, timing, and multi-controller comparison.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Any, Callable

import numpy as np
from simulation.base_system import DynamicSystem
from controllers.base_controller import BaseController
from utils.noise import NoiseGenerator, DisturbanceConfig


@dataclass
class SimDataPoint:
    """A single snapshot of the simulation state for all tracked controllers."""
    time: float
    setpoint: float
    # Maps controller_name -> data
    results: Dict[str, Dict[str, float]] = field(default_factory=dict)


class SimulationEngine:
    """
    Drives the simulation forward and handles multiple controllers in parallel.
    
    Each tracked controller runs its own instance/trajectory of the same physical model.
    """

    def __init__(
        self,
        system_template: DynamicSystem,
        primary_controller: BaseController,
        dt: float = 0.01,
        noise_gen: Optional[NoiseGenerator] = None
    ) -> None:
        self.system_template = system_template
        self.primary_controller = primary_controller
        self.dt = dt
        self.noise_gen = noise_gen or NoiseGenerator()
        self.disturbance = DisturbanceConfig()
        
        # Tracked controllers and their individual system states
        # { name: (controller_obj, current_state) }
        self._registry: Dict[str, tuple[BaseController, Any]] = {}
        
        self.t = 0.0
        self.setpoint = 1.0
        
        # Initialize primary
        self.add_controller("Primary", self.primary_controller)

    def add_controller(self, name: str, controller: BaseController) -> None:
        """Register a controller to be simulated in parallel."""
        controller.reset()
        self._registry[name] = (controller, self.system_template.initial_state())

    def remove_controller(self, name: str) -> None:
        if name in self._registry and name != "Primary":
            del self._registry[name]

    def set_setpoint(self, value: float) -> None:
        self.setpoint = value

    def step(self) -> SimDataPoint:
        """Advance all controllers one time step."""
        data = SimDataPoint(time=self.t, setpoint=self.setpoint)
        
        # Compute common disturbances for this step (shared for fairness)
        noise = self.noise_gen.gaussian(std=self.disturbance.noise_std)
        ext_dist = self.noise_gen.step_disturbance(self.t, self.disturbance.step_t, self.disturbance.step_mag)
        total_dist = noise + ext_dist

        for name, (ctrl, state) in self._registry.items():
            # 1. Measure
            y = self.system_template.output(state)
            error = self.setpoint - y
            
            # 2. Control
            u = ctrl.compute(error, self.dt)
            
            # 3. Apply physics (with disturbance)
            # We treat disturbance as an external force added to control input
            new_state = self.system_template.step(state, u + total_dist, self.t, self.dt)
            
            # Update registry
            self._registry[name] = (ctrl, new_state)
            
            # Record
            data.results[name] = {
                "output": y,
                "error": error,
                "control": u
            }

        self.t += self.dt
        return data

    def reset(self) -> None:
        """Reset time and all controller/system states."""
        self.t = 0.0
        new_registry = {}
        for name, (ctrl, _) in self._registry.items():
            ctrl.reset()
            new_registry[name] = (ctrl, self.system_template.initial_state())
        self._registry = new_registry
