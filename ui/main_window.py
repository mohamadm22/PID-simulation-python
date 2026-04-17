"""
Main Window
===========
Orchestrates the UI, Engine, and Auto-Tuner.
"""
from __future__ import annotations

import copy
from typing import Optional

from PyQt5 import QtWidgets, QtCore
from simulation.engine import SimulationEngine
from simulation.mass_spring_damper import MassSpringDamper
from controllers.pid_controller import PIDController
from controllers.auto_tuner import OptimizationTuner
from ui.control_panel import ControlPanel
from ui.plot_panel import PlotPanel


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Control Systems Simulation Platform")
        self.resize(1200, 800)

        # 1. Backend Setup
        self.system = MassSpringDamper(mass=1.0, damping=0.5, spring_k=2.0)
        self.primary_ctrl = PIDController(Kp=10.0, Ki=1.0, Kd=1.0)
        self.engine = SimulationEngine(self.system, self.primary_ctrl)
        
        # Reference controllers storage
        self.auto_tuned_pid: Optional[PIDController] = None
        
        # 2. UI Setup
        self.setup_ui()
        
        # 3. Timer for simulation loop
        self.sim_timer = QtCore.QTimer()
        self.sim_timer.timeout.connect(self._on_sim_step)
        self.dt_ms = int(self.engine.dt * 1000)

    def setup_ui(self) -> None:
        main_widget = QtWidgets.QWidget()
        self.setCentralWidget(main_widget)
        layout = QtWidgets.QHBoxLayout(main_widget)
        
        # Left Panel: Controls
        self.control_panel = ControlPanel()
        layout.addWidget(self.control_panel, 1)
        
        # Right Panel: Plots
        self.plot_panel = PlotPanel()
        layout.addWidget(self.plot_panel, 3)
        
        # Connect Signals
        self.control_panel.param_changed.connect(self._on_params_changed)
        self.control_panel.setpoint_changed.connect(self.engine.set_setpoint)
        self.control_panel.sim_command.connect(self._on_sim_command)
        self.control_panel.autotune_requested.connect(self._run_autotune)
        self.control_panel.compare_toggled.connect(self._on_compare_toggled)

    # --- Slots ---

    def _on_params_changed(self, params: dict) -> None:
        self.primary_ctrl.set_params(**params)

    def _on_sim_command(self, cmd: str) -> None:
        if cmd == "start":
            self.sim_timer.start(self.dt_ms)
        elif cmd == "stop":
            self.sim_timer.stop()
        elif cmd == "reset":
            self.sim_timer.stop()
            self.engine.reset()
            self.plot_panel.clear()

    def _on_sim_step(self) -> None:
        # Run 5 steps per timer tick for smoother 50Hz-ish visual update with 0.01s physics
        for _ in range(2):
            data = self.engine.step()
            self.plot_panel.update_plots(data)

    def _run_autotune(self) -> None:
        self.sim_timer.stop()
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        
        try:
            # Factory to create physics-only engines for the tuner
            def engine_factory():
                sys = MassSpringDamper(**self.system.get_params())
                ctrl = PIDController()
                return SimulationEngine(sys, ctrl)

            tuner = OptimizationTuner(
                engine_factory=engine_factory,
                duration=10.0,
                dt=0.01,
                setpoint=self.engine.setpoint
            )
            
            result = tuner.tune(initial_guess=self.primary_ctrl.get_params())
            
            if result.success:
                # Create the reference controller
                self.auto_tuned_pid = PIDController(**result.params)
                
                # Ask user if they want to APPLY it to primary
                msg = f"Auto-Tune Success!\n\nNew Params: {result.params}\n\nApply to Primary?"
                reply = QtWidgets.QMessageBox.question(self, "Tuning Result", msg, 
                                                     QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No)
                
                if reply == QtWidgets.QMessageBox.Yes:
                    self.control_panel.set_params(result.params)
                    self.primary_ctrl.set_params(**result.params)
                
                # Automatically add it to comparison if implemented
                self._on_compare_toggled(self.control_panel.chk_compare.isChecked())
            else:
                QtWidgets.QMessageBox.warning(self, "Tuning Failed", result.message)
                
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()

    def _on_compare_toggled(self, checked: bool) -> None:
        if checked and self.auto_tuned_pid:
            # Add/Update the 'Auto-Tuned' reference in the engine
            self.engine.add_controller("Auto-Tuned", self.auto_tuned_pid)
        else:
            self.engine.remove_controller("Auto-Tuned")
            # We don't clear history immediately, but it stops updating.
            # For a clean look, user should Reset.
