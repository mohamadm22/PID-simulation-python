"""
Plot Panel
==========
Real-time matplotlib plots embedded in PyQt.
Supports multi-controller trajectory visualization.
"""
from __future__ import annotations

import collections
from typing import Dict, List, Optional

import matplotlib.pyplot as plt
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from PyQt5 import QtWidgets, QtCore


class PlotPanel(QtWidgets.QWidget):
    """
    Container for three real-time plots:
    1. Output vs Time (with Setpoint)
    2. Error vs Time
    3. Control Signal vs Time
    """

    def __init__(self, parent: Optional[QtWidgets.QWidget] = None, max_points: int = 500) -> None:
        super().__init__(parent)
        self.max_points = max_points
        
        # Data storage: { controller_name: { 'time': [], 'output': [], ... } }
        self.data_history: Dict[str, Dict[str, collections.deque]] = {}
        self.time_history = collections.deque(maxlen=max_points)
        self.setpoint_history = collections.deque(maxlen=max_points)
        
        self.setup_ui()
        
    def setup_ui(self) -> None:
        layout = QtWidgets.QVBoxLayout(self)
        
        # Create figure and axes
        self.figure = Figure(figsize=(8, 10), tight_layout=True)
        self.canvas = FigureCanvas(self.figure)
        layout.addWidget(self.canvas)
        
        # Set up subplots
        # 1: Output vs Time
        self.ax_out = self.figure.add_subplot(311)
        self.ax_out.set_title("System Output (Position)")
        self.ax_out.set_ylabel("Position")
        self.ax_out.grid(True, alpha=0.3)
        
        # 2: Error vs Time
        self.ax_err = self.figure.add_subplot(312)
        self.ax_err.set_title("Tracking Error")
        self.ax_err.set_ylabel("Error")
        self.ax_err.grid(True, alpha=0.3)
        
        # 3: Control Signal
        self.ax_ctrl = self.figure.add_subplot(313)
        self.ax_ctrl.set_title("Control Signal (u)")
        self.ax_ctrl.set_ylabel("u")
        self.ax_ctrl.set_xlabel("Time (s)")
        self.ax_ctrl.grid(True, alpha=0.3)
        
        # Line objects for fast updating
        self.lines: Dict[str, Dict[str, plt.Line2D]] = {}
        self.setpoint_line, = self.ax_out.plot([], [], 'r--', label="Setpoint", alpha=0.8)
        self.ax_out.legend(loc='upper right', fontsize='small')

    def _init_controller_lines(self, name: str) -> None:
        """Initialize line objects for a new controller if they don't exist."""
        if name in self.lines:
            return
            
        # Distinguish Primary from others
        is_primary = (name == "Primary")
        style = '-' if is_primary else '--'
        alpha = 1.0 if is_primary else 0.6
        linewidth = 2.0 if is_primary else 1.0
        
        self.data_history[name] = {
            "output": collections.deque(maxlen=self.max_points),
            "error": collections.deque(maxlen=self.max_points),
            "control": collections.deque(maxlen=self.max_points),
        }
        
        line_out, = self.ax_out.plot([], [], style, label=name, alpha=alpha, lw=linewidth)
        line_err, = self.ax_err.plot([], [], style, label=name, alpha=alpha, lw=linewidth)
        line_ctrl, = self.ax_ctrl.plot([], [], style, label=name, alpha=alpha, lw=linewidth)
        
        self.lines[name] = {
            "output": line_out,
            "error": line_err,
            "control": line_ctrl
        }
        
        # Update legends
        self.ax_out.legend(loc='upper right', fontsize='x-small', ncol=2)

    def update_plots(self, new_data: 'SimDataPoint') -> None:
        """Add a new data point and refresh the canvas."""
        self.time_history.append(new_data.time)
        self.setpoint_history.append(new_data.setpoint)
        
        t_array = list(self.time_history)
        
        for name, values in new_data.results.items():
            if name not in self.lines:
                self._init_controller_lines(name)
            
            # Update history
            self.data_history[name]["output"].append(values["output"])
            self.data_history[name]["error"].append(values["error"])
            self.data_history[name]["control"].append(values["control"])
            
            # Update lines
            self.lines[name]["output"].set_data(t_array, list(self.data_history[name]["output"]))
            self.lines[name]["error"].set_data(t_array, list(self.data_history[name]["error"]))
            self.lines[name]["control"].set_data(t_array, list(self.data_history[name]["control"]))

        self.setpoint_line.set_data(t_array, list(self.setpoint_history))
        
        # Rescale axes
        for ax in [self.ax_out, self.ax_err, self.ax_ctrl]:
            ax.relim()
            ax.autoscale_view()
        
        self.canvas.draw_idle()

    def clear(self) -> None:
        """Clear all histories and reset lines."""
        self.time_history.clear()
        self.setpoint_history.clear()
        for name in self.data_history:
            for key in self.data_history[name]:
                self.data_history[name][key].clear()
            for key in self.lines[name]:
                self.lines[name][key].set_data([], [])
        self.setpoint_line.set_data([], [])
        self.canvas.draw_idle()
