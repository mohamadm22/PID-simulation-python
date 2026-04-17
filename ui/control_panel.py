"""
Control Panel
=============
GUI controls for simulation parameters, controller tuning, and system settings.
"""
from __future__ import annotations

from typing import Dict, List, Optional, Callable
from PyQt5 import QtWidgets, QtCore


class ControlPanel(QtWidgets.QWidget):
    """
    Panel containing:
    - Setpoint and Simulation Control (Start/Stop/Reset)
    - Controller Parameter Sliders (Kp, Ki, Kd, etc.)
    - System Parameter Inputs (Mass, Damping, etc.)
    - Action Buttons (Auto-Tune)
    """
    
    # Signals for communication with the main window/engine
    param_changed = QtCore.pyqtSignal(dict)  # { 'Kp': 1.0, ... }
    setpoint_changed = QtCore.pyqtSignal(float)
    sim_command = QtCore.pyqtSignal(str)     # 'start', 'stop', 'reset'
    autotune_requested = QtCore.pyqtSignal()
    compare_toggled = QtCore.pyqtSignal(bool)

    def __init__(self, parent: Optional[QtWidgets.QWidget] = None) -> None:
        super().__init__(parent)
        self.sliders: Dict[str, QtWidgets.QSlider] = {}
        self.labels: Dict[str, QtWidgets.QLabel] = {}
        self.setup_ui()

    def setup_ui(self) -> None:
        layout = QtWidgets.QVBoxLayout(self)
        
        # --- Sim Control Group ---
        sim_group = QtWidgets.QGroupBox("Simulation Control")
        sim_layout = QtWidgets.QVBoxLayout()
        
        btn_layout = QtWidgets.QHBoxLayout()
        self.btn_start = QtWidgets.QPushButton("Start")
        self.btn_stop = QtWidgets.QPushButton("Stop")
        self.btn_reset = QtWidgets.QPushButton("Reset")
        self.btn_start.clicked.connect(lambda: self.sim_command.emit("start"))
        self.btn_stop.clicked.connect(lambda: self.sim_command.emit("stop"))
        self.btn_reset.clicked.connect(lambda: self.sim_command.emit("reset"))
        
        btn_layout.addWidget(self.btn_start)
        btn_layout.addWidget(self.btn_stop)
        btn_layout.addWidget(self.btn_reset)
        sim_layout.addLayout(btn_layout)
        
        # Setpoint Slider
        sp_layout = QtWidgets.QHBoxLayout()
        sp_layout.addWidget(QtWidgets.QLabel("Setpoint:"))
        self.sp_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sp_slider.setRange(-50, 50)
        self.sp_slider.setValue(10)  # Value 1.0
        self.sp_val_label = QtWidgets.QLabel("1.0")
        self.sp_slider.valueChanged.connect(self._on_sp_changed)
        sp_layout.addWidget(self.sp_slider)
        sp_layout.addWidget(self.sp_val_label)
        sim_layout.addLayout(sp_layout)
        
        sim_group.setLayout(sim_layout)
        layout.addWidget(sim_group)
        
        # --- PID Tuning Group ---
        tun_group = QtWidgets.QGroupBox("PID Tuning")
        self.tun_layout = QtWidgets.QVBoxLayout()
        
        # Create standard Kp, Ki, Kd sliders
        self._add_tuning_slider("Kp", 0, 1000, 100, scale=0.1) # 0 to 100
        self._add_tuning_slider("Ki", 0, 1000, 10, scale=0.1)  # 0 to 100
        self._add_tuning_slider("Kd", 0, 1000, 10, scale=0.1)  # 0 to 100
        
        tun_group.setLayout(self.tun_layout)
        layout.addWidget(tun_group)
        
        # --- Advanced Group ---
        adv_group = QtWidgets.QGroupBox("Advanced Actions")
        adv_layout = QtWidgets.QVBoxLayout()
        
        self.btn_tune = QtWidgets.QPushButton("Run Auto-Tune (Optimize)")
        self.btn_tune.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
        self.btn_tune.clicked.connect(self.autotune_requested.emit)
        adv_layout.addWidget(self.btn_tune)
        
        self.chk_compare = QtWidgets.QCheckBox("Compare with Auto-Tuned Reference")
        self.chk_compare.toggled.connect(self.compare_toggled.emit)
        adv_layout.addWidget(self.chk_compare)
        
        adv_group.setLayout(adv_layout)
        layout.addWidget(adv_group)
        
        layout.addStretch()

    def _add_tuning_slider(self, name: str, min_val: int, max_val: int, init_val: int, scale: float) -> None:
        row = QtWidgets.QHBoxLayout()
        label = QtWidgets.QLabel(f"{name}:")
        val_label = QtWidgets.QLabel(f"{init_val * scale:.2f}")
        slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        slider.setRange(min_val, max_val)
        slider.setValue(init_val)
        
        def update_val(v):
            real_val = v * scale
            val_label.setText(f"{real_val:.2f}")
            self._emit_params()
            
        slider.valueChanged.connect(update_val)
        
        row.addWidget(label)
        row.addWidget(slider)
        row.addWidget(val_label)
        self.tun_layout.addLayout(row)
        
        self.sliders[name] = slider
        self.labels[name] = val_label

    def _on_sp_changed(self, v: int) -> None:
        val = v / 10.0
        self.sp_val_label.setText(f"{val:.1f}")
        self.setpoint_changed.emit(val)

    def _emit_params(self) -> None:
        params = {}
        # This mapping depends on the specific slider scaling defined in _add_tuning_slider
        # For simplicity, we assume fixed 0.1 scale for Kp, Ki, Kd here.
        params["Kp"] = self.sliders["Kp"].value() * 0.1
        params["Ki"] = self.sliders["Ki"].value() * 0.1
        params["Kd"] = self.sliders["Kd"].value() * 0.1
        self.param_changed.emit(params)

    def set_params(self, params: dict) -> None:
        """Update slider positions from external values (e.g. after auto-tune)."""
        self.blockSignals(True)
        for name, val in params.items():
            if name in self.sliders:
                # Reverse scale
                self.sliders[name].setValue(int(val / 0.1))
                self.labels[name].setText(f"{val:.2f}")
        self.blockSignals(False)
