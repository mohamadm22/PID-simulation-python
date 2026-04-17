# Control Systems Simulation Platform — Implementation Plan

## Overview

A modular, extensible Python platform for simulating and tuning control algorithms. Designed from the ground up to support PID, LQR, MPC, and RL controllers via a clean **Strategy Pattern** abstraction layer. The GUI provides real-time visualization and live parameter tuning.

---

## Simulation Backend Decision

### Recommendation: **Custom Mathematical Simulation (SciPy/NumPy) + Clean Physics Interface**

**Justification:**
- PyBullet is excellent for rigid-body 3D robotics, but adds large dependencies and coupling for pure control system analysis.
- SciPy `solve_ivp` gives us accurate ODE integration (RK45 by default) for any dynamic system.
- We define a clean `DynamicSystem` interface so swapping in PyBullet later is a one-file change — not a refactor.
- Mass-spring-damper and robotic joint models are perfect testbeds that cover the math of most real systems.

### Comparison Feature Architecture
To support the "Always Compare" requirement:
- **Parallel Simulation**: The `SimulationEngine` will manage a "Primary Controller" (user-driven) and a list of "Reference Controllers" (background).
- **History Management**: The engine will track trajectories for all active controllers.
- **Dynamic Registry Check**: The UI will only show comparison lines for controllers that are fully implemented and registered.

---

## Architecture: Strategy Pattern

```
BaseController (ABC)
    ├── PIDController
    ├── LQRController      ← easy to add later
    ├── MPCController      ← easy to add later
    └── RLController       ← easy to add later

DynamicSystem (ABC)
    ├── MassSpringDamper
    └── RoboticJoint       ← easy to add later

SimulationEngine           ← owns system + controller, drives the loop
AutoTuner (ABC)
    └── OptimizationTuner  ← SciPy minimize / Ziegler-Nichols
```

---

## Project Structure

```
PID simulation python/
├── README.md
├── requirements.txt
├── main.py                        ← Entry point (GUI launcher)
├── config/
│   ├── default.yaml               ← Default experiment config
│   └── experiments/
│       └── example_pid.yaml
├── controllers/
│   ├── __init__.py
│   ├── base_controller.py         ← Abstract BaseController
│   ├── pid_controller.py          ← PID implementation
│   └── auto_tuner.py              ← Optimization-based tuner
├── simulation/
│   ├── __init__.py
│   ├── base_system.py             ← Abstract DynamicSystem
│   ├── mass_spring_damper.py      ← MSD ODE model
│   └── engine.py                  ← SimulationEngine (integration loop)
├── ui/
│   ├── __init__.py
│   ├── main_window.py             ← Qt main window
│   ├── control_panel.py           ← Sliders, buttons, controller selector
│   └── plot_panel.py              ← Matplotlib canvas (3 real-time plots)
├── utils/
│   ├── __init__.py
│   ├── logger.py                  ← CSV/JSON experiment logger
│   ├── config_loader.py           ← YAML config loader
│   └── noise.py                   ← Noise/disturbance generators
└── tests/
    ├── test_pid.py
    ├── test_msd.py
    └── test_engine.py
```

---

## Proposed Changes

### controllers/

#### [NEW] base_controller.py
Abstract `BaseController(ABC)` with:
- `compute(error, dt) -> float` — pure control signal
- `reset()` — state reset between runs
- `get_params() / set_params()` — for GUI and auto-tuner

#### [NEW] pid_controller.py
Full PID with anti-windup, derivative filter, clamping.

#### [NEW] auto_tuner.py
`OptimizationTuner` using `scipy.optimize.minimize` (Nelder-Mead), minimizing ITAE over a simulated trajectory. Returns best `{Kp, Ki, Kd}`.

---

### simulation/

#### [NEW] base_system.py
Abstract `DynamicSystem(ABC)` with `step(state, control, t) -> state` and `get_state_names()`.

#### [NEW] mass_spring_damper.py
ODE: `m*x'' + c*x' + k*x = F(t)`. Configurable mass, damping, spring constant. Includes noise injection point.

#### [NEW] engine.py
`SimulationEngine` orchestrates:
1. Time loop at configurable dt
2. Calls `controller.compute(error, dt)`
3. Calls `system.step(state, u, t)`
4. Noise injection via `NoiseGenerator`
5. Emits data via Qt signal (or callback) to UI

---

### ui/

#### [NEW] main_window.py
`QMainWindow` with splitter layout: left = `ControlPanel`, right = `PlotPanel`.

#### [NEW] control_panel.py
- `QSlider` for Kp, Ki, Kd (log-scale mapping)
- Setpoint input, system parameter inputs
- Controller selector `QComboBox`
- Start/Stop/Reset, Run Auto-Tune buttons
- Compare mode toggle

#### [NEW] plot_panel.py
Three `FigureCanvas` (matplotlib embedded in Qt):
- **Output vs Time**: setpoint + primary system output + [Reference outputs...]
- **Error vs Time**: tracking error for all active controllers
- **Control Signal**: actuator commands for all active controllers
Live update via `QTimer` polling a multi-trajectory ring-buffer. Lines for reference controllers will be styled (dashed/faded) to distinguish them from the primary controller.

---

### utils/

#### [NEW] logger.py
`ExperimentLogger` saves CSV + JSON metadata per run, keyed by timestamp.

#### [NEW] config_loader.py
`load_config(path)` using PyYAML, with schema validation and defaults merge.

#### [NEW] noise.py
`NoiseGenerator` supporting: Gaussian, uniform, step disturbance injection.

---

## Key Design Patterns Used

| Pattern | Where |
|---|---|
| **Strategy** | `BaseController` — swap controllers at runtime |
| **Template Method** | `DynamicSystem` — subclasses define ODE only |
| **Observer** | Qt signals from engine → UI plots |
| **Factory** | `ControllerFactory.create(name, params)` |
| **Config Object** | YAML-driven experiment setup |

---

## Verification Plan

### Automated Tests
```bash
pytest tests/ -v
```
- PID step response converges to setpoint
- MSD system respects conservation laws
- Auto-tuner produces lower ITAE than default params

### Manual Verification
- Launch GUI, drag sliders → plots update in real-time
- Click "Auto-Tune" → overlay of manual vs optimized response
- Export logs → verify CSV written to `logs/`
