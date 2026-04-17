# Control Systems Simulation Platform

![Header](assets/header.png)

## Overview

A modular, high-performance Python platform for simulating and tuning control algorithms. Designed with a strict **Strategy Pattern** architecture, this tool allows for seamless switching between different controllers and dynamic systems. The integrated PyQt5 GUI provides real-time visualization, live parameter tuning, and comparative analysis.

---

## 🚀 Key Features

- **Modular Controller Architecture**: Built using the Strategy Pattern to support PID, with easy expansion to LQR, MPC, and Reinforcement Learning.
- **Robust PID Implementation**: Includes anti-windup, derivative filtering, and output clamping.
- **Advanced Simulation Engine**: High-fidelity ODE integration using SciPy's `solve_ivp` (RK45).
- **Intelligent Auto-Tuning**: Automated parameter optimization (PID tuning) using Nelder-Mead optimization to minimize ITAE (Integral Time Absolute Error).
- **Real-Time GUI**: Modern dashboard with live plotting of system state, error tracking, and control effort.
- **Noise & Disturbance Injection**: Realistic testing environments with Gaussian, Uniform, and Step disturbances.
- **Comparative Analysis**: Compare multiple controllers or tuning parameters on the same plot in real-time.

---

## 🛠️ Technology Stack

- **Core**: Python 3.10+
- **Math & Physics**: NumPy, SciPy (ODE Integration & Optimization)
- **GUI Framework**: PyQt5 (Modern UI with "Fusion" styling)
- **Visualization**: Matplotlib (High-performance embedded canvases)
- **Data & Config**: Pandas, PyYAML

---

## 📂 Project Structure

```text
PID simulation python/
├── main.py                # Application Entry Point
├── controllers/           # Controller implementations (Base, PID, Tuner)
├── simulation/            # System models and simulation engine
├── ui/                    # PyQt5 components and layouts
├── utils/                 # Logging, noise generation, and config
├── assets/                # README images and UI icons
└── requirements.txt       # Project dependencies
```

---

## 🚦 Getting Started

### Prerequisites

Ensure you have Python 3.10 or higher installed.

### Installation

1. **Clone the repository**:
   ```bash
   git clone https://github.com/yourusername/pid-simulation-python.git
   cd "PID simulation python"
   ```

2. **Install dependencies**:
   ```bash
   pip install -r requirements.txt
   ```

### Running the Simulation

Launch the main dashboard by running:
```bash
python main.py
```

---

## 🧪 Simulation Models

Currently, the platform includes a high-fidelity **Mass-Spring-Damper** (MSD) model defined by the ODE:
$$m\ddot{x} + c\dot{x} + kx = F(t)$$

Where:
- **m**: Mass
- **c**: Damping coefficient
- **k**: Spring constant
- **F(t)**: Control force from the actuator

---

## 📈 Architecture

The system is designed for extensibility. By inheriting from `BaseController` or `DynamicSystem`, developers can add new algorithms or physical models without modifying the core simulation loop or GUI logic.

| Pattern | Implementation |
|---|---|
| **Strategy** | Swappable controllers (PID, LQR, etc.) |
| **Template Method** | Consistent ODE interface for all dynamic systems |
| **Observer** | Qt Signal/Slot mechanism for real-time plot updates |

---

## 📄 License

This project is licensed under the MIT License - see the LICENSE file for details.
