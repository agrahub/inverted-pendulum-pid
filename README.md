# Inverted Pendulum PID

> A minimal-dependency, first-principles single inverted pendulum (cart-pole) physics simulator and interactive PID controller dashboard—written in pure Python + Streamlit with a portable C99 `pid_update()` bridge via `ctypes`.

---

## Table of Contents

- [Overview](#1-overview)
- [Features](#2-features)
- [Demo / Screenshots](#3-demo--screenshots)
- [Architecture & Methodology](#4-architecture--methodology)
- [Technology Stack](#5-technology-stack)
- [Prerequisites](#6-prerequisites)
- [Installation](#7-installation)
- [Usage](#8-usage)
- [Project Structure](#9-project-structure)
- [Documentation](#10-documentation)
- [Testing & Validation](#11-testing--validation)
- [Deployment](#12-deployment)
- [Limitations & Roadmap](#13-limitations--roadmap)
- [License](#14-license)
- [Contact](#15-contact)

---

# 1. Overview

Learning PID control from textbooks alone often feels abstract, while jumping straight into hardware introduces wiring and sensor-noise issues before the core math clicks. **Inverted Pendulum PID** derives the cart-pole equations of motion from Lagrangian mechanics, integrates them in pure Python (no `numpy` or `scipy`), and lets you tune $K_p$, $K_i$, and $K_d$ visually in your browser.

To bridge software simulation with embedded C/C++ firmware (ESP32, Arduino, STM32), the core `pid_update()` function is also written in standard C99 (`c/pid.c`) and called from Python via `ctypes`—with an automatic pure-Python fallback if the compiled library isn't available.

---

# 2. Features

- **First-Principles Pure-Python Physics:** Coupled Lagrangian accelerations ($\ddot{\theta}, \ddot{x}$) using half-length $L$ and uniform-rod inertia $I_{\text{cm}} = \frac{1}{3}mL^2$, with RK4 (default) and Euler integrators.
- **Discrete PID Controller:** Integral anti-windup clamping ($[-I_{\max}, I_{\max}]$) and actuator saturation ($[-F_{\max}, F_{\max}]$).
- **Portable C99 + `ctypes` Bridge:** Optional compiled `c/pid.c` engine with automatic pure-Python fallback and a live UI engine badge (`Engine: C (ctypes)` vs. `Engine: Pure Python`).
- **Dual Simulation Modes:** **Batch Simulation** (default — instant compute + smooth HTML5 `<canvas>` playback + static Plotly charts) and optional **Real-Time Live Loop**.
- **Camera-Following Track:** Infinite track with scrolling grid markers so single-loop cart drift is clearly visible.
- **Educational Visuals:** Actual vs. Setpoint chart, P/I/D term breakdown chart, and inline _"Try this experiment"_ prompts.
- **Hybrid Swing-Up + Balance Control (Default):** Starts from hanging straight down ($\theta_0 = 180^\circ$), pumps energy via an energy-based swing-up law, and hands off cleanly to the discrete PID controller (C99 or Python) inside the catch window. **Balance Only** mode remains available for focused PID tuning.

---

# 3. Demo / Screenshots

- **Live Demo:** [https://dippi.yudaworks.com](https://dippi.yudaworks.com)
- **Screenshots:** ![Dashboard Overview](docs/assets/overview.png)

---

# 4. Architecture & Methodology

```mermaid
flowchart LR
    U["User / Browser"] --> UI["app.py (Streamlit UI)"]
    UI --> SIM["simulator.py"]
    SIM --> PHYS["physics.py (Pure Python Lagrangian + RK4/Euler)"]
    SIM --> PID["pid.py (PIDController Facade)"]
    PID -.->|"ctypes"| CPID["c/pid.c (C99)"]
    PID -.->|"fallback"| PYPID["Pure Python PID"]
    SIM --> VIS["visuals.py (HTML5 Canvas + Plotly)"]
    VIS --> UI
```

Full Lagrangian derivation and discrete PID equations are documented in [docs/methodology.md](docs/methodology.md).

---

# 5. Technology Stack

| Technology / Tool                 | Version                | Purpose                                              |
| --------------------------------- | ---------------------- | ---------------------------------------------------- |
| Python                            | `>=3.12` (local: 3.14) | Physics, integration, simulation loop, `ctypes` host |
| C                                 | C99                    | Portable `pid_update()` module (`c/pid.c`)           |
| `uv`                              | Latest compatible      | Environment and lockfile management                  |
| `streamlit`                       | Latest compatible      | Interactive web dashboard UI                         |
| `plotly`                          | Latest compatible      | Time-series and P/I/D contribution charts            |
| `pytest` / `pytest-cov`           | Latest compatible      | Automated testing and Python-vs-C parity             |
| `ruff` / `pyright` / `pre-commit` | Latest compatible      | Linting, formatting, static typing, commit hooks     |

---

# 6. Prerequisites

- `uv`
- Python `>=3.12`
- Git
- _(Optional)_ A C99 compiler (`gcc` or `clang`) to compile `c/pid.c`

---

# 7. Installation

```bash
git clone https://github.com/agrahub/inverted-pendulum-pid.git
cd inverted-pendulum-pid
uv sync
uv run pre-commit install
```

_(Optional — compile the C99 PID library once `c/build.py` is created during repo initialization:)_

```bash
uv run python c/build.py
```

---

# 8. Usage

```bash
# [Placeholder — confirm exact entry command after repository initialization]
uv run streamlit run src/inverted_pendulum_pid/app.py
```

---

# 9. Project Structure

```text
inverted-pendulum-pid/
├── c/
│   ├── pid.h
│   ├── pid.c
│   └── build.py
├── src/
│   └── inverted_pendulum_pid/
│       ├── __init__.py
│       ├── physics.py
│       ├── pid.py
│       ├── simulator.py
│       ├── visuals.py
│       ├── explanations.py
│       └── app.py
├── tests/
├── docs/
│   ├── PROJECT_SPECIFICATION.md
│   ├── PROJECT_CODING_STANDARDS.md
│   ├── methodology.md
│   └── adr/
│       └── 0001-pure-python-physics-and-c-pid-bridge.md
├── AGENTS.md
├── README.md
├── LICENSE
└── pyproject.toml
```

---

# 10. Documentation

| Document                                                          | Description                                                                 |
| ----------------------------------------------------------------- | --------------------------------------------------------------------------- |
| [Methodology & Math](docs/methodology.md)                         | Lagrangian derivation, decoupled accelerations, RK4/Euler, PID safeguards.  |
| [Project Specification](docs/PROJECT_SPECIFICATION.md)            | Requirements (`FR-*`, `NFR-*`), scope, architecture, and verification plan. |
| [Project Coding Standards](docs/PROJECT_CODING_STANDARDS.md)      | Python 3.12+, C99, `ctypes`, formatting, and testing conventions.           |
| [ADR-0001](docs/adr/0001-pure-python-physics-and-c-pid-bridge.md) | Rationale for pure-Python physics + optional C99 PID bridge.                |
| [AI Agent Instructions](AGENTS.md)                                | Workflow and guardrails for AI coding agents.                               |

---

# 11. Testing & Validation

```bash
uv run pytest --cov=inverted_pendulum_pid --cov-report=term-missing
uv run ruff check .
uv run pyright
```

---

# 12. Deployment

Target platform: **Streamlit Community Cloud** connected to this GitHub repository, routed through **Cloudflare** at `https://dippi.yudaworks.com`. If a compiled `.so` is not present on the cloud host, the app automatically falls back to the pure-Python PID engine.

---

# 13. Limitations & Roadmap

- **Current limitations:** Single-loop PID balances $\theta$ but allows cart position $x$ to drift; no friction or sensor noise modeled.
- **v2 Roadmap:** Double inverted pendulum mode, cascaded/dual PID loop ($x$ + $\theta$), friction & sensor noise, LQR comparison, and direct deployment of `c/pid.c` to ESP32/Arduino/STM32.

---

# 14. License

This project is distributed under the [MIT](LICENSE) License.

---

# 15. Contact

**Author:** Agra Yuda

- GitHub: https://github.com/agrahub
- Live App: https://dippi.yudaworks.com
