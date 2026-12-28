# PROJECT SPECIFICATION DOCUMENT (PSD)

> **Document purpose:** Define the project's purpose, requirements, scope, design, implementation approach, and verification criteria in a centralized document.
>
> **Standard reference:** ISO/IEC/IEEE 29148:2018 — Requirements Engineering.
>
> **Document status:** Approved

---

## Document Control

| Attribute        | Details                                              |
| ---------------- | ---------------------------------------------------- |
| Project Name     | Inverted Pendulum PID                                |
| Project ID       | PRJ-004                                              |
| Document Version | 1.1.0                                                |
| Document Status  | Approved                                             |
| Author           | Agra Yuda                                            |
| Created Date     | 2026-12-28                                           |
| Last Updated     | 2026-12-28                                           |
| Project Type     | Software (Hybrid Python + C Library & Web Dashboard) |
| Repository       | https://github.com/agrahub/inverted-pendulum-pid     |
| Live Demo        | https://dippi.yudaworks.com                          |
| License          | MIT                                                  |

---

# 1. Project Overview

## 1.1. Project Description

Inverted Pendulum PID (`inverted-pendulum-pid`) is a minimal-dependency, first-principles single inverted pendulum (cart-pole) physics simulator and interactive PID controller web dashboard. The physics plant and numerical integrators (RK4 and Euler) are written in pure Python using the Lagrangian equations of motion with zero heavy scientific dependencies (`numpy`/`scipy`). The discrete PID controller (`pid_update()`) is implemented in both pure Python and standard C99 (`c/pid.c`), loaded via Python's built-in `ctypes` with an automatic pure-Python fallback.

## 1.2. Background & Motivation

Learning PID control purely from textbooks often feels abstract, while jumping directly to physical hardware introduces wiring issues, sensor noise, and actuator limits before the core math clicks. Building the simulation from scratch—and bridging the control loop to pure C—builds deep intuition for both control theory and embedded C/C++ firmware portability.

## 1.3. Problem Statement

Existing physics and control libraries hide equations of motion, numerical integration, and discrete PID safeguards behind black-box APIs. Learners need a transparent, interactive laboratory where they can tune $K_p$, $K_i$, and $K_d$, trigger disturbances, and immediately observe overshoot, damping, anti-windup, and cart drift.

## 1.4. Objectives

- Derive and implement single inverted pendulum (cart-pole) dynamics and numerical integration (RK4 and Euler) in pure Python.
- Implement a discrete PID controller with integral anti-windup clamping and actuator saturation in pure Python and pure C99 (`c/pid.c`).
- Expose `c/pid.c` to Python via `ctypes` with automatic graceful fallback to pure Python and a clear UI engine indicator.
- Build an interactive, beginner-friendly Streamlit dashboard deployed at `https://dippi.yudaworks.com` with batch playback (default) and optional live step-by-step mode.
- Maintain `>85%` `pytest` line coverage on core simulation/control modules, including Python-vs-C parity tests.

## 1.5. Expected Outcomes

- Public GitHub repository (`inverted-pendulum-pid`) with clean hybrid Python + C layout.
- Live Streamlit Community Cloud dashboard routed via Cloudflare at `https://dippi.yudaworks.com`.
- Complete documentation suite (`README.md`, `PSD`, `PCS`, `AGENTS.md`, `ADR-0001`, and `docs/methodology.md`).

---

# 2. Scope & Boundaries

## 2.1. Project Scope

### In Scope (v1)

- Pure-Python single inverted pendulum (cart-pole) physics engine derived from Lagrangian mechanics using half-length $L$ and uniform-rod inertia $I_{\text{cm}} = \frac{1}{3}mL^2$ (see `docs/methodology.md`).
- Fixed-timestep numerical integration: RK4 (default) and Euler (optional comparison).
- Pure-Python `PIDController` class with integral anti-windup ($[-I_{\max}, I_{\max}]$) and actuator force saturation ($[-F_{\max}, F_{\max}]$).
- Pure-C99 `c/pid.c` + `c/pid.h` implementation of `pid_update()` callable from Python via `ctypes`, with automatic fallback to pure Python when the shared library (`.dll` / `.so`) is unavailable.
- UI badge indicating active controller backend: `Engine: C (ctypes)` vs. `Engine: Pure Python`.
- Simulation mode radio: **Batch Simulation** (default: pre-compute run instantaneously, play back smoothly on HTML5 `<canvas>`/SVG + static Plotly charts) and **Real-Time Live Loop** (optional step-by-step Streamlit rerun mode).
- Camera-following infinite track with scrolling grid markers so single-loop cart drift is clearly visible without cutting runs short.
- Interactive sidebar controls for $K_p, K_i, K_d$, physical parameters ($M, m, L$), initial tilt $\theta_0$, disturbance impulse button, integrator choice, simulation mode, and reset.
- Real-time/post-run visualizations: cart-pole animation (drawn at full pole length $2L$), Actual vs. Setpoint time-series plot, and P / I / D contribution breakdown chart.
- Inline educational explanations and _"Try this experiment"_ prompts via `explanations.py`.

### Out of Scope (v1)

- Double inverted pendulum physics and UI (deferred to v2).
- Cascaded or dual PID loop for cart position hold (v2).
- Friction/damping modeling, sensor noise, and LQR controller comparison (v2).
- Physical hardware integration, wiring, or microcontroller firmware flashing (ESP32, Arduino, STM32).
- Heavy scientific/physics dependencies (`numpy`, `scipy`, `mujoco`, `gymnasium`).
- Paid APIs, databases, or user authentication.

## 2.2. Intended Users / Stakeholders

| Stakeholder                            | Role                      | Expectations / Interests                                                                              |
| -------------------------------------- | ------------------------- | ----------------------------------------------------------------------------------------------------- |
| Agra Yuda                              | Project Owner / Developer | Learn PID and Lagrangian mechanics from scratch; ship a clean portfolio project in 1–2 days.          |
| Students / Control-Theory Learners     | Primary User              | Intuitive sliders, P/I/D term breakdown, visible cart drift, clear math-to-visual explanations.       |
| Technical Recruiters / Hiring Managers | Secondary Evaluator       | Clean hybrid Python + C architecture, zero heavy math dependencies, parity tests, polished live demo. |

## 2.3. Use Cases / Applications

- **Interactive PID Tuning:** Sweep $K_p, K_i, K_d$ to observe undamped oscillation ($K_d = 0$), steady-state drift, overshoot, and critically damped recovery.
- **Disturbance Rejection:** Trigger an impulse push and inspect how the D-term spikes to oppose angular velocity.
- **Integrator Comparison:** Toggle RK4 vs. Euler at the same $\Delta t$ to demonstrate numerical stability differences.
- **Embedded Control Bridge:** Verify identical `pid_update()` output between Python and C99 via `ctypes` ahead of future microcontroller deployment.

---

# 3. Requirements Specification

## 3.1. Functional Requirements

| ID     | Requirement                                                                                                                                                                                                                                                                | Priority              | Verification Method                                             |
| ------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------- | --------------------------------------------------------------- | --------------------- | ------------------------------------------------------------------------------------------------------------------------- | ---- | ---- |
| FR-001 | The system shall compute decoupled cart-pole accelerations ($\ddot{\theta}$ then $\ddot{x}$) using Lagrangian mechanics for a uniform rod with half-length $L$ and $I_{\text{cm}} = \frac{1}{3}mL^2$ in pure Python.                                                       | High                  | Test                                                            |
| FR-002 | The system shall advance state $[x, \dot{x}, \theta, \dot{\theta}]$ at fixed timestep $\Delta t$ using either RK4 (default) or Euler integration.                                                                                                                          | High                  | Test                                                            |
| FR-003 | The system shall compute discrete PID force $F_k = P + I + D$ using error $e_k = \theta_k - \theta_{\text{target}}$, with integral anti-windup clamping ($[-I_{\max}, I_{\max}]$) and saturation ($[-F_{\max}, F_{\max}]$).                                                | High                  | Test                                                            |
| FR-004 | The system shall provide a C99 implementation (`c/pid.c`, `c/pid.h`) of `pid_update()` loaded via Python `ctypes` and automatically fall back to pure Python if the compiled binary is absent or fails to load.                                                            | High                  | Test                                                            |
| FR-005 | The dashboard shall display the active controller backend via a clear UI badge (`Engine: C (ctypes)` or `Engine: Pure Python`).                                                                                                                                            | Medium                | Inspection                                                      |
| FR-006 | The dashboard shall default to **Batch Simulation** (instantaneous computation + smooth HTML5 `<canvas>`/SVG playback + static Plotly charts) and offer a radio toggle for **Real-Time Live Loop** mode.                                                                   | High                  | Inspection                                                      |
| FR-007 | The cart-pole renderer shall draw the pole at full length $2L$ and use a camera-following track with scrolling grid markers to show single-loop cart drift.                                                                                                                | High                  | Inspection                                                      |
| FR-008 | The UI shall provide interactive controls for control mode (`Swing-Up + Balance` default / `Balance Only`), $K_p, K_i, K_d$, swing-up gain $k_e$, $M, m, L$, initial angle $\theta_0 \in [-180^\circ, 180^\circ]$, disturbance impulse, integrator (RK4/Euler), and reset. | High                  | Inspection                                                      |
| FR-009 | The UI shall plot Actual Angle vs. Setpoint and a separate P / I / D output contribution breakdown over time.                                                                                                                                                              | High                  | Inspection                                                      |
| FR-010 | The UI shall provide beginner-friendly inline explanations and _"Try this experiment"_ prompts sourced from `explanations.py`.                                                                                                                                             | Medium                | Inspection                                                      |
| FR-011 | In `Swing-Up + Balance` mode, the system shall apply energy-based swing-up force when $                                                                                                                                                                                    | \theta\_{\text{wrap}} | \ge \theta\_{\text{catch}}$, reset the PID once upon entering $ | \theta\_{\text{wrap}} | < \theta\_{\text{catch}}$, and record the active controller phase (`"swing_up"` or `"balance"`) on each simulation frame. | High | Test |

## 3.2. Non-Functional Requirements

| ID      | Category             | Requirement                                                                                                                                                                                | Verification Method |
| ------- | -------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ------------------- |
| NFR-001 | Minimal Dependencies | Core modules (`physics.py`, `pid.py`, `simulator.py`, `explanations.py`) shall import only Python standard library modules (`math`, `ctypes`, `dataclasses`).                              | Inspection          |
| NFR-002 | Accuracy & Parity    | Python and C99 `pid_update()` implementations shall match within floating-point tolerance `1e-9` across normal, anti-windup, and saturated inputs.                                         | Test                |
| NFR-003 | Stability            | RK4 simulation at default parameters ($\Delta t = 0.01\text{ s}$) shall stabilize the pendulum without numerical blow-up.                                                                  | Test                |
| NFR-004 | Quality & Coverage   | Automated `pytest` suite shall achieve `>85%` line coverage on `physics.py` and `pid.py`; Python code passes `ruff` and `pyright`; C99 code compiles cleanly with `-Wall -Wextra -Werror`. | Test / Inspection   |
| NFR-005 | Portability          | `c/pid.c` shall use standard C99 with zero platform-specific headers so it compiles on Windows (`.dll`), Linux (`.so`), and future embedded targets.                                       | Inspection          |
| NFR-006 | Cost                 | Total infrastructure and hosting cost shall be \$0 using open-source and free-tier services.                                                                                               | Review              |
| NFR-007 | Availability         | Public dashboard shall be accessible over HTTPS at `https://dippi.yudaworks.com` (Streamlit Community Cloud + Cloudflare).                                                                 | Inspection          |

## 3.3. Technical / System Requirements

| ID      | Requirement    | Specification                                                                                    |
| ------- | -------------- | ------------------------------------------------------------------------------------------------ |
| SYS-001 | Python Runtime | `requires-python = ">=3.12"` (local dev: Python 3.14).                                           |
| SYS-002 | C Compiler     | Standard C99 compiler (`gcc` / `clang` on Linux/macOS; MinGW-w64 `gcc` or MSVC `cl` on Windows). |
| SYS-003 | Package Layout | `src/` layout managed with `uv` (`pyproject.toml` + `uv.lock`); C sources in `c/`.               |
| SYS-004 | Local Hardware | Windows PC — Intel Core i7-8750H @ 2.20 GHz, 24 GB RAM, NVIDIA GeForce GTX 1050.                 |

## 3.4. Interface Requirements

- **User Interface:** Streamlit web app with sidebar controls, engine badge, HTML5 `<canvas>`/SVG cart-pole animation, Plotly charts, and expandable educational prompts.
- **C ABI (`c/pid.h`):** Pure C99 struct `PidState` and function `double pid_update(PidState *state, double setpoint, double measured, double dt)` returning control force $F_k$.
- **Python Interface (`pid.py`):** Unified `PIDController` wrapper exposing `.update(setpoint, measured, dt) -> PIDOutput` and `.engine_name -> str`.

## 3.5. Data Requirements

- **Default Physical Parameters (Assumed, configurable in `config.py` / UI):**
  - $M = 1.0\text{ kg}$, $m = 0.1\text{ kg}$, $L = 0.5\text{ m}$ (visual pole length $2L = 1.0\text{ m}$), $g = 9.81\text{ m/s}^2$
  - $\Delta t = 0.01\text{ s}$, $F_{\max} = 50.0\text{ N}$, $I_{\max} = 10.0$
- **State Vector:** `[x, x_dot, theta, theta_dot]` (floats, SI units: m, m/s, rad, rad/s).

---

# 4. Proposed Solution & Design

## 4.1. Solution Overview

Python owns the simulated world (physics, RK4/Euler integration, visualization, UI), while C99 optionally owns the control brain (`pid_update()`), mirroring real-world embedded architectures where the microcontroller executes only the controller against a physical plant.

## 4.2. System Architecture

```mermaid
flowchart LR
    U["User / Browser"] --> UI["app.py (Streamlit UI)"]
    UI --> SIM["simulator.py (Batch & Step Runner)"]
    SIM --> PHYS["physics.py (Pure Python Lagrangian + RK4/Euler)"]
    SIM --> PID["pid.py (PIDController Facade)"]
    PID -.->|"ctypes (if compiled)"| CPID["c/pid.c (C99 Shared Lib)"]
    PID -.->|"fallback"| PYPID["Pure Python PID"]
    SIM --> VIS["visuals.py (HTML5 Canvas + Plotly Charts)"]
    EXP["explanations.py (In-App Education)"] --> UI
    VIS --> UI
```

## 4.3. Component Breakdown

| Component                                   | Description                | Responsibility                                                                              |
| ------------------------------------------- | -------------------------- | ------------------------------------------------------------------------------------------- |
| `src/inverted_pendulum_pid/physics.py`      | Pure-Python plant          | Lagrangian accelerations ($\ddot{\theta}, \ddot{x}$), RK4 and Euler step functions.         |
| `src/inverted_pendulum_pid/pid.py`          | Controller facade          | Loads `c/pid.c` shared library via `ctypes` when present; otherwise runs pure-Python PID.   |
| `c/pid.h`, `c/pid.c`                        | Portable C99 controller    | Standalone `pid_update()` with anti-windup and saturation; reusable on ESP32/Arduino/STM32. |
| `src/inverted_pendulum_pid/simulator.py`    | Simulation loop runner     | Executes batch runs (recording time series) and single-step updates for live mode.          |
| `src/inverted_pendulum_pid/visuals.py`      | Animation & chart builders | Inline HTML5 `<canvas>`/SVG cart-pole (length $2L$, camera follow) and Plotly time-series.  |
| `src/inverted_pendulum_pid/explanations.py` | Educational copy           | Tooltips, cart-drift note, engine badge text, _"Try this experiment"_ prompts.              |
| `src/inverted_pendulum_pid/app.py`          | Streamlit UI               | Sidebar controls, Batch vs. Real-Time radio, layout, state management.                      |

## 4.4. Design Decisions

| ID     | Decision                                                              | Rationale                                                                                                      | Alternatives Considered                     |
| ------ | --------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------- | ------------------------------------------- |
| DD-001 | Keep physics/RK4 in pure Python; port only `pid_update()` to C99      | Matches real embedded hardware where only the controller runs in C; keeps `ctypes` ABI simple. (See ADR-0001.) | Porting RK4 + physics to C as well.         |
| DD-002 | Automatic pure-Python fallback when `.dll`/`.so` is missing           | Prevents Streamlit Community Cloud deployment failures if `gcc` is unavailable. (See ADR-0001.)                | Hard-requiring compiled C binary at import. |
| DD-003 | Default to Batch Simulation + HTML5 `<canvas>` + static Plotly charts | Zero-lag playback and replayable disturbance spikes; Real-Time radio still available for exploration.          | Continuous Streamlit rerun loop only.       |
| DD-004 | Camera-following infinite track                                       | Single-loop PID naturally drifts in $x$; following the cart visualizes drift without aborting runs.            | Hard wall stop or wrap-around.              |

---

# 5. Technology Stack & Resources

| Technology / Tool                 | Version                | Purpose                                                 |
| --------------------------------- | ---------------------- | ------------------------------------------------------- |
| Python                            | `>=3.12` (local: 3.14) | Physics engine, simulator, UI, `ctypes` host            |
| C                                 | C99 (`-std=c99`)       | Portable `pid_update()` module (`c/pid.c`)              |
| `uv`                              | Latest compatible      | Python dependency and lockfile management               |
| `streamlit`                       | Latest compatible      | Interactive web dashboard UI                            |
| `plotly`                          | Latest compatible      | Time-series charts (Angle vs. Setpoint, P/I/D terms)    |
| `pytest` / `pytest-cov`           | Latest compatible      | Unit tests, Python-vs-C parity, coverage reporting      |
| `ruff` / `pyright` / `pre-commit` | Latest compatible      | Linting, formatting, static type checking, commit hooks |

---

# 6. Implementation Plan

## 6.1. Development Phases

| Phase              | Description                                                        | Deliverable                            | Status      |
| ------------------ | ------------------------------------------------------------------ | -------------------------------------- | ----------- |
| 1. Planning        | Brief analysis, discovery interview, Phase 3 approval              | Approved Project Definition Summary    | Completed   |
| 2. Documentation   | PSD, PCS, ADR-0001, README, AGENTS.md, `docs/methodology.md`       | Complete documentation suite           | Completed   |
| 3. Repository Init | Scaffold `src/`, `c/`, `tests/`, `uv`, `ruff`, `pyright`, hooks    | Ready-to-code repo skeleton            | Not Started |
| 4. Core Engine     | Implement `physics.py`, `pid.py` (Python), `simulator.py`          | Working pure-Python simulation core    | Not Started |
| 5. C Bridge        | Implement `c/pid.h`, `c/pid.c`, build script, `ctypes` loader      | Verified Python-vs-C PID parity        | Not Started |
| 6. UI & Visuals    | Implement `explanations.py`, `visuals.py`, `app.py`                | Interactive Batch + Live Streamlit app | Not Started |
| 7. Verify & Deploy | `>85%` coverage, `ruff`/`pyright`, deploy to `dippi.yudaworks.com` | Verified public web app                | Not Started |

## 6.2. Project Structure

```text
inverted-pendulum-pid/
├── c/
│   ├── pid.h
│   ├── pid.c
│   └── build.py              # Optional helper to compile .dll (Windows) / .so (Linux)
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
│   ├── test_physics.py
│   ├── test_pid.py           # Includes Python-vs-C parity when shared lib exists
│   └── test_simulator.py
├── docs/
│   ├── PROJECT_SPECIFICATION.md
│   ├── PROJECT_CODING_STANDARDS.md
│   ├── methodology.md
│   └── adr/
│       └── 0001-pure-python-physics-and-c-pid-bridge.md
├── AGENTS.md
├── SOFTWARE_DEVELOPMENT_GUIDELINES.md
├── README.md
├── LICENSE
├── .pre-commit-config.yaml
├── pyproject.toml
├── uv.lock
└── .gitignore
```

---

# 7. Verification & Validation

## 7.1. Test Plan

| Test ID | Requirement ID  | Test Description                                                                           | Expected Result                                                      | Status  |
| ------- | --------------- | ------------------------------------------------------------------------------------------ | -------------------------------------------------------------------- | ------- |
| TST-001 | FR-001          | Verify decoupled accelerations ($\ddot{\theta}, \ddot{x}$) at upright equilibrium and tilt | Zero acceleration at $\theta=0, \dot{\theta}=0, F=0$; correct signs  | Pending |
| TST-002 | FR-002, NFR-003 | Compare RK4 vs. Euler step accuracy and verify stability at $\Delta t = 0.01\text{ s}$     | RK4 preserves accuracy and does not diverge under default gains      | Pending |
| TST-003 | FR-003          | Verify P, I, D terms, anti-windup clamping ($[-I_{\max}, I_{\max}]$), and force saturation | Outputs match hand-calculated values within `1e-9`                   | Pending |
| TST-004 | FR-004, NFR-002 | Run identical input sequence through pure-Python PID and `c/pid.c` via `ctypes`            | Outputs match within `1e-9`; fallback triggers cleanly if lib absent | Pending |
| TST-005 | NFR-001         | Inspect imports of `physics.py`, `pid.py`, `simulator.py`, `explanations.py`               | Zero `numpy`, `scipy`, `streamlit`, or `plotly` imports              | Pending |
| TST-006 | NFR-004         | Run `uv run pytest --cov=inverted_pendulum_pid`                                            | Line coverage `>85%` on `physics.py` and `pid.py`                    | Pending |

## 7.2. Requirements Traceability

| Requirement ID | Design / Component         | Implementation Reference               | Test ID          |
| -------------- | -------------------------- | -------------------------------------- | ---------------- |
| FR-001, FR-002 | Physics & Integrators      | `physics.py`                           | TST-001, TST-002 |
| FR-003         | Pure-Python PID Controller | `pid.py`                               | TST-003          |
| FR-004         | C99 PID Bridge             | `c/pid.c`, `pid.py`                    | TST-004          |
| FR-005–FR-010  | Simulator, Visuals & UI    | `simulator.py`, `visuals.py`, `app.py` | Inspection       |
| NFR-001        | Zero Heavy Deps            | Core modules                           | TST-005          |
| NFR-004        | Coverage & Quality         | `tests/`                               | TST-006          |

---

# 8. Risks, Assumptions & Constraints

| ID      | Risk                                                      | Probability | Impact | Mitigation Strategy                                                     |
| ------- | --------------------------------------------------------- | ----------- | ------ | ----------------------------------------------------------------------- |
| RSK-001 | Streamlit Cloud lacks `gcc` or fails to compile `c/pid.c` | Medium      | Low    | Automatic graceful fallback to pure-Python `PIDController` + UI badge.  |
| RSK-002 | Real-time Streamlit rerun mode feels choppy in browsers   | Medium      | Low    | Default to **Batch Simulation** with smooth HTML5 `<canvas>` playback.  |
| RSK-003 | Visual pole length mismatches half-length $L$ in physics  | Low         | Medium | Explicitly render full length $2L$ in `visuals.py` and verify visually. |
| RSK-004 | Scope creep past 1–2 day turnaround                       | Medium      | Medium | Keep double pendulum, cascaded $x$-loop, noise, and LQR strictly in v2. |

---

# 9. Limitations & Future Improvements

- **v1 Limitations:** Single-loop PID balances $\theta$ but allows cart position $x$ to drift; no friction, air drag, or sensor noise modeled.
- **v2 Roadmap:** Double inverted pendulum mode, cascaded/dual PID loop ($x$ + $\theta$), friction & sensor noise, LQR comparison, and direct deployment of `c/pid.c` to ESP32/Arduino/STM32.

---

# 10. References & Supporting Materials

- `docs/methodology.md` — Lagrangian derivation, decoupled accelerations, Euler/RK4, and PID safeguards.
- `docs/PROJECT_CODING_STANDARDS.md` — Python 3.12+ and C99/`ctypes` coding conventions.
- `docs/adr/0001-pure-python-physics-and-c-pid-bridge.md` — Hybrid Python + C decision record.

---

# 11. Document Revision History

| Version | Date       | Author    | Description of Changes                                                                                  |
| ------- | ---------- | --------- | ------------------------------------------------------------------------------------------------------- |
| 1.0.0   | 2026-12-28 | Agra Yuda | Initial approved PSD generated from Phase 3 Project Definition Summary.                                 |
| 1.1.0   | 2026-12-28 | Agra Yuda | Added hybrid energy-based Swing-Up + Balance mode (default from $180^\circ$) and `FR-011` per ADR-0002. |

---

**END OF DOCUMENT**
