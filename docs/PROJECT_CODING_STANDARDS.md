# PROJECT CODING STANDARDS

## 1. Document Control

| Field            | Description              |
| ---------------- | ------------------------ |
| Document Name    | Project Coding Standards |
| Project Name     | Inverted Pendulum PID    |
| Document Version | 1.0.0                    |
| Status           | Approved                 |
| Last Updated     | 2026-12-28               |
| Maintained By    | Agra Yuda                |

## 2. Purpose and Scope

### 2.1 Purpose

Defines project-specific coding conventions for the Python simulation/UI codebase and its integration with the published `piddy` package.

### 2.2 Applicability

Applies to `src/inverted_pendulum_pid/`, `c/`, `tests/`, and configuration files.

### 2.3 Relationship with Other Documents

| Document                             | Responsibility                                  |
| ------------------------------------ | ----------------------------------------------- |
| `AGENTS.md`                          | Instructions and workflow for AI coding agents. |
| `SOFTWARE_DEVELOPMENT_GUIDELINES.md` | General software engineering principles.        |
| `docs/PROJECT_SPECIFICATION.md`      | Project requirements and specifications.        |
| `docs/methodology.md`                | Mathematical derivations and equations.         |
| `README.md`                          | Project overview, setup, and usage.             |
| `docs/adr/`                          | Architectural and technical decision records.   |

## 3. General Coding Conventions

### 3.1 Naming Conventions

| Element           | Python Convention  | C99 Convention        | Example                                |
| ----------------- | ------------------ | --------------------- | -------------------------------------- |
| Variables         | `snake_case`       | `snake_case`          | `theta_dot`, `prev_error`              |
| Constants         | `UPPER_SNAKE_CASE` | `UPPER_SNAKE_CASE`    | `DEFAULT_GRAVITY`, `PID_DEFAULT_LIMIT` |
| Functions         | `snake_case`       | `snake_case`          | `compute_accelerations`, `pid_update`  |
| Classes / Structs | `PascalCase`       | `snake_case_t`        | `PIDController`, `pid_ctrl_t`          |
| Files / Modules   | `snake_case.py`    | `snake_case.c` / `.h` | `physics.py`, `pid.c`, `pid.h`         |

### 3.2 Formatting and Style

- **Python:** Enforced by **`ruff`** in `pyproject.toml` (4 spaces, max line length 88, double quotes, sorted imports via rule set `I`).
- **C99:** 4-space indentation, explicit braces on all `if`/`for`/`while` blocks, max line length 100, header include guards (`#ifndef PID_H` / `#define PID_H`).

## 4. Language-Specific Standards

### 4.1 Python

- **Version:** `requires-python = ">=3.12"` (local dev: Python 3.14).
- **Dependencies:** Core simulation modules MUST avoid heavy scientific and UI packages. `piddy` is the explicit controller dependency.
- **Type Annotations:** Explicit type annotations on all public functions and dataclasses (`@dataclass(frozen=True)` for immutable state snapshots and outputs).
- **Quality Tools:** `ruff check`, `ruff format`, `pyright`, and mandatory `pre-commit` hooks (`.pre-commit-config.yaml`).

### 4.2 Piddy Package Integration

- Declare `piddy` in `pyproject.toml` and keep `uv.lock` synchronized with `uv add`.
- Use the package's public `PIDController`, `DerivMode`, and backend helper APIs. Do not duplicate the package's Python or C implementation in this repository.
- Preserve package semantics: `error = setpoint - measurement`, derivative-on-measurement by default, optional filtering via `tau`, conditional integration anti-windup, and `[out_min, out_max]` saturation.
- Consume `PIDResult.output`, `.p`, `.i`, and `.d` from Piddy 0.3.0 directly; do not add a local controller adapter.
- Rely on the Piddy wheel's native C99 backend on Windows x64 and Linux x64. Piddy supplies its pure-Python backend on macOS and other unsupported platforms; this project must not build or copy the Piddy C library.

## 5. Framework and Library Conventions

- **`streamlit`:** Confined strictly to `app.py`. Avoid importing `streamlit` inside physics, PID, simulator, or explanation modules.
- **`plotly` & HTML5 `<canvas>`:** Confined strictly to `visuals.py`. Render the pendulum pole at full physical length **`2 * L`** so visuals match the half-length $L$ math in `docs/methodology.md`.

## 6. Testing Code Conventions

- Test directory: `tests/` (`test_physics.py`, `test_simulator.py`). PID algorithm tests are maintained by the Piddy package.
- Verify floating-point accuracy using `math.isclose(..., abs_tol=1e-9)` or `pytest.approx`.
- Run coverage with `uv run pytest --cov=inverted_pendulum_pid --cov-report=term-missing` (target `>85%` on `physics.py` and `simulator.py`).

## 7. Project-Specific Implementation Restrictions

- Do not introduce `numpy`, `scipy`, `mujoco`, or `gymnasium`.
- Do not use raw `pip` or `venv` commands; use `uv` exclusively.
- Do not duplicate or vendor Piddy's C source in this repository.

## 8. Document Revision History

| Version | Date       | Changes                                                | Author    |
| ------- | ---------- | ------------------------------------------------------ | --------- |
| 1.0.0   | 2026-12-28 | Initial standards covering Python 3.12+ and C99/ctypes | Agra Yuda |
