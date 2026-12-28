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

Defines project-specific coding conventions for both the **Python** simulation/UI codebase and the **C99** `pid_update()` module (`c/pid.c`) connected via `ctypes`.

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
| Classes / Structs | `PascalCase`       | `PascalCase`          | `PIDController`, `PidState`            |
| Files / Modules   | `snake_case.py`    | `snake_case.c` / `.h` | `physics.py`, `pid.c`, `pid.h`         |

### 3.2 Formatting and Style

- **Python:** Enforced by **`ruff`** in `pyproject.toml` (4 spaces, max line length 88, double quotes, sorted imports via rule set `I`).
- **C99:** 4-space indentation, explicit braces on all `if`/`for`/`while` blocks, max line length 100, header include guards (`#ifndef PID_H` / `#define PID_H`).

## 4. Language-Specific Standards

### 4.1 Python

- **Version:** `requires-python = ">=3.12"` (local dev: Python 3.14).
- **Zero Heavy Math Dependencies:** `physics.py`, `pid.py`, `simulator.py`, and `explanations.py` MUST only use the Python standard library (`math`, `ctypes`, `dataclasses`, `pathlib`, `typing`).
- **Type Annotations:** Explicit type annotations on all public functions and dataclasses (`@dataclass(frozen=True)` for immutable state snapshots and outputs).
- **Quality Tools:** `ruff check`, `ruff format`, `pyright`, and mandatory `pre-commit` hooks (`.pre-commit-config.yaml`).

### 4.2 C (C99 Controller Module)

- **Standard:** Strict ANSI/ISO **C99** (`-std=c99`). No compiler extensions or OS-specific headers in `c/pid.c` or `c/pid.h` so the module stays portable across Windows (`.dll`), Linux (`.so`), and embedded C/C++ firmware.
- **Compiler Warnings:** Must compile cleanly with `-Wall -Wextra -Werror`.
- **Memory & Safety:** Zero dynamic memory allocation (`malloc`/`free`). Caller owns `PidState` memory. Guard against `NULL` pointers and non-positive `dt <= 0.0`.
- **ABI Stability:** Export functions cleanly for Windows DLLs (`#ifdef _WIN32 __declspec(dllexport) #endif`) without breaking Linux/embedded builds.

### 4.3 `ctypes` Bridge Conventions (`pid.py`)

- Always declare explicit `argtypes` and `restype` on loaded C functions.
- Mirror `PidState` field order and types (`ctypes.c_double`) identically to `c/pid.h`.
- Fail gracefully on `OSError` / missing shared library by falling back to the pure-Python `PIDController` implementation—never crash the Streamlit app on import.

## 5. Framework and Library Conventions

- **`streamlit`:** Confined strictly to `app.py`. Avoid importing `streamlit` inside physics, PID, simulator, or explanation modules.
- **`plotly` & HTML5 `<canvas>`:** Confined strictly to `visuals.py`. Render the pendulum pole at full physical length **`2 * L`** so visuals match the half-length $L$ math in `docs/methodology.md`.

## 6. Testing Code Conventions

- Test directory: `tests/` (`test_physics.py`, `test_pid.py`, `test_simulator.py`).
- Verify floating-point accuracy using `math.isclose(..., abs_tol=1e-9)` or `pytest.approx`.
- **Python-vs-C Parity Tests:** `test_pid.py` MUST test both the pure-Python backend and, whenever the compiled shared library is available, assert output parity with `c/pid.c` via `ctypes` within `1e-9`.
- Run coverage with `uv run pytest --cov=inverted_pendulum_pid --cov-report=term-missing` (target `>85%` on `physics.py` and `pid.py`).

## 7. Project-Specific Implementation Restrictions

- Do not introduce `numpy`, `scipy`, `mujoco`, or `gymnasium`.
- Do not use raw `pip` or `venv` commands; use `uv` exclusively.
- Do not commit compiled `.dll` or `.so` binaries unless explicitly required for deployment (prefer building locally or via helper script `c/build.py`).

## 8. Document Revision History

| Version | Date       | Changes                                                | Author    |
| ------- | ---------- | ------------------------------------------------------ | --------- |
| 1.0.0   | 2026-12-28 | Initial standards covering Python 3.12+ and C99/ctypes | Agra Yuda |
