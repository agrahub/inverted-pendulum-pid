# AGENTS.md

## 1. Project Context

- **Project Name:** Inverted Pendulum PID (`inverted-pendulum-pid`)
- **Project Description:** Minimal-dependency single inverted pendulum (cart-pole) simulator in pure Python with a Streamlit UI and an optional C99 `pid_update()` controller bridged via `ctypes`.
- **Project Specification:** `docs/PROJECT_SPECIFICATION.md`

Before performing significant work, understand the relevant project context and existing implementation.

## 2. Documentation References

| Document                             | When to Consult                                                                             |
| ------------------------------------ | ------------------------------------------------------------------------------------------- |
| `README.md`                          | Understanding the project, installation, configuration, and usage.                          |
| `docs/PROJECT_SPECIFICATION.md`      | Understanding requirements (`FR-*`, `NFR-*`), scope, constraints, and architecture.         |
| `docs/PROJECT_CODING_STANDARDS.md`   | Understanding Python 3.12+, C99, `ctypes`, `ruff`, `pyright`, and `pytest` conventions.     |
| `docs/methodology.md`                | Verifying Lagrangian equations, half-length $L$ conventions, RK4/Euler, and PID safeguards. |
| `docs/adr/`                          | Understanding architectural decisions (pure-Python physics + C99 PID bridge).               |
| `SOFTWARE_DEVELOPMENT_GUIDELINES.md` | Understanding general software engineering principles.                                      |

## 3. Task Execution Workflow

1. **Understand:** Identify requested outcome, inspect relevant Python (`src/inverted_pendulum_pid/`) and/or C (`c/`) files, and consult applicable docs.
2. **Plan:** Determine affected files and avoid changes outside requested scope.
3. **Implement:** Follow `docs/PROJECT_CODING_STANDARDS.md`. Keep core modules free of `numpy`, `scipy`, `streamlit`, and `plotly`. Keep `c/pid.c` strictly C99 with zero dynamic allocation. Use `uv add` for Python dependencies so `pyproject.toml` and `uv.lock` stay synchronized.
4. **Verify:** Run `uv run pytest --cov=inverted_pendulum_pid --cov-report=term-missing`, `uv run ruff check .`, and `uv run pyright`. When modifying `c/pid.c` or `c/pid.h`, recompile with `-std=c99 -Wall -Wextra -Werror` and confirm Python-vs-C parity tests pass.
5. **Report:** Summarize changes, files touched, verification results, and any remaining limitations.

## 4. Change and Operation Boundaries

- Use `uv` for all Python environment, dependency, and execution commands (`uv run`, `uv add`, `uv sync`).
- Do not introduce heavy scientific dependencies (`numpy`, `scipy`, `mujoco`, `gymnasium`).
- Do not pull v2 features (double pendulum, cascaded $x$-loop, noise, LQR) into v1 unrequested.
- Do not commit, push, publish, deploy, or perform destructive operations without explicit authorization.
- Never claim tests or compiler checks passed unless actually executed.

## 5. Completion Criteria

A task is complete when requested changes are implemented, relevant Python/C checks and tests pass, affected documentation is updated, and remaining issues or limitations are reported.
