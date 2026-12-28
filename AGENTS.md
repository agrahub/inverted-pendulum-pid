# AGENTS.md

## 1. Project Context

- **Project Name:** Inverted Pendulum PID (`inverted-pendulum-pid`)
- **Project Description:** Minimal-dependency single inverted pendulum (cart-pole) simulator in pure Python with a Streamlit UI and PID control provided by the `piddy` package.
- **Project Specification:** `docs/PROJECT_SPECIFICATION.md`

Before performing significant work, understand the relevant project context and existing implementation.

## 2. Documentation References

| Document                             | When to Consult                                                                             |
| ------------------------------------ | ------------------------------------------------------------------------------------------- |
| `README.md`                          | Understanding the project, installation, configuration, and usage.                          |
| `docs/PROJECT_SPECIFICATION.md`      | Understanding requirements (`FR-*`, `NFR-*`), scope, constraints, and architecture.         |
| `docs/PROJECT_CODING_STANDARDS.md`   | Understanding Python 3.12+, C99, `ctypes`, `ruff`, `pyright`, and `pytest` conventions.     |
| `docs/methodology.md`                | Verifying Lagrangian equations, half-length $L$ conventions, RK4/Euler, and PID safeguards. |
| `docs/adr/`                          | Understanding architectural decisions, including adoption of the `piddy` dependency.        |
| `SOFTWARE_DEVELOPMENT_GUIDELINES.md` | Understanding general software engineering principles.                                      |

## 3. Task Execution Workflow

1. **Understand:** Identify requested outcome, inspect relevant Python (`src/inverted_pendulum_pid/`) and/or C (`c/`) files, and consult applicable docs.
2. **Plan:** Determine affected files and avoid changes outside requested scope.
3. **Implement:** Follow `docs/PROJECT_CODING_STANDARDS.md`. Keep core modules free of `numpy`, `scipy`, `streamlit`, and `plotly`. Use the published `piddy` dependency for PID behavior rather than copying its implementation. Use `uv add` for Python dependencies so `pyproject.toml` and `uv.lock` stay synchronized.
4. **Verify:** Run `uv run pytest --cov=inverted_pendulum_pid --cov-report=term-missing`, `uv run ruff check .`, and `uv run pyright`. Piddy's own repository owns package-level Python/C parity verification.
5. **Report:** Summarize changes, files touched, verification results, and any remaining limitations.

## 4. Change and Operation Boundaries

- Use `uv` for all Python environment, dependency, and execution commands (`uv run`, `uv add`, `uv sync`).
- Do not introduce heavy scientific dependencies (`numpy`, `scipy`, `mujoco`, `gymnasium`).
- Do not pull v2 features (double pendulum, cascaded $x$-loop, noise, LQR) into v1 unrequested.
- Do not commit, push, publish, deploy, or perform destructive operations without explicit authorization.
- Never claim tests or compiler checks passed unless actually executed.

## 5. Completion Criteria

A task is complete when requested changes are implemented, relevant Python/C checks and tests pass, affected documentation is updated, and remaining issues or limitations are reported.
