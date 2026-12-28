# ARCHITECTURE DECISION RECORD (ADR)

> **Document purpose:** Record, explain, and preserve significant architectural and technical decisions made during a project's lifecycle.
>
> **Reference:** Michael Nygard's Architecture Decision Record (ADR) format.
>
> **ADR Status:** Accepted

---

## Document Control

| Attribute      | Details                                                 |
| -------------- | ------------------------------------------------------- |
| ADR ID         | ADR-0001                                                |
| Project ID     | PRJ-004                                                 |
| Project Name   | Inverted Pendulum PID                                   |
| Decision Title | Pure-Python Physics Engine with Optional C99 PID Bridge |
| ADR Version    | 1.0.0                                                   |
| Status         | Superseded by ADR-0003                                  |
| Author         | Agra Yuda                                               |
| Created Date   | 2026-12-28                                              |
| Last Updated   | 2026-12-28                                              |
| Supersedes     | N/A                                                     |
| Superseded By  | ADR-0003                                                |
| Related ADRs   | ADR-0003                                                |

---

# 1. Context & Problem Statement

## 1.1. Background

**Inverted Pendulum PID** (`inverted-pendulum-pid`) is a minimal-dependency, first-principles single inverted pendulum (cart-pole) simulator and interactive PID dashboard hosted publicly on Streamlit Community Cloud (`https://dippi.yudaworks.com`). Its dual goal is to teach PID control and Lagrangian rigid-body dynamics from scratch while serving as a portfolio bridge toward future embedded C/C++ firmware projects (ESP32, Arduino, STM32).

## 1.2. Problem Statement

We needed to decide how to split responsibilities between **Python** and **C**—specifically whether the physics/numerical integration loop, the PID controller, or both should be written in C—while ensuring reliable, zero-downtime deployment to Streamlit Community Cloud (Linux) from a Windows development environment within a 1–2 day timeline.

## 1.3. Decision Drivers

- **Educational clarity:** Keep core physics and math transparent and dependency-free (`numpy`/`scipy` excluded).
- **Embedded portability:** Produce reusable control logic that can transfer directly to microcontrollers later.
- **Deployment reliability:** Avoid crashes on Streamlit Community Cloud if a C compiler or shared library is unavailable.
- **Development complexity & timeline:** Fit cleanly within a 1–2 day solo build.
- **Performance:** Support responsive batch simulation and interactive playback at $\Delta t = 0.01\text{ s}$.

---

# 2. Decision

## 2.1. Proposed / Selected Decision

We will keep the **plant physics and numerical integration (RK4 / Euler) in pure Python** (`physics.py`, using only standard library `math`), implement the **discrete PID controller (`pid_update()`) in both pure Python and portable standard C99** (`c/pid.h`, `c/pid.c`) loaded via Python's built-in `ctypes`, and include an **automatic pure-Python fallback** surfaced via a live UI badge (`Engine: C (ctypes)` vs. `Engine: Pure Python`).

## 2.2. Decision Rationale

- **Mirrors real embedded architecture:** On physical hardware (ESP32, Arduino, STM32), the microcontroller executes _only_ the PID controller; the physical world _is_ the plant. Isolating `pid_update()` in C99 makes `c/pid.c` genuinely portable to firmware without carrying simulator code.
- **Simple, low-risk `ctypes` ABI:** Passing a flat `PidState` struct and `double` scalars across `ctypes` avoids array marshaling overhead and keeps the bridge easy to test and debug.
- **Resilient cloud hosting:** If Streamlit Community Cloud lacks `gcc` or a prebuilt `.so` binary, the unified `PIDController` facade falls back transparently to pure Python with zero crash risk.

## 2.3. Alternatives Considered

| Alternative                                                      | Advantages                                                                                         | Disadvantages                                                                                                              | Reason for Selection / Rejection                                                             |
| ---------------------------------------------------------------- | -------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------- |
| **Pure-Python physics + optional C99 `pid_update()` (`ctypes`)** | Mirrors real embedded systems; minimal ABI; safe cloud fallback; demonstrates Python-to-C interop. | Requires maintaining both Python and C99 implementations in sync via parity tests.                                         | **Selected** — best balance of learning, portfolio flex, portability, and deployment safety. |
| **Port physics + RK4 + PID to C**                                | Faster execution for heavy parameter sweeps or chaotic systems.                                    | More `ctypes` boilerplate (arrays/structs) and unnecessary complexity for a single pendulum at $\Delta t = 0.01\text{ s}$. | **Rejected for v1** — may be revisited for the v2 double-pendulum mode.                      |
| **Pure Python only (no C)**                                      | Simplest build and single implementation to maintain.                                              | Misses the embedded firmware bridge and `ctypes` interoperability demonstration.                                           | **Rejected** — does not satisfy the hardware-bridge objective.                               |
| **Use `numpy` / `scipy` / `gymnasium`**                          | Fast, battle-tested solvers out of the box.                                                        | Hides first-principles equations behind black-box APIs and violates minimal-dependency goals.                              | **Rejected** — conflicts with core project motivation.                                       |

## 2.4. Supporting Evidence

- For a single inverted pendulum at fixed timestep $\Delta t = 0.01\text{ s}$ (1,000 steps for a 10-second run), pure Python `math` executes instantaneously for interactive batch simulation.
- Standard C99 (`-std=c99`) with zero dynamic allocation and zero OS-specific headers compiles consistently on Windows (`.dll`), Linux (`.so`), and microcontroller toolchains.

---

# 3. Consequences

## 3.1. Positive Consequences

- `c/pid.c` and `c/pid.h` can be dropped into future ESP32, Arduino, or STM32 projects with no math changes.
- Zero-dependency pure-Python physics engine keeps the Lagrangian equations transparent and readable for learners.
- Automatic fallback guarantees `https://dippi.yudaworks.com` remains operational regardless of cloud C-compiler availability.
- Demonstrates practical Python-to-C (`ctypes`) interoperability and cross-language parity testing.

## 3.2. Negative Consequences / Trade-offs

- Two implementations of `pid_update()` (pure Python and C99) must be kept mathematically identical.
- Local contributors who want to run the C backend need a C99 compiler (`gcc` or `clang`).

## 3.3. Risks & Mitigations

| Risk                                                  | Potential Impact                                             | Mitigation Strategy                                                                                           |
| ----------------------------------------------------- | ------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------- |
| Behavioral drift between pure-Python and C99 PID      | Inconsistent simulation results depending on active backend. | Add mandatory Python-vs-C parity tests in `tests/test_pid.py` asserting tolerance `1e-9`.                     |
| Missing compiler / `.so` on Streamlit Community Cloud | App fails to load C shared library at runtime.               | Catch `OSError` in `pid.py`, fall back to pure Python automatically, and display active backend via UI badge. |
| Windows vs. Linux symbol export mismatch              | `.dll` fails to expose `pid_update` on Windows.              | Guard exports with `#ifdef _WIN32 __declspec(dllexport) #endif` in `c/pid.h`.                                 |

## 3.4. Impact on Existing Components

- `src/inverted_pendulum_pid/pid.py` acts as the single facade exposing `PIDController` and `engine_name`.
- `src/inverted_pendulum_pid/physics.py` remains 100% pure Python stdlib.
- `tests/test_pid.py` validates both backends and cross-language parity when the binary is built.

---

# 4. Implementation Considerations

## 4.1. Implementation Approach

1. Implement and validate the full simulation loop in pure Python first (`physics.py`, `pid.py`, `simulator.py`).
2. Implement `c/pid.h` and `c/pid.c` in strict C99 (`-Wall -Wextra -Werror`, no `malloc`/`free`, explicit `NULL` and `dt <= 0.0` guards).
3. Add a lightweight `c/build.py` helper to compile `.dll` (Windows) or `.so` (Linux/macOS).
4. Wire `ctypes` loading inside `pid.py` with explicit `argtypes`, `restype`, and `ctypes.Structure` mirroring `PidState`.

## 4.2. Affected Components

| Component                          | Expected Changes                                                                |
| ---------------------------------- | ------------------------------------------------------------------------------- |
| `c/pid.h`, `c/pid.c`               | New standalone C99 PID state struct and `pid_update()` function.                |
| `c/build.py`                       | Helper script to compile the shared library for the current OS.                 |
| `src/inverted_pendulum_pid/pid.py` | `PIDController` facade supporting `ctypes` backend + pure-Python fallback.      |
| `src/inverted_pendulum_pid/app.py` | Display active engine badge (`Engine: C (ctypes)` vs. `Engine: Pure Python`).   |
| `tests/test_pid.py`                | Unit tests for pure Python, fallback behavior, and Python-vs-C parity (`1e-9`). |

## 4.3. Dependencies & Requirements

- Python `>=3.12` built-in `ctypes` (zero extra Python packages).
- Optional C99 compiler (`gcc` / `clang` on Linux/macOS; MinGW-w64 `gcc` or MSVC `cl` on Windows).

## 4.4. Migration / Transition Plan

N/A — greenfield project decision adopted prior to implementation.

---

# 5. Validation & Review

## 5.1. Validation Criteria

- Pure-Python and C99 `pid_update()` produce identical P, I, D, and saturated force outputs within `1e-9` across normal, anti-windup, and saturated test sequences.
- Removing the compiled `.dll`/`.so` triggers graceful fallback to pure Python with no uncaught exceptions.
- `c/pid.c` compiles cleanly with `-std=c99 -Wall -Wextra -Werror`.

## 5.2. Verification Method

- Automated `pytest` suite (`tests/test_pid.py`) covering pure-Python logic, fallback path, and `ctypes` parity.
- Compiler verification via `c/build.py` or direct `gcc` invocation.
- Manual inspection of the UI engine badge in Streamlit.

## 5.3. Review Conditions

Revisit this decision if:

- The v2 **double inverted pendulum** or large batch parameter sweeps exceed acceptable pure-Python runtime budgets.
- Project scope shifts to requiring direct C-level simulation on embedded targets.

---

# 6. References & Related Materials

## 6.1. References

1. Michael Nygard, _Documenting Architecture Decisions_ (ADR format).
2. Python Documentation — `ctypes`: A foreign function library for Python (`https://docs.python.org/3/library/ctypes.html`).
3. ISO/IEC 9899:1999 (C99 standard).

## 6.2. Related Project Documents

| Document                 | Reference                          | Relationship                                                                      |
| ------------------------ | ---------------------------------- | --------------------------------------------------------------------------------- |
| Project Specification    | `docs/PROJECT_SPECIFICATION.md`    | Documents `FR-004`, `NFR-001`, `NFR-002`, and `DD-001`/`DD-002`.                  |
| Project Coding Standards | `docs/PROJECT_CODING_STANDARDS.md` | Current package integration conventions are defined there; this ADR records the superseded local bridge. |
| Replacement ADR          | `docs/adr/0003-adopt-piddy-controller-core.md` | Replaces the local PID implementation with the published package dependency. |
| Methodology              | `docs/methodology.md`              | Current Piddy control equations and pendulum derivation. |

---

# 7. Revision History

| Version | Date       | Author    | Description of Changes                         |
| ------- | ---------- | --------- | ---------------------------------------------- |
| 1.0.0   | 2026-12-28 | Agra Yuda | Initial ADR formatted to project ADR template. |

---

**END OF DOCUMENT**
