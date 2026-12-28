# ARCHITECTURE DECISION RECORD (ADR)

> **Document purpose:** Record, explain, and preserve significant architectural and technical decisions made during a project's lifecycle.
>
> **Reference:** Michael Nygard's Architecture Decision Record (ADR) format.
>
> **ADR Status:** Accepted

---

## Document Control

| Attribute      | Details                                                        |
| -------------- | -------------------------------------------------------------- |
| ADR ID         | ADR-0002                                                       |
| Project ID     | PRJ-004                                                        |
| Project Name   | Inverted Pendulum PID                                          |
| Decision Title | Hybrid Energy-Based Swing-Up with Existing C99 PID Catch Loop  |
| ADR Version    | 1.0.0                                                          |
| Status         | Accepted                                                       |
| Author         | Agra Yuda                                                      |
| Created Date   | 2026-12-28                                                     |
| Last Updated   | 2026-12-28                                                     |
| Supersedes     | N/A                                                            |
| Superseded By  | N/A                                                            |
| Related ADRs   | ADR-0001                                                       |

---

# 1. Context & Problem Statement

## 1.1. Background

Following initial implementation of the single inverted pendulum simulator (`physics.py`, `pid.py`, `c/pid.c`), the application stabilized small initial tilts around upright ($\theta_0 \approx \pm 8^\circ$). However, the desired primary learning and portfolio demonstration starts the pole **hanging straight down ($\theta_0 = 180^\circ$)** and watches the cart actively swing it up and catch it upright.

## 1.2. Problem Statement

A single discrete PID loop around $\theta = 0$ cannot swing a pendulum up from $\theta = \pi$; feeding large errors into a linear PID pushes the cart in one direction and drags the pole sideways instead of pumping energy across the bottom dead center.

## 1.3. Decision Drivers

- Preserve the existing Lagrangian physics engine (`physics.py`) and portable C99 `pid_update()` bridge (`c/pid.c`) without rewrites.
- Keep the simulator pure-Python with zero heavy scientific dependencies (`numpy`/`scipy`).
- Clearly visualize the swing-up-to-balance handoff for learners and recruiters.
- Keep the default experience impressive while preserving the simple "Balance Only" mode for basic PID tuning.

---

# 2. Decision

## 2.1. Proposed / Selected Decision

We will adopt a **two-stage hybrid controller** as the default mode (**Swing-Up + Balance**, starting at $\theta_0 = 180^\circ$): an **energy-based swing-up law** pumps mechanical energy until the wrapped pole angle enters a catch window ($|\theta_{\text{wrap}}| < 25^\circ$), at which point the controller resets once and hands control to the existing **PIDController** (C99 via `ctypes` or pure-Python fallback). **Balance Only** remains selectable in the UI.

## 2.2. Decision Rationale

- **Zero changes to `physics.py` and `c/pid.c`:** The nonlinear Lagrangian equations already handle $\theta = \pi$ accurately, and the C99 PID loop remains focused solely on upright stabilization.
- **Classic textbook control architecture:** Energy-based swing-up + linear catch is the standard approach used on physical cart-pole hardware.
- **Minimal code footprint:** Only `simulator.py`, `visuals.py`, `explanations.py`, and `app.py` need targeted updates.

## 2.3. Alternatives Considered

| Alternative                                    | Advantages                                                         | Disadvantages                                                                      | Reason for Selection / Rejection                                                |
| ---------------------------------------------- | ------------------------------------------------------------------ | ---------------------------------------------------------------------------------- | ------------------------------------------------------------------------------- |
| **Energy-based swing-up + PID catch (hybrid)** | Classic, reliable, zero changes to `physics.py`/`c/pid.c`, clear. | Needs one extra gain ($k_e$) and a catch threshold ($\theta_{\text{catch}}$).      | **Selected** — best fit for learning, portfolio impact, and minimal diff.       |
| **Single PID from $180^\circ$**                | No mode switching logic.                                           | Fails physically to swing up a hanging uniform rod without external pumping.       | **Rejected** — cannot achieve reliable swing-up.                                |
| **Full trajectory optimization / LQR / MPC**   | Globally optimal swing-up path.                                    | Requires heavy math/optimization libraries (`scipy`/matrix solvers), out of scope. | **Rejected** — violates minimal-dependency goal (deferred LQR note remains v2). |

## 2.4. Supporting Evidence

- Using uniform-rod pivot inertia $I_{\text{pivot}} = \frac{4}{3}mL^2$, the energy difference $(E - E_{\text{target}})$ vanishes cleanly at upright equilibrium ($\theta = 0, \dot{\theta} = 0$).

---

# 3. Consequences

## 3.1. Positive Consequences

- Dramatic, realistic swing-up-to-balance demo right on page load at $\theta_0 = 180^\circ$.
- Zero breaking changes to the C99 `pid.c` ABI or pure-Python physics engine.
- Both "Swing-Up + Balance" and "Balance Only" modes are available for side-by-side learning.

## 3.2. Negative Consequences / Trade-offs

- Adds one extra tuning parameter (energy gain $k_e$) and a mode-switching threshold.
- Canvas track position must sit near vertical center (`h * 0.50`) so the hanging pole is never clipped.

## 3.3. Risks & Mitigations

| Risk                                                  | Potential Impact                                             | Mitigation Strategy                                                          |
| ----------------------------------------------------- | ------------------------------------------------------------ | ---------------------------------------------------------------------------- |
| Integrator spike during handoff from swing-up to PID  | Sudden force jerk when entering $|\theta| < \theta_{\text{catch}}$. | Call `controller.reset()` once on every `swing_up -> balance` transition.    |
| Hanging pole clipped at bottom of HTML5 canvas        | Pole tip disappears below the viewport at $\theta = 180^\circ$. | Center the track rail vertically (`trackY = h * 0.50`) in `visuals.py`.      |
| Multi-turn spins producing $360^\circ$ error spikes   | PID saturates in the wrong direction after a full loop.      | Wrap angle to $[-\pi, \pi]$ via `atan2(sin(theta), cos(theta))` before PID.  |

## 3.4. Impact on Existing Components

- `physics.py`, `pid.py`, `c/pid.h`, `c/pid.c`: **Unchanged.**
- `simulator.py`: Add angle wrapping, energy calculation, swing-up law, and per-frame `mode` field.
- `visuals.py`: Center track rail vertically to show hanging pole cleanly.
- `app.py`: Default to Swing-Up + Balance at $\theta_0 = 180^\circ$ with `[-180, 180]` slider and $k_e$ control.

---

# 4. Implementation Considerations

## 4.1. Implementation Approach

1. Update `docs/methodology.md`, `docs/PROJECT_SPECIFICATION.md`, `README.md`, and add this ADR.
2. Add `wrap_angle`, `pole_energy`, `swing_up_force`, and `mode` tracking to `simulator.py` + unit tests.
3. Adjust canvas `trackY` in `visuals.py`.
4. Update `app.py` and `explanations.py` defaults and tooltips.

## 4.2. Affected Components

| Component                                   | Expected Changes                                                             |
| ------------------------------------------- | ---------------------------------------------------------------------------- |
| `src/inverted_pendulum_pid/simulator.py`    | Energy-based swing-up helper, angle wrapping, `mode` field on frame.         |
| `src/inverted_pendulum_pid/visuals.py`      | Center track vertically (`0.50 * h`) so hanging pole is visible.             |
| `src/inverted_pendulum_pid/explanations.py` | Fix LaTeX newlines; add swing-up explanation and experiment prompt.          |
| `src/inverted_pendulum_pid/app.py`          | Mode selector (Swing-Up + Balance default), `[-180, 180]` tilt, $k_e$ slider.|

## 4.3. Dependencies & Requirements

No new dependencies required (uses existing Python standard library `math`).

## 4.4. Migration / Transition Plan

Keep "Balance Only" selectable in the sidebar so existing tuning workflows remain available.

---

# 5. Validation & Review

## 5.1. Validation Criteria

- Starting at $\theta_0 = 180^\circ$ (with small initial velocity or kick), the hybrid controller swings the pole into $|\theta_{\text{wrap}}| < 25^\circ$, resets the PID once, and stabilizes upright.
- `Balance Only` mode continues to pass all existing tests.

## 5.2. Verification Method

- Unit tests in `tests/test_simulator.py` for `wrap_angle`, `swing_up_force`, and `swing_up -> balance` transition.
- Visual inspection in Streamlit batch playback and live mode.

## 5.3. Review Conditions

Revisit if v2 introduces cascaded cart-position control ($x$-hold) during swing-up or LQR/MPC comparison.

---

# 6. References & Related Materials

## 6.1. References

1. Åström, K. J., & Furuta, K. (2000). *Swinging up a pendulum by energy control*. Automatica, 36(2), 287–295.
2. Michael Nygard, *Documenting Architecture Decisions*.

## 6.2. Related Project Documents

| Document                 | Reference                                            | Relationship                                            |
| ------------------------ | ---------------------------------------------------- | ------------------------------------------------------- |
| Project Specification    | `docs/PROJECT_SPECIFICATION.md`                      | Documents `FR-011` and updated `FR-008` slider ranges.  |
| Methodology              | `docs/methodology.md`                                | Section 7 defines the exact swing-up equations.         |
| Related ADR              | `docs/adr/0001-pure-python-physics-and-c-pid-bridge.md` | Preserves the pure-Python + C99 PID architecture.       |

---

# 7. Revision History

| Version | Date       | Author    | Description of Changes                                          |
| ------- | ---------- | --------- | --------------------------------------------------------------- |
| 1.0.0   | 2026-12-28 | Agra Yuda | Initial ADR for hybrid energy-based swing-up + PID handoff.     |

---

**END OF DOCUMENT**