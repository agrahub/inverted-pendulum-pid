# ARCHITECTURE DECISION RECORD (ADR)

> **ADR Status:** Accepted

---

## Document Control

| Attribute        | Details |
| ---------------- | ------- |
| ADR ID           | ADR-0003 |
| Project ID       | PRJ-004 |
| Project Name     | Inverted Pendulum PID |
| Decision Title   | Adopt the Piddy PID controller core |
| ADR Version      | 1.2.0 |
| Status           | Accepted |
| Author           | Agra Yuda |
| Created Date     | 2026-12-28 |
| Last Updated     | 2026-12-28 |
| Supersedes       | PID behavior described by ADR-0001 |
| Superseded By    | N/A |
| Related ADRs     | ADR-0001, ADR-0002 |

---

# 1. Context & Problem Statement

The project currently carries a purpose-built PID implementation in `pid.py`,
`c/pid.c`, and `c/pid.h`. That controller uses a symmetric integral accumulator
clamp, derivative-on-error only, and an output-only force limit. The Piddy
package is the maintained controller implementation created by the project
owner and already has a verified Python/C99 design intended for both desktop
and embedded use.

Maintaining two different PID algorithms creates avoidable behavioral drift and
makes controller tuning results differ between projects. The simulator should
use Piddy's semantics as its single controller definition while retaining its
existing physics, swing-up logic, and educational P/I/D visualization.

## Decision Drivers

- One authoritative PID algorithm across the Piddy package and this simulator.
- Safe behavior for invalid time steps and non-finite inputs.
- Derivative-on-measurement as the safe default, with textbook derivative-on-error available.
- Configurable derivative filtering and asymmetric actuator limits.
- Exact Python/C99 parity without runtime dependencies or dynamic allocation.
- A stable simulator-facing API and a useful P/I/D chart.

# 2. Decision

## 2.1 Selected Decision

We will replace the project-specific PID implementation with the published
Piddy package:

1. Add Piddy as a runtime dependency and consume its public controller,
   derivative-mode, backend, and `PIDResult` APIs directly.
2. Use `PIDResult(output, p, i, d)` for simulator reporting.
3. Pin Piddy 0.3.0, which packages native Windows x64 and Linux x64 libraries;
   macOS and other unsupported platforms use Piddy's Python backend.
4. Configure the pendulum simulation with Piddy's sign convention
   `error = setpoint - measurement`, default derivative-on-measurement mode,
   `tau = 0`, and the existing symmetric force range represented as
   `out_min=-F_MAX` and `out_max=F_MAX`.
5. Remove the obsolete project-specific `pid.py`, C implementation, and local
   build script; update tests and documentation to describe package ownership.

## 2.2 Decision Rationale

Piddy is the project owner's existing, reusable implementation and already
defines the desired mathematical and cross-language behavior. Its conditional
integration anti-windup prevents further windup while saturated but permits
recovery, and derivative-on-measurement avoids derivative kick on setpoint
steps. The `tau` filter and `out_min`/`out_max` limits are useful capabilities
that the old implementation cannot express.

Using the released package keeps the C99 core and pure-Python fallback under
Piddy's ownership. The simulator reads its P/I/D terms directly from Piddy's
public result without introducing a second controller calculation.

## 2.3 Alternatives Considered

| Alternative | Advantages | Disadvantages | Decision |
| --- | --- | --- | --- |
| Keep the existing project PID | Smallest code change | Continues algorithm duplication and lacks Piddy's features | Rejected |
| Add `piddy` as a PyPI runtime dependency | One maintained implementation and no duplicate C/Python source | Adds a package dependency and relies on its versioned API | Selected |
| Vendor Piddy's Python and C99 core | Keeps source locally visible | Duplicates maintenance and contradicts package reuse | Rejected |
| Copy only Piddy's Python implementation | Easy fallback integration | Splits Python/C parity and source ownership | Rejected |

## 2.4 Supporting Evidence

The adopted source is from the public Piddy repository:
`https://github.com/agrahub/piddy`. Its controller test suite covers analytical
P/I/D behavior, derivative modes and filtering, plant response, anti-windup,
reset repeatability, invalid-input safety, and Python/C parity.

# 3. Consequences

## 3.1 Positive Consequences

- Controller behavior is shared with the Piddy package.
- Setpoint steps do not create derivative kick in the default mode.
- Invalid inputs return the previous safe output instead of raising or producing NaN.
- Output limits can be asymmetric, and anti-windup is conditional rather than a fixed integral clamp.
- The C99 ABI remains allocation-free and portable.

## 3.2 Negative Consequences / Trade-offs

- Existing tuned gains may produce different force signs and transients because
  the error convention changes from `measured - setpoint` to `setpoint - measurement`.
- The simulator currently has no UI controls for `tau`, derivative mode, or
  asymmetric limits; it uses Piddy's safe defaults and symmetric actuator range.
- Piddy 0.2.0 introduced `PIDResult`; the simulator reports P/I/D terms from
  that public result without accessing private package state or maintaining a local adapter.
- Native C99 wheels are available for Windows x64 and Linux x64. macOS and
  unsupported platforms use the package's pure-Python backend.

## 3.3 Risks & Mitigations

| Risk | Potential Impact | Mitigation |
| --- | --- | --- |
| Python/C behavior diverges | Different simulation results by backend | Run parity tests for both derivative modes, filtering, limits, invalid inputs, and reset |
| Existing swing-up handoff is destabilized by sign change | Poor default simulation behavior | Run simulator regression tests and retain the existing force/phase safeguards |
| Shared library is absent or unloadable | Dashboard cannot use C backend | Keep Piddy's pure-Python fallback and show the backend badge |

## 3.4 Impact on Existing Components

`simulator.py` imports `PIDController` from the installed `piddy` package and
records output and P/I/D terms from its `PIDResult`. `app.py` reports Piddy's
backend helper result.
`pyproject.toml` and `uv.lock` declare Piddy. The old `pid.py`, `c/pid.*`, and
local C build script are removed. The physics and UI architecture are otherwise
unchanged.

# 4. Implementation Considerations

## 4.1 Implementation Approach

- Add the published Piddy dependency and use its controller and result APIs.
- Keep simulator integration coverage for controller output and displayed terms;
  package-level algorithm and Python/C parity tests belong to Piddy's repository.
- Update README, PSD, coding standards, and methodology references.

## 4.2 Affected Components

| Component | Expected Changes |
| --- | --- |
| `pyproject.toml`, `uv.lock` | Declare and lock the published Piddy dependency |
| `simulator.py`, `app.py`, `explanations.py` | Consume Piddy API and backend names |
| `tests/test_simulator.py` | Verify controller integration and term reporting |
| Project documentation | Describe Piddy equations, API, limits, and migration |

## 4.3 Dependencies & Requirements

The runtime dependency is `piddy==0.3.0`. The application does not build or
maintain Piddy's C implementation.

## 4.4 Migration / Transition Plan

The migration is performed in one repository change. Existing simulation
configuration continues to use a symmetric force limit of ±50 N, translated to
Piddy's `out_min` and `out_max` parameters. No compatibility alias for the old
`PIDOutput` API is retained because the decision intentionally replaces that
controller contract.

# 5. Validation & Review

## 5.1 Validation Criteria

- Piddy analytical, safety, reset, and parity tests pass.
- The C99 source compiles with `-std=c99 -Wall -Wextra -Werror`.
- The simulator records finite force and P/I/D terms and retains its phase behavior.
- `ruff`, `pyright`, and project coverage checks pass.

## 5.2 Verification Method

Run:

```text
uv run pytest --cov=inverted_pendulum_pid --cov-report=term-missing
uv run ruff check .
uv run pyright
```

Package-level C/Python parity and native wheel loading are tested in Piddy's
own repository. This application verifies its integration with the public API.

## 5.3 Review Conditions

Revisit this decision if Piddy changes its public controller semantics, if the
pendulum needs a controller mode Piddy cannot represent, or if the simulator
becomes a separately packaged application that should depend on a released
Piddy version instead of vendoring its C99 core.

# 6. References & Related Materials

## 6.1 References

1. [Piddy source repository](https://github.com/agrahub/piddy)
2. [Piddy package page](https://pypi.org/project/piddy/)

## 6.2 Related Project Documents

| Document | Relationship |
| --- | --- |
| `docs/PROJECT_SPECIFICATION.md` | Requirements and architecture updated by this decision |
| `docs/PROJECT_CODING_STANDARDS.md` | Python/C99 and testing conventions for the adopted core |
| `docs/methodology.md` | Authoritative pendulum and Piddy control equations |
| `docs/adr/0001-pure-python-physics-and-c-pid-bridge.md` | Historical predecessor decision |

# 7. Revision History

| Version | Date | Author | Description |
| --- | --- | --- | --- |
| 1.0.0 | 2026-12-28 | Agra Yuda | Adopted the Piddy controller core and replaced the project-specific PID implementation. |
| 1.1.0 | 2026-12-28 | Agra Yuda | Updated to Piddy 0.2.0 and consume returned P/I/D terms directly. |
| 1.2.0 | 2026-12-28 | Agra Yuda | Updated to Piddy 0.3.0 native Windows/Linux wheels and documented platform fallback. |
| 1.3.0 | 2026-12-28 | Agra Yuda | Bumped the application project version to 0.2.0. |

---

**END OF DOCUMENT**
