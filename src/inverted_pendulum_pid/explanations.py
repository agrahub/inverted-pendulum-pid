"""Educational copy, tooltips, and experiment prompts for the Streamlit UI."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ExperimentPrompt:
    """Short guided experiment to help learners build PID intuition."""

    title: str
    setup: str
    what_to_watch: str


ENGINE_BADGE_C = "Engine: C (ctypes)"
ENGINE_BADGE_PYTHON = "Engine: Pure Python"

OVERVIEW_BLURB = (
    "Balance a single inverted pendulum on a frictionless cart using a "
    "from-scratch discrete PID controller. Physics and integration (RK4 / "
    "Euler) run in pure Python with zero heavy math libraries; the PID loop "
    "delegates to a portable C99 module via ctypes when compiled."
)

CART_DRIFT_NOTE = (
    "An outer position loop gently leans the pole's target angle "
    "(theta_target) when the cart moves away from 0 m, so the cart balances "
    "the pole and centers itself automatically. Set Pos Kp / Pos Kd to 0 to "
    "observe pure single-loop drift."
)

MATH_SUMMARY_MD = (
    "### Equations of Motion (Uniform Rod, Half-Length $L$)\n"
    r"With state $[x, \dot{x}, \theta, \dot{\theta}]$, "
    r"$s = \sin\theta$, and $c = \cos\theta$:"
    "\n\n"
    r"$$\ddot{\theta} = "
    r"\frac{g s + c\left(\frac{-F - mL\dot{\theta}^2 s}{M+m}\right)}"
    r"{L\left(\frac{4}{3} - \frac{m c^2}{M+m}\right)}$$"
    "\n\n"
    r"$$\ddot{x} = "
    r"\frac{F + mL\left(\dot{\theta}^2 s - \ddot{\theta} c\right)}{M+m}$$"
    "\n\n"
    "### Discrete PID Control Law\n"
    r"Error is defined as $e_k = \theta_k - \theta_{\text{target}}$ so that "
    r"tilting right ($\theta > 0$) produces a positive force pushing the cart "
    "right:\n\n"
    r"$$F_k = K_p e_k + K_i \sum e_j \Delta t + "
    r"K_d \frac{e_k - e_{k-1}}{\Delta t}$$"
)

TOOLTIPS: dict[str, str] = {
    "kp": (
        "Proportional gain: pushes harder the further the pole tilts from "
        "upright. Too low and it falls; too high and it oscillates."
    ),
    "ki": (
        "Integral gain: accumulates past error over time to fight persistent "
        "offset. Clamped to [-I_max, I_max] to prevent integral windup."
    ),
    "kd": (
        "Derivative gain: reacts to how fast the angle error is changing, "
        "acting like a damper to reduce overshoot and oscillations."
    ),
    "integrator": (
        "RK4 evaluates derivatives 4 times per step for high accuracy and "
        "energy conservation; Euler is simpler but drifts faster."
    ),
    "disturbance": (
        "Applies a brief horizontal force impulse to the cart mid-run so you "
        "can inspect how the P, I, and D terms reject an external push."
    ),
    "control_mode": (
        "Swing-Up + Balance starts from hanging down using an energy-based "
        "swing-up law, then hands off to PID inside the catch window."
    ),
    "swing_up_gain": (
        "Energy-pumping gain (k_e): controls how aggressively the cart rocks "
        "the pole to reach upright energy before the PID catches it."
    ),
}

EXPERIMENTS: tuple[ExperimentPrompt, ...] = (
    ExperimentPrompt(
        title="Pure Oscillation (D = 0)",
        setup="Set Kp = 45, Ki = 0, Kd = 0 with a small initial tilt.",
        what_to_watch=(
            "Without derivative damping, the pole swings back and forth "
            "instead of settling smoothly at zero."
        ),
    ),
    ExperimentPrompt(
        title="D-Term Spike on a Push",
        setup="Use Kp = 60, Ki = 0, Kd = 12 and enable a disturbance impulse.",
        what_to_watch=(
            "Look at the P/I/D chart when the impulse hits: the D-term spikes "
            "immediately to oppose the sudden angular velocity."
        ),
    ),
    ExperimentPrompt(
        title="RK4 vs. Euler Accuracy",
        setup="Lower Kd or increase dt slightly, then toggle RK4 vs. Euler.",
        what_to_watch=(
            "Euler adds artificial energy on sharp turns, causing larger "
            "oscillations or instability sooner than RK4."
        ),
    ),
    ExperimentPrompt(
        title="Spot the Cart Drift",
        setup="Keep the pendulum balanced for the full 10 seconds.",
        what_to_watch=(
            "Even when theta settles near 0 rad, the camera-following track "
            "shows the cart position (x) drifting steadily."
        ),
    ),
)


def engine_badge_text(using_c: bool) -> str:
    """Return the UI badge label for the active PID backend."""
    return ENGINE_BADGE_C if using_c else ENGINE_BADGE_PYTHON


def engine_status_note(using_c: bool) -> str:
    """Return a concise caption explaining why the active backend is selected."""
    if using_c:
        return (
            "Running compiled C99 pid_update() via ctypes "
            "(portable to ESP32 / Arduino / STM32)."
        )
    return (
        "Compiled C99 library not found; running the equivalent pure-Python "
        "PID fallback."
    )
