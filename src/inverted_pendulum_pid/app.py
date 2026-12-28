"""Streamlit UI for the Inverted Pendulum PID simulator."""

from __future__ import annotations

import math
from typing import cast

import streamlit as st

from inverted_pendulum_pid.explanations import (
    CART_DRIFT_NOTE,
    EXPERIMENTS,
    MATH_SUMMARY_MD,
    OVERVIEW_BLURB,
    TOOLTIPS,
    engine_badge_text,
    engine_status_note,
)
from inverted_pendulum_pid.physics import (
    DEFAULT_CART_MASS,
    DEFAULT_POLE_HALF_LENGTH,
    DEFAULT_POLE_MASS,
    IntegratorName,
    PendulumParams,
    PendulumState,
)
from inverted_pendulum_pid.pid import PIDController
from inverted_pendulum_pid.simulator import (
    DEFAULT_DT,
    DEFAULT_DURATION,
    DEFAULT_POS_KD,
    DEFAULT_POS_KP,
    DEFAULT_SWING_UP_GAIN,
    ControlMode,
    SimulationConfig,
    run_batch_simulation,
)
from inverted_pendulum_pid.visuals import (
    build_angle_chart,
    build_cart_pole_canvas_html,
    build_pid_terms_chart,
    format_angle_degrees,
)


def main() -> None:
    """Render the Inverted Pendulum PID Streamlit dashboard."""
    st.set_page_config(
        page_title="Inverted Pendulum PID",
        page_icon="⚖️",
        layout="wide",
    )

    st.title("Inverted Pendulum PID Simulator")
    st.caption(OVERVIEW_BLURB)

    with st.sidebar:
        st.header("Simulation Controls")
        control_mode = cast(
            ControlMode,
            st.radio(
                "Control Mode",
                options=["swing_up_balance", "balance_only"],
                index=0,
                format_func=lambda m: (
                    "Swing-Up + Balance" if m == "swing_up_balance" else "Balance Only"
                ),
                help=TOOLTIPS["control_mode"],
            ),
        )
        swing_up_gain = st.slider(
            "Swing-Up Gain (k_e)",
            5.0,
            60.0,
            DEFAULT_SWING_UP_GAIN,
            1.0,
            help=TOOLTIPS["swing_up_gain"],
            disabled=(control_mode == "balance_only"),
        )
        integrator = cast(
            IntegratorName,
            st.radio(
                "Integrator",
                options=["rk4", "euler"],
                index=0,
                format_func=lambda x: x.upper(),
                help=TOOLTIPS["integrator"],
            ),
        )

        st.subheader("PID Gains")
        pos_kp = st.slider("Cart Position Kp (pos_kp)", 0.0, 0.3, DEFAULT_POS_KP, 0.01)
        pos_kd = st.slider("Cart Velocity Kd (pos_kd)", 0.0, 0.4, DEFAULT_POS_KD, 0.01)
        kp = st.slider("Kp (Proportional)", 0.0, 150.0, 60.0, 1.0, help=TOOLTIPS["kp"])
        ki = st.slider("Ki (Integral)", 0.0, 20.0, 0.0, 0.5, help=TOOLTIPS["ki"])
        kd = st.slider("Kd (Derivative)", 0.0, 40.0, 12.0, 0.5, help=TOOLTIPS["kd"])

        st.subheader("Initial & Physical Params")
        default_tilt = 180.0 if control_mode == "swing_up_balance" else 8.0
        init_deg = st.slider("Initial Tilt (deg)", -180.0, 180.0, default_tilt, 1.0)
        initial_theta = math.radians(init_deg)
        cart_mass = st.slider("Cart Mass M (kg)", 0.2, 5.0, DEFAULT_CART_MASS, 0.1)
        pole_mass = st.slider("Pole Mass m (kg)", 0.05, 1.0, DEFAULT_POLE_MASS, 0.05)
        half_len = st.slider(
            "Pole Half-Length L (m)", 0.2, 1.5, DEFAULT_POLE_HALF_LENGTH, 0.05
        )
        dt = st.select_slider(
            "Timestep dt (s)", options=[0.005, 0.01, 0.02], value=DEFAULT_DT
        )

        st.subheader("Disturbance Impulse")
        dist_force = st.slider(
            "Impulse Force (N)", -40.0, 40.0, 15.0, 1.0, help=TOOLTIPS["disturbance"]
        )

    params = PendulumParams(
        cart_mass=cart_mass,
        pole_mass=pole_mass,
        pole_half_length=half_len,
    )
    controller = PIDController(kp=kp, ki=ki, kd=kd, prefer_c=True)
    badge = engine_badge_text(controller.using_c)

    badge_col, note_col = st.columns([1, 3])
    with badge_col:
        if controller.using_c:
            st.success(badge)
        else:
            st.info(badge)
    with note_col:
        st.caption(engine_status_note(controller.using_c))

    _render_batch_mode(
        params=params,
        controller=controller,
        initial_theta=initial_theta,
        dt=dt,
        integrator=integrator,
        dist_force=dist_force,
        control_mode=control_mode,
        swing_up_gain=swing_up_gain,
        pos_kp=pos_kp,
        pos_kd=pos_kd,
    )

    st.info(CART_DRIFT_NOTE)

    with st.expander("Try These Experiments"):
        for exp in EXPERIMENTS:
            st.markdown(f"**{exp.title}** — {exp.setup} *{exp.what_to_watch}*")

    with st.expander("Mathematical Background (Summary)"):
        st.markdown(MATH_SUMMARY_MD)


def _render_batch_mode(
    *,
    params: PendulumParams,
    controller: PIDController,
    initial_theta: float,
    dt: float,
    integrator: IntegratorName,
    dist_force: float,
    control_mode: ControlMode,
    swing_up_gain: float,
    pos_kp: float,
    pos_kd: float,
) -> None:
    """Compute and display a full batch simulation with smooth canvas playback."""
    ctrl_col1, ctrl_col2, ctrl_col3 = st.columns([1, 1, 1])
    with ctrl_col1:
        duration = st.slider("Duration (s)", 2.0, 20.0, DEFAULT_DURATION, 1.0)
    with ctrl_col2:
        enable_dist = st.checkbox("Apply Disturbance Mid-Run", value=False)
    with ctrl_col3:
        dist_time = st.slider(
            "Disturbance Time (s)",
            0.5,
            max(1.0, duration - 0.5),
            min(3.0, duration * 0.35),
            0.5,
            disabled=not enable_dist,
        )

    config = SimulationConfig(
        dt=dt,
        duration=duration,
        integrator=integrator,
        control_mode=control_mode,
        swing_up_gain=swing_up_gain,
        pos_kp=pos_kp,
        pos_kd=pos_kd,
    )
    frames = run_batch_simulation(
        initial_state=PendulumState(theta=initial_theta),
        controller=controller,
        params=params,
        config=config,
        disturbance_time=dist_time if enable_dist else None,
        disturbance_force=dist_force if enable_dist else 0.0,
    )

    final_frame = frames[-1]
    max_abs_theta = max(abs(f.theta) for f in frames)
    m1, m2, m3, m4 = st.columns(4)
    m1.metric("Final Angle", f"{format_angle_degrees(final_frame.theta):.2f}°")
    m2.metric("Peak |Angle|", f"{format_angle_degrees(max_abs_theta):.2f}°")
    m3.metric("Final Cart Position", f"{final_frame.x:.2f} m")
    m4.metric("Final Phase", final_frame.mode.replace("_", " ").title())

    canvas_html = build_cart_pole_canvas_html(
        frames, pole_half_length=params.pole_half_length
    )
    st.iframe(canvas_html, height=355)

    c1, c2 = st.columns(2)
    with c1:
        st.plotly_chart(build_angle_chart(frames), width="stretch")
    with c2:
        st.plotly_chart(build_pid_terms_chart(frames), width="stretch")


if __name__ == "__main__":
    main()
