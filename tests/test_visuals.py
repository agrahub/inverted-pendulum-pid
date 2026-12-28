"""Unit tests for HTML5 canvas and Plotly visualization builders."""

from __future__ import annotations

import math

from inverted_pendulum_pid.simulator import SimulationFrame
from inverted_pendulum_pid.visuals import (
    build_angle_chart,
    build_cart_pole_canvas_html,
    build_pid_terms_chart,
    format_angle_degrees,
)


def _sample_frames() -> list[SimulationFrame]:
    return [
        SimulationFrame(
            time=0.0,
            x=0.0,
            x_dot=0.0,
            theta=0.1,
            theta_dot=0.0,
            setpoint=0.0,
            force=6.0,
            disturbance=0.0,
            p_term=6.0,
            i_term=0.0,
            d_term=0.0,
            error=0.1,
        ),
        SimulationFrame(
            time=0.01,
            x=0.02,
            x_dot=0.1,
            theta=0.09,
            theta_dot=-0.1,
            setpoint=0.0,
            force=4.5,
            disturbance=10.0,
            p_term=5.4,
            i_term=0.01,
            d_term=-0.91,
            error=0.09,
        ),
    ]


def test_build_angle_chart_contains_two_traces() -> None:
    fig = build_angle_chart(_sample_frames())
    assert isinstance(fig.data, tuple)
    assert len(fig.data) == 2
    assert fig.layout.title.text == "Pole Angle vs. Setpoint"


def test_build_pid_terms_chart_contains_four_traces() -> None:
    fig = build_pid_terms_chart(_sample_frames())
    assert isinstance(fig.data, tuple)
    assert len(fig.data) == 4
    assert fig.layout.title.text == "PID Control Effort Breakdown"


def test_canvas_html_uses_full_pole_length_two_l() -> None:
    html = build_cart_pole_canvas_html(_sample_frames(), pole_half_length=0.5)
    assert "const fullLength = 1.000000;" in html
    assert "<canvas" in html
    assert "display: flex;" in html


def test_format_angle_degrees() -> None:
    assert math.isclose(format_angle_degrees(math.pi / 2), 90.0, abs_tol=1e-12)
