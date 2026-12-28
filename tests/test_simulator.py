"""Unit tests for the closed-loop simulation runner."""

from __future__ import annotations

import math

import pytest

from inverted_pendulum_pid.physics import PendulumParams, PendulumState
from inverted_pendulum_pid.pid import PIDController
from inverted_pendulum_pid.simulator import (
    SimulationConfig,
    run_batch_simulation,
    step_simulation,
    wrap_angle,
)


def test_simulation_config_rejects_non_positive_values() -> None:
    with pytest.raises(ValueError, match="dt"):
        SimulationConfig(dt=0.0)
    with pytest.raises(ValueError, match="duration"):
        SimulationConfig(duration=-1.0)


def test_step_simulation_rejects_non_positive_dt() -> None:
    ctrl = PIDController(kp=40.0, prefer_c=False)
    params = PendulumParams()
    with pytest.raises(ValueError, match="dt"):
        step_simulation(
            state=PendulumState(),
            controller=ctrl,
            params=params,
            time=0.0,
            dt=0.0,
        )


def test_batch_simulation_length_and_time_progression() -> None:
    ctrl = PIDController(kp=50.0, ki=0.0, kd=10.0, prefer_c=False)
    params = PendulumParams()
    config = SimulationConfig(dt=0.01, duration=1.0)

    frames = run_batch_simulation(
        initial_state=PendulumState(theta=0.1),
        controller=ctrl,
        params=params,
        config=config,
    )
    assert len(frames) == 100
    assert math.isclose(frames[0].time, 0.0, abs_tol=1e-12)
    assert math.isclose(frames[-1].time, 0.99, abs_tol=1e-9)
    assert math.isclose(frames[0].theta, 0.1, abs_tol=1e-12)


def test_batch_simulation_stabilizes_upright_pendulum() -> None:
    ctrl = PIDController(
        kp=60.0,
        ki=0.0,
        kd=12.0,
        i_limit=10.0,
        out_limit=50.0,
        prefer_c=False,
    )
    params = PendulumParams()
    config = SimulationConfig(
        dt=0.01,
        duration=5.0,
        integrator="rk4",
        control_mode="balance_only",
        pos_kp=0.0,
        pos_kd=0.0,
    )

    frames = run_batch_simulation(
        initial_state=PendulumState(theta=0.15),
        controller=ctrl,
        params=params,
        config=config,
    )
    assert abs(frames[-1].theta) < 0.05


def test_batch_simulation_applies_disturbance_window() -> None:
    ctrl = PIDController(kp=60.0, ki=0.0, kd=12.0, prefer_c=False)
    params = PendulumParams()
    config = SimulationConfig(dt=0.01, duration=0.5)

    frames = run_batch_simulation(
        initial_state=PendulumState(theta=0.0),
        controller=ctrl,
        params=params,
        config=config,
        disturbance_time=0.10,
        disturbance_force=15.0,
        disturbance_duration=0.05,
    )
    active = [f for f in frames if f.disturbance != 0.0]
    assert len(active) == 5
    assert all(math.isclose(f.disturbance, 15.0, abs_tol=1e-12) for f in active)


def test_wrap_angle_bounds_to_pi() -> None:
    assert math.isclose(wrap_angle(3.0 * math.pi), math.pi, abs_tol=1e-12)
    assert math.isclose(wrap_angle(-3.0 * math.pi), -math.pi, abs_tol=1e-12)
    assert math.isclose(wrap_angle(2.5 * math.pi), 0.5 * math.pi, abs_tol=1e-12)


def test_swing_up_starts_in_swing_up_mode_and_pumps_energy() -> None:
    ctrl = PIDController(kp=60.0, ki=0.0, kd=12.0, prefer_c=False)
    params = PendulumParams()
    config = SimulationConfig(
        dt=0.01,
        duration=2.0,
        control_mode="swing_up_balance",
        swing_up_gain=25.0,
    )

    frames = run_batch_simulation(
        initial_state=PendulumState(theta=math.pi),
        controller=ctrl,
        params=params,
        config=config,
    )
    assert frames[0].mode == "swing_up"
    assert max(abs(f.force) for f in frames) > 0.0
