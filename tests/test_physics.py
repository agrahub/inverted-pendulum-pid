"""Unit tests for pure-Python inverted pendulum physics and integrators."""

from __future__ import annotations

import math

import pytest

from inverted_pendulum_pid.physics import (
    PendulumParams,
    PendulumState,
    compute_accelerations,
    state_derivative,
    step_euler,
    step_rk4,
    step_state,
)


def test_params_validation_rejects_non_positive() -> None:
    with pytest.raises(ValueError, match="cart_mass"):
        PendulumParams(cart_mass=0.0)
    with pytest.raises(ValueError, match="pole_mass"):
        PendulumParams(pole_mass=-0.1)
    with pytest.raises(ValueError, match="pole_half_length"):
        PendulumParams(pole_half_length=0.0)
    with pytest.raises(ValueError, match="gravity"):
        PendulumParams(gravity=-9.81)


def test_upright_equilibrium_has_zero_acceleration() -> None:
    params = PendulumParams()
    state = PendulumState(x=1.5, x_dot=0.0, theta=0.0, theta_dot=0.0)

    x_ddot, theta_ddot = compute_accelerations(state, force=0.0, params=params)
    assert math.isclose(x_ddot, 0.0, abs_tol=1e-12)
    assert math.isclose(theta_ddot, 0.0, abs_tol=1e-12)


def test_tilt_right_accelerates_pole_clockwise_under_gravity() -> None:
    params = PendulumParams()
    state = PendulumState(theta=0.2)

    x_ddot, theta_ddot = compute_accelerations(state, force=0.0, params=params)
    assert theta_ddot > 0.0
    assert x_ddot < 0.0


def test_positive_force_pushes_cart_right_and_tilts_pole_left() -> None:
    params = PendulumParams()
    state = PendulumState(theta=0.0, theta_dot=0.0)

    x_ddot, theta_ddot = compute_accelerations(state, force=10.0, params=params)
    assert x_ddot > 0.0
    assert theta_ddot < 0.0


def test_state_derivative_maps_velocities_and_accelerations() -> None:
    params = PendulumParams()
    state = PendulumState(x=0.0, x_dot=1.2, theta=0.1, theta_dot=-0.5)

    deriv = state_derivative(state, force=2.0, params=params)
    x_ddot, theta_ddot = compute_accelerations(state, force=2.0, params=params)
    assert math.isclose(deriv.x, 1.2, abs_tol=1e-12)
    assert math.isclose(deriv.theta, -0.5, abs_tol=1e-12)
    assert math.isclose(deriv.x_dot, x_ddot, abs_tol=1e-12)
    assert math.isclose(deriv.theta_dot, theta_ddot, abs_tol=1e-12)


def test_step_rejects_non_positive_dt() -> None:
    params = PendulumParams()
    state = PendulumState()
    with pytest.raises(ValueError, match="dt"):
        step_euler(state, force=0.0, dt=0.0, params=params)
    with pytest.raises(ValueError, match="dt"):
        step_rk4(state, force=0.0, dt=-0.01, params=params)


def test_rk4_conserves_mechanical_energy_better_than_euler() -> None:
    """With F=0, total mechanical energy T + V must stay nearly constant."""
    params = PendulumParams()
    m = params.pole_mass
    M = params.cart_mass
    L = params.pole_half_length
    g = params.gravity

    def total_energy(s: PendulumState) -> float:
        kinetic = (
            0.5 * (M + m) * s.x_dot**2
            + m * L * s.x_dot * s.theta_dot * math.cos(s.theta)
            + (2.0 / 3.0) * m * L**2 * s.theta_dot**2
        )
        potential = m * g * L * math.cos(s.theta)
        return kinetic + potential

    initial = PendulumState(theta=0.4)
    e0 = total_energy(initial)

    s_rk4 = initial
    s_euler = initial
    dt = 0.01
    for _ in range(200):
        s_rk4 = step_rk4(s_rk4, force=0.0, dt=dt, params=params)
        s_euler = step_euler(s_euler, force=0.0, dt=dt, params=params)

    rk4_drift = abs(total_energy(s_rk4) - e0)
    euler_drift = abs(total_energy(s_euler) - e0)
    assert rk4_drift < 1e-6
    assert rk4_drift < euler_drift


def test_step_state_dispatch_and_invalid_integrator() -> None:
    params = PendulumParams()
    state = PendulumState(theta=0.1)

    s_rk4 = step_state(state, force=1.0, dt=0.01, params=params, integrator="rk4")
    s_euler = step_state(state, force=1.0, dt=0.01, params=params, integrator="euler")
    assert s_rk4 == step_rk4(state, force=1.0, dt=0.01, params=params)
    assert s_euler == step_euler(state, force=1.0, dt=0.01, params=params)

    with pytest.raises(ValueError, match="Unsupported integrator"):
        step_state(state, force=1.0, dt=0.01, params=params, integrator="verlet")  # type: ignore[arg-type]
