"""Pure-Python single inverted pendulum (cart-pole) physics and integrators.

Implements the coupled Lagrangian equations of motion for a uniform rod of
half-length ``L`` (moment of inertia ``I_cm = (1/3) * m * L^2``) on a
frictionless cart, as derived in ``docs/methodology.md``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

IntegratorName = Literal["rk4", "euler"]

DEFAULT_CART_MASS = 1.0  # kg (M)
DEFAULT_POLE_MASS = 0.1  # kg (m)
DEFAULT_POLE_HALF_LENGTH = 0.5  # m (L; full visual length is 2 * L)
DEFAULT_GRAVITY = 9.81  # m/s^2 (g)


@dataclass(frozen=True)
class PendulumParams:
    """Physical parameters for the cart-pole system."""

    cart_mass: float = DEFAULT_CART_MASS
    pole_mass: float = DEFAULT_POLE_MASS
    pole_half_length: float = DEFAULT_POLE_HALF_LENGTH
    gravity: float = DEFAULT_GRAVITY

    def __post_init__(self) -> None:
        if self.cart_mass <= 0.0:
            raise ValueError("cart_mass must be positive.")
        if self.pole_mass <= 0.0:
            raise ValueError("pole_mass must be positive.")
        if self.pole_half_length <= 0.0:
            raise ValueError("pole_half_length must be positive.")
        if self.gravity <= 0.0:
            raise ValueError("gravity must be positive.")


@dataclass(frozen=True)
class PendulumState:
    """State vector [x, x_dot, theta, theta_dot] in SI units.

    ``theta = 0.0`` corresponds to the pole balanced straight up.
    """

    x: float = 0.0
    x_dot: float = 0.0
    theta: float = 0.0
    theta_dot: float = 0.0


def compute_accelerations(
    state: PendulumState,
    force: float,
    params: PendulumParams,
) -> tuple[float, float]:
    """Compute decoupled (x_ddot, theta_ddot) accelerations.

    Solves ``theta_ddot`` first, then substitutes it into ``x_ddot``:
        theta_ddot = (g*s + c*(-F - m*L*theta_dot^2*s) / (M + m))
                     / (L * (4/3 - m*c^2 / (M + m)))
        x_ddot     = (F + m*L*(theta_dot^2*s - theta_ddot*c)) / (M + m)
    """
    M = params.cart_mass
    m = params.pole_mass
    L = params.pole_half_length
    g = params.gravity
    total_mass = M + m

    sin_t = math.sin(state.theta)
    cos_t = math.cos(state.theta)
    theta_dot_sq = state.theta_dot * state.theta_dot

    numerator = g * sin_t + cos_t * (-force - m * L * theta_dot_sq * sin_t) / total_mass
    denominator = L * (4.0 / 3.0 - (m * cos_t * cos_t) / total_mass)
    theta_ddot = numerator / denominator

    x_ddot = (force + m * L * (theta_dot_sq * sin_t - theta_ddot * cos_t)) / total_mass
    return x_ddot, theta_ddot


def state_derivative(
    state: PendulumState,
    force: float,
    params: PendulumParams,
) -> PendulumState:
    """Return time derivative [x_dot, x_ddot, theta_dot, theta_ddot]."""
    x_ddot, theta_ddot = compute_accelerations(state, force, params)
    return PendulumState(
        x=state.x_dot,
        x_dot=x_ddot,
        theta=state.theta_dot,
        theta_dot=theta_ddot,
    )


def _add_scaled(
    state: PendulumState,
    deriv: PendulumState,
    scale: float,
) -> PendulumState:
    """Return ``state + scale * deriv`` component-wise."""
    return PendulumState(
        x=state.x + scale * deriv.x,
        x_dot=state.x_dot + scale * deriv.x_dot,
        theta=state.theta + scale * deriv.theta,
        theta_dot=state.theta_dot + scale * deriv.theta_dot,
    )


def step_euler(
    state: PendulumState,
    force: float,
    dt: float,
    params: PendulumParams,
) -> PendulumState:
    """Advance ``state`` by ``dt`` seconds using forward Euler integration."""
    if dt <= 0.0:
        raise ValueError("dt must be positive.")
    k1 = state_derivative(state, force, params)
    return _add_scaled(state, k1, dt)


def step_rk4(
    state: PendulumState,
    force: float,
    dt: float,
    params: PendulumParams,
) -> PendulumState:
    """Advance ``state`` by ``dt`` seconds using classical 4th-order Runge-Kutta."""
    if dt <= 0.0:
        raise ValueError("dt must be positive.")
    k1 = state_derivative(state, force, params)
    k2 = state_derivative(_add_scaled(state, k1, 0.5 * dt), force, params)
    k3 = state_derivative(_add_scaled(state, k2, 0.5 * dt), force, params)
    k4 = state_derivative(_add_scaled(state, k3, dt), force, params)

    factor = dt / 6.0
    return PendulumState(
        x=state.x + factor * (k1.x + 2.0 * k2.x + 2.0 * k3.x + k4.x),
        x_dot=state.x_dot
        + factor * (k1.x_dot + 2.0 * k2.x_dot + 2.0 * k3.x_dot + k4.x_dot),
        theta=state.theta
        + factor * (k1.theta + 2.0 * k2.theta + 2.0 * k3.theta + k4.theta),
        theta_dot=state.theta_dot
        + factor
        * (k1.theta_dot + 2.0 * k2.theta_dot + 2.0 * k3.theta_dot + k4.theta_dot),
    )


def step_state(
    state: PendulumState,
    force: float,
    dt: float,
    params: PendulumParams,
    integrator: IntegratorName = "rk4",
) -> PendulumState:
    """Dispatch a single physics step using the selected integrator."""
    if integrator == "rk4":
        return step_rk4(state, force, dt, params)
    if integrator == "euler":
        return step_euler(state, force, dt, params)
    raise ValueError(f"Unsupported integrator: {integrator!r}")
