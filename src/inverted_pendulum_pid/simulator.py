"""Simulation runner supporting batch trajectories and step-by-step live updates."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

from piddy import PIDController

from inverted_pendulum_pid.physics import (
    IntegratorName,
    PendulumParams,
    PendulumState,
    step_state,
)

ControlMode = Literal["swing_up_balance", "balance_only"]
PhaseName = Literal["swing_up", "balance"]

DEFAULT_DT = 0.01  # s
DEFAULT_DURATION = 20.0  # s
DEFAULT_SETPOINT = 0.0  # rad (upright)
DEFAULT_SWING_UP_GAIN = 25.0  # energy-pumping gain (k_e)
DEFAULT_CATCH_ANGLE_DEG = 25.0  # handoff window (deg)
DEFAULT_POS_KP = 0.03  # gentle outer-loop position gain (rad / m)
DEFAULT_POS_KD = 0.06  # gentle outer-loop velocity damping (rad / (m/s))
DEFAULT_MAX_TARGET_ANGLE_RAD = math.radians(2.0)  # max lean to recenter
DEFAULT_CENTER_DEADBAND_M = 0.05  # stop nudging once within ±5 cm
DEFAULT_BALANCE_GATE_RAD = math.radians(3.0)  # balance first threshold
DEFAULT_BALANCE_GATE_RATE = 0.3  # rad/s max angular rate to allow recentering
DEFAULT_FORCE_LIMIT = 50.0


def wrap_angle(theta: float) -> float:
    """Wrap an angle in radians to the range [-pi, pi]."""
    return math.atan2(math.sin(theta), math.cos(theta))


def pole_energy(state: PendulumState, params: PendulumParams) -> float:
    """Return total mechanical energy of a uniform rod about its pivot."""
    m = params.pole_mass
    length = params.pole_half_length
    g = params.gravity
    i_pivot = (4.0 / 3.0) * m * length * length
    kinetic = 0.5 * i_pivot * state.theta_dot * state.theta_dot
    potential = m * g * length * math.cos(state.theta)
    return kinetic + potential


def swing_up_force(
    state: PendulumState,
    params: PendulumParams,
    *,
    gain: float,
    out_limit: float,
) -> float:
    """Compute energy-based swing-up force clamped to [-out_limit, out_limit]."""
    target_energy = params.pole_mass * params.gravity * params.pole_half_length
    energy_error = pole_energy(state, params) - target_energy
    direction_signal = state.theta_dot * math.cos(state.theta)

    if abs(direction_signal) < 1e-6:
        # Small symmetry-breaking kick when starting from a dead stop.
        direction = 1.0 if state.theta >= 0.0 else -1.0
        raw_force = -direction * min(5.0, abs(out_limit) if out_limit > 0.0 else 5.0)
    else:
        smooth_dir = math.tanh(direction_signal / 0.15)
        raw_force = gain * energy_error * smooth_dir

    # Gentle cart centering so the cart bobs around x=0 instead of drifting away.
    raw_force += -1.5 * state.x - 2.0 * state.x_dot

    if out_limit > 0.0:
        return max(-out_limit, min(out_limit, raw_force))
    return raw_force


@dataclass(frozen=True)
class SimulationFrame:
    """Single recorded simulation step for playback and plotting."""

    time: float
    x: float
    x_dot: float
    theta: float
    theta_dot: float
    setpoint: float
    force: float
    disturbance: float
    p_term: float
    i_term: float
    d_term: float
    error: float
    mode: PhaseName = "balance"


@dataclass(frozen=True)
class SimulationConfig:
    """Configuration for a cart-pole PID simulation run."""

    dt: float = DEFAULT_DT
    duration: float = DEFAULT_DURATION
    setpoint: float = DEFAULT_SETPOINT
    integrator: IntegratorName = "rk4"
    control_mode: ControlMode = "swing_up_balance"
    swing_up_gain: float = DEFAULT_SWING_UP_GAIN
    catch_angle_deg: float = DEFAULT_CATCH_ANGLE_DEG
    pos_kp: float = DEFAULT_POS_KP
    pos_kd: float = DEFAULT_POS_KD

    def __post_init__(self) -> None:
        if self.dt <= 0.0:
            raise ValueError("dt must be positive.")
        if self.duration <= 0.0:
            raise ValueError("duration must be positive.")
        if self.catch_angle_deg <= 0.0 or self.catch_angle_deg >= 180.0:
            raise ValueError("catch_angle_deg must be between 0 and 180.")


def step_simulation(
    state: PendulumState,
    controller: PIDController,
    params: PendulumParams,
    *,
    time: float,
    dt: float,
    setpoint: float = DEFAULT_SETPOINT,
    integrator: IntegratorName = "rk4",
    disturbance: float = 0.0,
    control_mode: ControlMode = "balance_only",
    swing_up_gain: float = DEFAULT_SWING_UP_GAIN,
    catch_angle_deg: float = DEFAULT_CATCH_ANGLE_DEG,
    pos_kp: float = DEFAULT_POS_KP,
    pos_kd: float = DEFAULT_POS_KD,
    prev_mode: PhaseName = "balance",
) -> tuple[PendulumState, SimulationFrame]:
    """Advance the closed-loop system by one step and return (next_state, frame)."""
    if dt <= 0.0:
        raise ValueError("dt must be positive.")

    wrapped_theta = wrap_angle(state.theta)
    catch_rad = math.radians(catch_angle_deg)

    effective_setpoint = setpoint
    if control_mode == "swing_up_balance" and abs(wrapped_theta) >= catch_rad:
        mode: PhaseName = "swing_up"
        ctrl_force = swing_up_force(
            state,
            params,
            gain=swing_up_gain,
            out_limit=DEFAULT_FORCE_LIMIT,
        )
        p_term = 0.0
        i_term = 0.0
        d_term = 0.0
        error = wrapped_theta - setpoint
    else:
        mode = "balance"
        if prev_mode == "swing_up":
            controller.reset()

        pole_is_settled = (
            abs(wrapped_theta) < DEFAULT_BALANCE_GATE_RAD
            and abs(state.theta_dot) < DEFAULT_BALANCE_GATE_RATE
        )
        cart_off_center = abs(state.x) > DEFAULT_CENTER_DEADBAND_M

        if pole_is_settled and cart_off_center:
            pos_bias = -(pos_kp * state.x + pos_kd * state.x_dot)
            pos_bias = max(
                -DEFAULT_MAX_TARGET_ANGLE_RAD,
                min(DEFAULT_MAX_TARGET_ANGLE_RAD, pos_bias),
            )
        else:
            pos_bias = 0.0

        effective_setpoint = setpoint + pos_bias
        pid_result = controller.update(
            setpoint=-effective_setpoint, measurement=-wrapped_theta, dt=dt
        )
        ctrl_force = pid_result.output
        p_term = pid_result.p
        i_term = pid_result.i
        d_term = pid_result.d
        error = wrapped_theta - effective_setpoint

    total_force = ctrl_force + disturbance
    next_state = step_state(
        state=state,
        force=total_force,
        dt=dt,
        params=params,
        integrator=integrator,
    )
    frame = SimulationFrame(
        time=time,
        x=state.x,
        x_dot=state.x_dot,
        theta=wrapped_theta,
        theta_dot=state.theta_dot,
        setpoint=effective_setpoint,
        force=total_force,
        disturbance=disturbance,
        p_term=p_term,
        i_term=i_term,
        d_term=d_term,
        error=error,
        mode=mode,
    )
    return next_state, frame


def run_batch_simulation(
    initial_state: PendulumState,
    controller: PIDController,
    params: PendulumParams,
    config: SimulationConfig,
    *,
    disturbance_time: float | None = None,
    disturbance_force: float = 0.0,
    disturbance_duration: float = 0.05,
) -> list[SimulationFrame]:
    """Run a fixed-length closed-loop simulation and return all recorded frames."""
    controller.reset()
    state = initial_state
    num_steps = max(1, round(config.duration / config.dt))
    frames: list[SimulationFrame] = []
    prev_mode: PhaseName = (
        "swing_up" if config.control_mode == "swing_up_balance" else "balance"
    )

    half_dt = 0.5 * config.dt
    for i in range(num_steps):
        current_time = i * config.dt
        impulse = 0.0
        if (
            disturbance_time is not None
            and disturbance_force != 0.0
            and disturbance_time - half_dt <= current_time
            and current_time < disturbance_time + disturbance_duration - half_dt
        ):
            impulse = disturbance_force

        state, frame = step_simulation(
            state=state,
            controller=controller,
            params=params,
            time=current_time,
            dt=config.dt,
            setpoint=config.setpoint,
            integrator=config.integrator,
            disturbance=impulse,
            control_mode=config.control_mode,
            swing_up_gain=config.swing_up_gain,
            catch_angle_deg=config.catch_angle_deg,
            pos_kp=config.pos_kp,
            pos_kd=config.pos_kd,
            prev_mode=prev_mode,
        )
        prev_mode = frame.mode
        frames.append(frame)

    return frames
