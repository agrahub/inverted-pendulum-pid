#include "pid.h"

#include <stddef.h>

static double clamp(double value, double limit) {
    if (limit <= 0.0) {
        return value;
    }
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

PID_API void pid_reset(PidState *state) {
    if (state == NULL) {
        return;
    }
    state->integral = 0.0;
    state->prev_error = 0.0;
    state->p_term = 0.0;
    state->i_term = 0.0;
    state->d_term = 0.0;
    state->output = 0.0;
    state->initialized = 0;
}

PID_API double pid_update(
    PidState *state,
    double setpoint,
    double measured,
    double dt
) {
    double error;
    double derivative;
    double raw_output;

    if (state == NULL || dt <= 0.0) {
        return 0.0;
    }

    error = measured - setpoint;

    state->integral = clamp(state->integral + error * dt, state->i_limit);

    if (!state->initialized) {
        derivative = 0.0;
        state->initialized = 1;
    } else {
        derivative = (error - state->prev_error) / dt;
    }
    state->prev_error = error;

    state->p_term = state->kp * error;
    state->i_term = state->ki * state->integral;
    state->d_term = state->kd * derivative;

    raw_output = state->p_term + state->i_term + state->d_term;
    state->output = clamp(raw_output, state->out_limit);

    return state->output;
}