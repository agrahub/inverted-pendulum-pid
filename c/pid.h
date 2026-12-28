#ifndef PID_H
#define PID_H

#ifdef _WIN32
#define PID_API __declspec(dllexport)
#else
#define PID_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * State and tuning parameters for a discrete PID controller.
 * Matches the ctypes.Structure layout in src/inverted_pendulum_pid/pid.py.
 */
typedef struct {
    double kp;
    double ki;
    double kd;
    double integral;
    double prev_error;
    double i_limit;
    double out_limit;
    double p_term;
    double i_term;
    double d_term;
    double output;
    int initialized;
} PidState;

/**
 * Reset internal integrator and derivative history while preserving gains and limits.
 */
PID_API void pid_reset(PidState *state);

/**
 * Compute one discrete PID update step.
 *
 * Uses error = measured - setpoint so that for an inverted pendulum, a positive
 * tilt (theta > 0) produces a positive force pushing the cart right to catch it.
 *
 * Returns the clamped control output (force), or 0.0 if state is NULL or dt <= 0.0.
 */
PID_API double pid_update(
    PidState *state,
    double setpoint,
    double measured,
    double dt
);

#ifdef __cplusplus
}
#endif

#endif /* PID_H */