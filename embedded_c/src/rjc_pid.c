/**
 * @file rjc_pid.c
 * @brief See rjc_pid.h. Mirrors python_sim/pid.py operation-for-operation.
 */
#include "rjc_pid.h"

void rjc_pid_init(rjc_pid_t *pid, const rjc_pid_config_t *cfg)
{
    pid->cfg = *cfg;
    rjc_pid_reset(pid);
}

void rjc_pid_reset(rjc_pid_t *pid)
{
    pid->integ = 0.0;
    pid->e_prev = 0.0;
    pid->d_filt = 0.0;
    pid->initialised = false;
}

double rjc_pid_update(rjc_pid_t *pid, double setpoint, double measurement)
{
    const rjc_pid_config_t *c = &pid->cfg;
    const double e = setpoint - measurement;

    if (!pid->initialised) {
        /* First sample: no derivative kick from an undefined e_prev. */
        pid->e_prev = e;
        pid->initialised = true;
    }

    const double d_raw = (e - pid->e_prev) / c->dt;
    pid->e_prev = e;
    if (c->d_tau > 0.0) {
        const double alpha = c->dt / (c->d_tau + c->dt);
        pid->d_filt = pid->d_filt + alpha * (d_raw - pid->d_filt);
    } else {
        pid->d_filt = d_raw;
    }

    const double u_unsat = (c->kp * e) + pid->integ + (c->kd * pid->d_filt);

    double u = u_unsat;
    if (u_unsat > c->out_max) {
        u = c->out_max;
    } else if (u_unsat < c->out_min) {
        u = c->out_min;
    }

    /* Anti-windup, two layers:
     *  1. Conditional integration: hold the integrator while saturated in
     *     the direction the error is pushing.
     *  2. Integrator clamping to the output range: with a large ki a
     *     single tick can overshoot the rail before (1) engages, which
     *     would delay recovery when the error reverses. */
    const bool saturated_high = (u_unsat > c->out_max) && (e > 0.0);
    const bool saturated_low  = (u_unsat < c->out_min) && (e < 0.0);
    if (!(saturated_high || saturated_low)) {
        pid->integ = pid->integ + (c->ki * e * c->dt);
        if (pid->integ > c->out_max) {
            pid->integ = c->out_max;
        } else if (pid->integ < c->out_min) {
            pid->integ = c->out_min;
        }
    }

    return u;
}
