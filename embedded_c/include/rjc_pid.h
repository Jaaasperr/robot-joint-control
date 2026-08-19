/**
 * @file rjc_pid.h
 * @brief Discrete PID controller with output saturation, clamping
 *        anti-windup and first-order derivative filtering.
 *
 * C implementation of the reference model in python_sim/pid.py. The two
 * are kept operation-for-operation identical; tests/python/test_equivalence.py
 * verifies numerical agreement on shared input sequences.
 *
 * Constraints: no dynamic allocation, no libc dependencies beyond
 * <stdbool.h>, re-entrant (all state in caller-owned structs).
 */
#ifndef RJC_PID_H
#define RJC_PID_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double kp;       /**< proportional gain */
    double ki;       /**< integral gain [1/s] */
    double kd;       /**< derivative gain [s] */
    double dt;       /**< controller period [s], must be > 0 */
    double out_min;  /**< lower output saturation */
    double out_max;  /**< upper output saturation */
    double d_tau;    /**< derivative low-pass time constant [s]; 0 disables */
} rjc_pid_config_t;

typedef struct {
    rjc_pid_config_t cfg;
    double integ;
    double e_prev;
    double d_filt;
    bool initialised;
} rjc_pid_t;

/** Initialise the controller with @p cfg and reset all state. */
void rjc_pid_init(rjc_pid_t *pid, const rjc_pid_config_t *cfg);

/** Clear integrator, derivative filter and previous-error memory. */
void rjc_pid_reset(rjc_pid_t *pid);

/**
 * Execute one control period.
 * @return saturated actuator command in [out_min, out_max].
 */
double rjc_pid_update(rjc_pid_t *pid, double setpoint, double measurement);

#ifdef __cplusplus
}
#endif

#endif /* RJC_PID_H */
