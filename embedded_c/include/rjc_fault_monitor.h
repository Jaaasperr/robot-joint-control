/**
 * @file rjc_fault_monitor.h
 * @brief Debounced, latching fault detection monitors.
 *
 * C implementation of python_sim/fault_monitor.py. Every monitor follows
 * the same pattern: a violation must persist for N consecutive control
 * ticks before the fault latches; latched faults are cleared only by an
 * explicit reset, never by the condition disappearing.
 */
#ifndef RJC_FAULT_MONITOR_H
#define RJC_FAULT_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fault word bit assignments (shared with python_sim/fault_monitor.py). */
#define RJC_FAULT_NONE            0x00U
#define RJC_FAULT_OVERCURRENT     0x01U
#define RJC_FAULT_STALL           0x02U
#define RJC_FAULT_ENCODER_FROZEN  0x04U
#define RJC_FAULT_ENCODER_JUMP    0x08U
#define RJC_FAULT_TRACKING        0x10U

/** Latches after count_needed consecutive violated samples. */
typedef struct {
    uint32_t count_needed;
    uint32_t counter;
    bool latched;
} rjc_debounce_t;

void rjc_debounce_init(rjc_debounce_t *m, uint32_t count_needed);
bool rjc_debounce_update(rjc_debounce_t *m, bool violated);
void rjc_debounce_reset(rjc_debounce_t *m);

typedef struct {
    double i_max;             /**< overcurrent threshold [A] */
    uint32_t overcurrent_ticks;
    double stall_effort;      /**< fraction of v_max */
    double stall_omega;       /**< [rad/s] */
    uint32_t stall_ticks;
    double frozen_effort;     /**< fraction of v_max */
    uint32_t frozen_ticks;
    double max_step_rad;      /**< implausible position jump [rad/tick] */
    uint32_t jump_ticks;
    double tracking_err;      /**< [rad] */
    uint32_t tracking_ticks;
    double v_max;             /**< drive saturation [V] */
} rjc_fault_config_t;

typedef struct {
    rjc_fault_config_t cfg;
    rjc_debounce_t overcurrent;
    rjc_debounce_t stall;
    rjc_debounce_t frozen;
    rjc_debounce_t jump;
    rjc_debounce_t tracking;
    double prev_pos;
    bool pos_initialised;
} rjc_fault_monitor_t;

/** One tick of measured signals fed to the monitors. */
typedef struct {
    double current;            /**< winding current [A] */
    double pos_meas;           /**< measured joint angle [rad] */
    double omega_est;          /**< estimated joint velocity [rad/s] */
    double drive_v;            /**< commanded drive voltage [V] */
    double pos_error;          /**< setpoint - measurement [rad] */
    bool monitoring_enabled;   /**< false outside RUN */
} rjc_fault_signals_t;

void rjc_fault_monitor_init(rjc_fault_monitor_t *fm,
                            const rjc_fault_config_t *cfg);

/**
 * Feed one control tick of signals.
 * @return the latched fault word (bitwise OR of RJC_FAULT_*).
 */
uint32_t rjc_fault_monitor_update(rjc_fault_monitor_t *fm,
                                  const rjc_fault_signals_t *sig);

/** Clear all latches and debounce counters (explicit reset only). */
void rjc_fault_monitor_reset(rjc_fault_monitor_t *fm);

#ifdef __cplusplus
}
#endif

#endif /* RJC_FAULT_MONITOR_H */
