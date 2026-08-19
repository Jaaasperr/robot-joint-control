/**
 * @file rjc_fsm.h
 * @brief Safety state machine: INIT -> READY -> RUN -> FAULT -> SAFE_STOP.
 *
 * C implementation of python_sim/state_machine.py. Design rules:
 *  - Fault entry has priority over all other transitions from READY/RUN.
 *  - FAULT performs a bounded-time controlled ramp-down; if ramp_done is
 *    not reported within ramp_timeout_ticks the FSM forces SAFE_STOP.
 *  - SAFE_STOP is latched: exit requires reset_req AND fault_word == 0.
 *  - rjc_fsm_step is a pure function of (state, inputs); outputs are
 *    derived from state only.
 */
#ifndef RJC_FSM_H
#define RJC_FSM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RJC_STATE_INIT = 0,
    RJC_STATE_READY = 1,
    RJC_STATE_RUN = 2,
    RJC_STATE_FAULT = 3,
    RJC_STATE_SAFE_STOP = 4
} rjc_state_t;

typedef struct {
    bool init_ok;
    bool start_req;
    bool stop_req;
    uint32_t fault_word;   /**< bitmask from rjc_fault_monitor */
    bool ramp_done;
    bool reset_req;
} rjc_fsm_inputs_t;

typedef struct {
    bool drive_enable;     /**< controller may command voltage */
    bool ramp_active;      /**< FAULT ramp-down in progress */
    bool brake_engaged;    /**< holding brake engaged */
} rjc_fsm_outputs_t;

typedef struct {
    rjc_state_t state;
    uint32_t ramp_ticks;
    uint32_t ramp_timeout_ticks;
} rjc_fsm_t;

/** Initialise to INIT with the given ramp watchdog timeout (in ticks). */
void rjc_fsm_init(rjc_fsm_t *fsm, uint32_t ramp_timeout_ticks);

/** Force back to INIT (test/bring-up helper; production path is reset_req). */
void rjc_fsm_reset(rjc_fsm_t *fsm);

/** Advance one control tick. @return the state after the transition. */
rjc_state_t rjc_fsm_step(rjc_fsm_t *fsm, const rjc_fsm_inputs_t *inputs);

/** Derive the actuation-side outputs for the current state. */
void rjc_fsm_outputs(const rjc_fsm_t *fsm, rjc_fsm_outputs_t *out);

#ifdef __cplusplus
}
#endif

#endif /* RJC_FSM_H */
