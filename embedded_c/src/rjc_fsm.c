/**
 * @file rjc_fsm.c
 * @brief See rjc_fsm.h. Mirrors python_sim/state_machine.py.
 */
#include "rjc_fsm.h"

void rjc_fsm_init(rjc_fsm_t *fsm, uint32_t ramp_timeout_ticks)
{
    fsm->ramp_timeout_ticks = ramp_timeout_ticks;
    rjc_fsm_reset(fsm);
}

void rjc_fsm_reset(rjc_fsm_t *fsm)
{
    fsm->state = RJC_STATE_INIT;
    fsm->ramp_ticks = 0U;
}

rjc_state_t rjc_fsm_step(rjc_fsm_t *fsm, const rjc_fsm_inputs_t *in)
{
    const rjc_state_t s = fsm->state;

    /* Fault entry dominates everything except states already past it. */
    if ((in->fault_word != 0U) &&
        ((s == RJC_STATE_READY) || (s == RJC_STATE_RUN))) {
        fsm->state = RJC_STATE_FAULT;
        fsm->ramp_ticks = 0U;
        return fsm->state;
    }

    switch (s) {
    case RJC_STATE_INIT:
        if (in->init_ok) {
            fsm->state = RJC_STATE_READY;
        }
        break;
    case RJC_STATE_READY:
        if (in->start_req) {
            fsm->state = RJC_STATE_RUN;
        }
        break;
    case RJC_STATE_RUN:
        if (in->stop_req) {
            fsm->state = RJC_STATE_READY;
        }
        break;
    case RJC_STATE_FAULT:
        fsm->ramp_ticks += 1U;
        if (in->ramp_done || (fsm->ramp_ticks >= fsm->ramp_timeout_ticks)) {
            fsm->state = RJC_STATE_SAFE_STOP;
        }
        break;
    case RJC_STATE_SAFE_STOP:
        if (in->reset_req && (in->fault_word == 0U)) {
            fsm->state = RJC_STATE_INIT;
            fsm->ramp_ticks = 0U;
        }
        break;
    default:
        /* Unreachable by construction; fail safe if memory is corrupted. */
        fsm->state = RJC_STATE_SAFE_STOP;
        break;
    }

    return fsm->state;
}

void rjc_fsm_outputs(const rjc_fsm_t *fsm, rjc_fsm_outputs_t *out)
{
    const rjc_state_t s = fsm->state;
    out->drive_enable = (s == RJC_STATE_RUN) || (s == RJC_STATE_FAULT);
    out->ramp_active = (s == RJC_STATE_FAULT);
    out->brake_engaged = !((s == RJC_STATE_RUN) || (s == RJC_STATE_FAULT));
}
