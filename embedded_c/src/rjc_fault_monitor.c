/**
 * @file rjc_fault_monitor.c
 * @brief See rjc_fault_monitor.h. Mirrors python_sim/fault_monitor.py.
 */
#include "rjc_fault_monitor.h"

static double fabs_local(double x)
{
    return (x < 0.0) ? -x : x;
}

void rjc_debounce_init(rjc_debounce_t *m, uint32_t count_needed)
{
    m->count_needed = count_needed;
    rjc_debounce_reset(m);
}

bool rjc_debounce_update(rjc_debounce_t *m, bool violated)
{
    if (m->latched) {
        return true;
    }
    if (violated) {
        m->counter += 1U;
        if (m->counter >= m->count_needed) {
            m->latched = true;
        }
    } else {
        m->counter = 0U;
    }
    return m->latched;
}

void rjc_debounce_reset(rjc_debounce_t *m)
{
    m->counter = 0U;
    m->latched = false;
}

void rjc_fault_monitor_init(rjc_fault_monitor_t *fm,
                            const rjc_fault_config_t *cfg)
{
    fm->cfg = *cfg;
    rjc_debounce_init(&fm->overcurrent, cfg->overcurrent_ticks);
    rjc_debounce_init(&fm->stall, cfg->stall_ticks);
    rjc_debounce_init(&fm->frozen, cfg->frozen_ticks);
    rjc_debounce_init(&fm->jump, cfg->jump_ticks);
    rjc_debounce_init(&fm->tracking, cfg->tracking_ticks);
    fm->prev_pos = 0.0;
    fm->pos_initialised = false;
}

uint32_t rjc_fault_monitor_update(rjc_fault_monitor_t *fm,
                                  const rjc_fault_signals_t *sig)
{
    const rjc_fault_config_t *c = &fm->cfg;
    double delta = 0.0;
    bool frozen_now;
    uint32_t word = RJC_FAULT_NONE;

    if (fm->pos_initialised) {
        delta = sig->pos_meas - fm->prev_pos;
    } else {
        fm->pos_initialised = true;
    }
    frozen_now = (fm->prev_pos == sig->pos_meas);
    fm->prev_pos = sig->pos_meas;

    if (sig->monitoring_enabled) {
        const double effort = fabs_local(sig->drive_v) / c->v_max;
        (void)rjc_debounce_update(&fm->overcurrent,
                                  fabs_local(sig->current) > c->i_max);
        (void)rjc_debounce_update(&fm->stall,
                                  (effort > c->stall_effort) &&
                                  (fabs_local(sig->omega_est) < c->stall_omega));
        (void)rjc_debounce_update(&fm->frozen,
                                  frozen_now && (effort > c->frozen_effort));
        (void)rjc_debounce_update(&fm->jump,
                                  fabs_local(delta) > c->max_step_rad);
        (void)rjc_debounce_update(&fm->tracking,
                                  fabs_local(sig->pos_error) > c->tracking_err);
    } else {
        /* A disabled interval breaks each incomplete debounce streak.
         * Latched monitors remain latched because debounce_update returns
         * before changing their state. */
        (void)rjc_debounce_update(&fm->overcurrent, false);
        (void)rjc_debounce_update(&fm->stall, false);
        (void)rjc_debounce_update(&fm->frozen, false);
        (void)rjc_debounce_update(&fm->jump, false);
        (void)rjc_debounce_update(&fm->tracking, false);
    }

    if (fm->overcurrent.latched) {
        word |= RJC_FAULT_OVERCURRENT;
    }
    if (fm->stall.latched) {
        word |= RJC_FAULT_STALL;
    }
    if (fm->frozen.latched) {
        word |= RJC_FAULT_ENCODER_FROZEN;
    }
    if (fm->jump.latched) {
        word |= RJC_FAULT_ENCODER_JUMP;
    }
    if (fm->tracking.latched) {
        word |= RJC_FAULT_TRACKING;
    }
    return word;
}

void rjc_fault_monitor_reset(rjc_fault_monitor_t *fm)
{
    rjc_debounce_reset(&fm->overcurrent);
    rjc_debounce_reset(&fm->stall);
    rjc_debounce_reset(&fm->frozen);
    rjc_debounce_reset(&fm->jump);
    rjc_debounce_reset(&fm->tracking);
    fm->prev_pos = 0.0;
    fm->pos_initialised = false;
}
