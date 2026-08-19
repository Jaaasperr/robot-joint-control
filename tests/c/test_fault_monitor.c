/** Unit tests for rjc_fault_monitor: debounce, latching, each monitor. */
#include "rjc_fault_monitor.h"
#include "test_framework.h"

static rjc_fault_config_t base_cfg(void)
{
    rjc_fault_config_t c;
    c.i_max = 10.0;
    c.overcurrent_ticks = 50U;
    c.stall_effort = 0.8;
    c.stall_omega = 0.05;
    c.stall_ticks = 150U;
    c.frozen_effort = 0.3;
    c.frozen_ticks = 40U;
    c.max_step_rad = 0.05;
    c.jump_ticks = 1U;
    c.tracking_err = 0.5;
    c.tracking_ticks = 300U;
    c.v_max = 24.0;
    return c;
}

static rjc_fault_signals_t healthy(void)
{
    rjc_fault_signals_t s;
    s.current = 1.0;
    s.pos_meas = 0.0;
    s.omega_est = 0.5;
    s.drive_v = 2.0;
    s.pos_error = 0.01;
    s.monitoring_enabled = true;
    return s;
}

static void test_debounce_below_threshold_no_trip(void)
{
    rjc_debounce_t m;
    rjc_debounce_init(&m, 5U);
    for (int k = 0; k < 4; k++) {
        CHECK(!rjc_debounce_update(&m, true));
    }
    /* One healthy sample resets the streak. */
    CHECK(!rjc_debounce_update(&m, false));
    for (int k = 0; k < 4; k++) {
        CHECK(!rjc_debounce_update(&m, true));
    }
}

static void test_debounce_trips_and_latches(void)
{
    rjc_debounce_t m;
    rjc_debounce_init(&m, 3U);
    (void)rjc_debounce_update(&m, true);
    (void)rjc_debounce_update(&m, true);
    CHECK(rjc_debounce_update(&m, true));
    /* Condition clearing must NOT clear the latch. */
    CHECK(rjc_debounce_update(&m, false));
    rjc_debounce_reset(&m);
    CHECK(!rjc_debounce_update(&m, false));
}

static void test_overcurrent_detection(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    rjc_fault_monitor_init(&fm, &cfg);

    sig.current = 12.0;
    uint32_t word = 0U;
    for (uint32_t k = 0; k < cfg.overcurrent_ticks; k++) {
        /* Position must move to keep the frozen monitor quiet. */
        sig.pos_meas += 0.001;
        word = rjc_fault_monitor_update(&fm, &sig);
    }
    CHECK_EQ_INT(word, RJC_FAULT_OVERCURRENT);
}

static void test_overcurrent_transient_tolerated(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    rjc_fault_monitor_init(&fm, &cfg);

    /* 49 ticks of overcurrent (one below threshold), then healthy. */
    sig.current = 15.0;
    uint32_t word = 0U;
    for (uint32_t k = 0; k < cfg.overcurrent_ticks - 1U; k++) {
        sig.pos_meas += 0.001;
        word = rjc_fault_monitor_update(&fm, &sig);
    }
    sig.current = 1.0;
    sig.pos_meas += 0.001;
    word = rjc_fault_monitor_update(&fm, &sig);
    CHECK_EQ_INT(word, RJC_FAULT_NONE);
}

static void test_stall_detection(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    rjc_fault_monitor_init(&fm, &cfg);

    sig.drive_v = 22.0;      /* 92% effort */
    sig.omega_est = 0.0;     /* not moving */
    uint32_t word = 0U;
    for (uint32_t k = 0; k < cfg.stall_ticks; k++) {
        sig.pos_meas += 0.0001;  /* tiny creep, below frozen equality */
        word = rjc_fault_monitor_update(&fm, &sig);
    }
    CHECK((word & RJC_FAULT_STALL) != 0U);
}

static void test_frozen_encoder_detection(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    rjc_fault_monitor_init(&fm, &cfg);

    sig.pos_meas = 0.7;      /* identical reading every tick */
    sig.drive_v = 12.0;      /* 50% effort: joint should be moving */
    sig.omega_est = 1.0;
    uint32_t word = 0U;
    for (uint32_t k = 0; k < cfg.frozen_ticks + 1U; k++) {
        word = rjc_fault_monitor_update(&fm, &sig);
    }
    CHECK((word & RJC_FAULT_ENCODER_FROZEN) != 0U);
}

static void test_frozen_not_tripped_when_parked(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    rjc_fault_monitor_init(&fm, &cfg);

    /* Holding position: reading static but effort is small -> healthy. */
    sig.pos_meas = 0.7;
    sig.drive_v = 1.5;
    uint32_t word = 0U;
    for (int k = 0; k < 500; k++) {
        word = rjc_fault_monitor_update(&fm, &sig);
    }
    CHECK_EQ_INT(word, RJC_FAULT_NONE);
}

static void test_encoder_jump_detection(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    rjc_fault_monitor_init(&fm, &cfg);

    sig.pos_meas = 0.5;
    (void)rjc_fault_monitor_update(&fm, &sig);
    sig.pos_meas = 0.0;      /* 0.5 rad in one tick: implausible */
    uint32_t word = rjc_fault_monitor_update(&fm, &sig);
    CHECK((word & RJC_FAULT_ENCODER_JUMP) != 0U);
}

static void test_first_sample_not_a_jump(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    rjc_fault_monitor_init(&fm, &cfg);

    /* First-ever reading far from the prev_pos initialiser must not trip. */
    sig.pos_meas = 2.0;
    uint32_t word = rjc_fault_monitor_update(&fm, &sig);
    CHECK_EQ_INT(word, RJC_FAULT_NONE);
}

static void test_tracking_error_detection(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    rjc_fault_monitor_init(&fm, &cfg);

    sig.pos_error = 0.8;
    uint32_t word = 0U;
    for (uint32_t k = 0; k < cfg.tracking_ticks; k++) {
        sig.pos_meas += 0.001;
        word = rjc_fault_monitor_update(&fm, &sig);
    }
    CHECK((word & RJC_FAULT_TRACKING) != 0U);
}

static void test_monitoring_disabled_gates_detection(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    rjc_fault_monitor_init(&fm, &cfg);

    sig.current = 50.0;
    sig.monitoring_enabled = false;
    uint32_t word = 0U;
    for (int k = 0; k < 1000; k++) {
        word = rjc_fault_monitor_update(&fm, &sig);
    }
    CHECK_EQ_INT(word, RJC_FAULT_NONE);
}

static void test_monitoring_disabled_breaks_partial_debounce_streak(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    cfg.overcurrent_ticks = 3U;
    rjc_fault_monitor_init(&fm, &cfg);

    sig.current = 50.0;
    for (int k = 0; k < 2; k++) {
        sig.pos_meas += 0.001;
        CHECK_EQ_INT(rjc_fault_monitor_update(&fm, &sig), RJC_FAULT_NONE);
    }
    CHECK_EQ_INT(fm.overcurrent.counter, 2U);

    sig.monitoring_enabled = false;
    sig.pos_meas += 0.001;
    CHECK_EQ_INT(rjc_fault_monitor_update(&fm, &sig), RJC_FAULT_NONE);
    CHECK_EQ_INT(fm.overcurrent.counter, 0U);

    sig.monitoring_enabled = true;
    sig.pos_meas += 0.001;
    CHECK_EQ_INT(rjc_fault_monitor_update(&fm, &sig), RJC_FAULT_NONE);
}

static void test_reset_clears_latches(void)
{
    rjc_fault_monitor_t fm;
    rjc_fault_config_t cfg = base_cfg();
    rjc_fault_signals_t sig = healthy();
    rjc_fault_monitor_init(&fm, &cfg);

    sig.pos_meas = 0.5;
    (void)rjc_fault_monitor_update(&fm, &sig);
    sig.pos_meas = 0.0;
    CHECK((rjc_fault_monitor_update(&fm, &sig) & RJC_FAULT_ENCODER_JUMP) != 0U);
    rjc_fault_monitor_reset(&fm);
    sig = healthy();
    CHECK_EQ_INT(rjc_fault_monitor_update(&fm, &sig), RJC_FAULT_NONE);
}

int main(void)
{
    RUN_TEST(test_debounce_below_threshold_no_trip);
    RUN_TEST(test_debounce_trips_and_latches);
    RUN_TEST(test_overcurrent_detection);
    RUN_TEST(test_overcurrent_transient_tolerated);
    RUN_TEST(test_stall_detection);
    RUN_TEST(test_frozen_encoder_detection);
    RUN_TEST(test_frozen_not_tripped_when_parked);
    RUN_TEST(test_encoder_jump_detection);
    RUN_TEST(test_first_sample_not_a_jump);
    RUN_TEST(test_tracking_error_detection);
    RUN_TEST(test_monitoring_disabled_gates_detection);
    RUN_TEST(test_monitoring_disabled_breaks_partial_debounce_streak);
    RUN_TEST(test_reset_clears_latches);
    return TEST_SUMMARY();
}
