/** Unit tests for rjc_fsm: nominal path, fault priority, latching, reset. */
#include "rjc_fsm.h"
#include "test_framework.h"

static rjc_fsm_inputs_t no_inputs(void)
{
    rjc_fsm_inputs_t in = {false, false, false, 0U, false, false};
    return in;
}

static void test_nominal_path(void)
{
    rjc_fsm_t fsm;
    rjc_fsm_inputs_t in = no_inputs();
    rjc_fsm_init(&fsm, 200U);
    CHECK_EQ_INT(fsm.state, RJC_STATE_INIT);

    /* No init_ok -> stays in INIT. */
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_INIT);
    in.init_ok = true;
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_READY);
    /* No start request -> stays READY. */
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_READY);
    in.start_req = true;
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_RUN);
    /* Operator stop returns to READY. */
    in.start_req = false;
    in.stop_req = true;
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_READY);
}

static void test_fault_has_priority_in_run(void)
{
    rjc_fsm_t fsm;
    rjc_fsm_inputs_t in = no_inputs();
    rjc_fsm_init(&fsm, 200U);
    in.init_ok = true;
    in.start_req = true;
    (void)rjc_fsm_step(&fsm, &in);   /* -> READY */
    (void)rjc_fsm_step(&fsm, &in);   /* -> RUN */

    /* Fault and stop requested simultaneously: fault must win. */
    in.stop_req = true;
    in.fault_word = 0x01U;
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_FAULT);
}

static void test_fault_from_ready(void)
{
    rjc_fsm_t fsm;
    rjc_fsm_inputs_t in = no_inputs();
    rjc_fsm_init(&fsm, 200U);
    in.init_ok = true;
    (void)rjc_fsm_step(&fsm, &in);   /* -> READY */
    in.fault_word = 0x04U;
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_FAULT);
}

static void test_ramp_done_reaches_safe_stop(void)
{
    rjc_fsm_t fsm;
    rjc_fsm_inputs_t in = no_inputs();
    rjc_fsm_init(&fsm, 200U);
    in.init_ok = true;
    in.start_req = true;
    (void)rjc_fsm_step(&fsm, &in);
    (void)rjc_fsm_step(&fsm, &in);   /* RUN */
    in.fault_word = 0x01U;
    (void)rjc_fsm_step(&fsm, &in);   /* FAULT */
    CHECK_EQ_INT(fsm.state, RJC_STATE_FAULT);
    /* Ramp still running. */
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_FAULT);
    in.ramp_done = true;
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_SAFE_STOP);
}

static void test_ramp_watchdog_forces_safe_stop(void)
{
    rjc_fsm_t fsm;
    rjc_fsm_inputs_t in = no_inputs();
    rjc_fsm_init(&fsm, 50U);
    in.init_ok = true;
    in.start_req = true;
    (void)rjc_fsm_step(&fsm, &in);
    (void)rjc_fsm_step(&fsm, &in);   /* RUN */
    in.fault_word = 0x01U;
    (void)rjc_fsm_step(&fsm, &in);   /* FAULT */
    /* ramp_done never asserted: after 50 ticks the watchdog fires. */
    int ticks = 0;
    while ((fsm.state == RJC_STATE_FAULT) && (ticks < 1000)) {
        (void)rjc_fsm_step(&fsm, &in);
        ticks++;
    }
    CHECK_EQ_INT(fsm.state, RJC_STATE_SAFE_STOP);
    CHECK(ticks <= 50);
}

static void test_safe_stop_latched_until_clean_reset(void)
{
    rjc_fsm_t fsm;
    rjc_fsm_inputs_t in = no_inputs();
    rjc_fsm_init(&fsm, 200U);
    in.init_ok = true;
    in.start_req = true;
    (void)rjc_fsm_step(&fsm, &in);
    (void)rjc_fsm_step(&fsm, &in);
    in.fault_word = 0x01U;
    in.ramp_done = true;
    (void)rjc_fsm_step(&fsm, &in);   /* FAULT */
    (void)rjc_fsm_step(&fsm, &in);   /* SAFE_STOP */
    CHECK_EQ_INT(fsm.state, RJC_STATE_SAFE_STOP);

    /* start/stop/init have no effect in SAFE_STOP. */
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_SAFE_STOP);

    /* Reset with the fault still active must be ignored. */
    in.reset_req = true;
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_SAFE_STOP);

    /* Reset with a clear fault word releases the latch. */
    in.fault_word = 0U;
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_INIT);
}

static void test_outputs_per_state(void)
{
    rjc_fsm_t fsm;
    rjc_fsm_outputs_t out;
    rjc_fsm_init(&fsm, 200U);

    rjc_fsm_outputs(&fsm, &out);              /* INIT */
    CHECK(!out.drive_enable);
    CHECK(out.brake_engaged);

    fsm.state = RJC_STATE_RUN;
    rjc_fsm_outputs(&fsm, &out);
    CHECK(out.drive_enable);
    CHECK(!out.brake_engaged);
    CHECK(!out.ramp_active);

    fsm.state = RJC_STATE_FAULT;
    rjc_fsm_outputs(&fsm, &out);
    CHECK(out.drive_enable);                  /* still driving the ramp */
    CHECK(out.ramp_active);
    CHECK(!out.brake_engaged);

    fsm.state = RJC_STATE_SAFE_STOP;
    rjc_fsm_outputs(&fsm, &out);
    CHECK(!out.drive_enable);
    CHECK(out.brake_engaged);
}

static void test_corrupt_state_fails_safe(void)
{
    rjc_fsm_t fsm;
    rjc_fsm_inputs_t in = no_inputs();
    rjc_fsm_init(&fsm, 200U);
    fsm.state = (rjc_state_t)99;   /* simulated memory corruption */
    CHECK_EQ_INT(rjc_fsm_step(&fsm, &in), RJC_STATE_SAFE_STOP);
}

int main(void)
{
    RUN_TEST(test_nominal_path);
    RUN_TEST(test_fault_has_priority_in_run);
    RUN_TEST(test_fault_from_ready);
    RUN_TEST(test_ramp_done_reaches_safe_stop);
    RUN_TEST(test_ramp_watchdog_forces_safe_stop);
    RUN_TEST(test_safe_stop_latched_until_clean_reset);
    RUN_TEST(test_outputs_per_state);
    RUN_TEST(test_corrupt_state_fails_safe);
    return TEST_SUMMARY();
}
