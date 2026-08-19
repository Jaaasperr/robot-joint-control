/** Unit tests for rjc_pid: gains, saturation, anti-windup, filtering. */
#include "rjc_pid.h"
#include "test_framework.h"

static rjc_pid_config_t base_cfg(void)
{
    rjc_pid_config_t c;
    c.kp = 2.0;
    c.ki = 0.0;
    c.kd = 0.0;
    c.dt = 0.001;
    c.out_min = -10.0;
    c.out_max = 10.0;
    c.d_tau = 0.0;
    return c;
}

static void test_proportional_action(void)
{
    rjc_pid_t pid;
    rjc_pid_config_t cfg = base_cfg();
    rjc_pid_init(&pid, &cfg);
    CHECK_NEAR(rjc_pid_update(&pid, 1.0, 0.0), 2.0, 1e-12);
    CHECK_NEAR(rjc_pid_update(&pid, -1.5, 0.0), -3.0, 1e-12);
}

static void test_output_saturation(void)
{
    rjc_pid_t pid;
    rjc_pid_config_t cfg = base_cfg();
    cfg.kp = 100.0;
    rjc_pid_init(&pid, &cfg);
    CHECK_NEAR(rjc_pid_update(&pid, 1.0, 0.0), 10.0, 1e-12);
    CHECK_NEAR(rjc_pid_update(&pid, -1.0, 0.0), -10.0, 1e-12);
}

static void test_integral_accumulates(void)
{
    rjc_pid_t pid;
    rjc_pid_config_t cfg = base_cfg();
    cfg.kp = 0.0;
    cfg.ki = 100.0;
    rjc_pid_init(&pid, &cfg);
    /* Integrator updates after output: first call returns 0, then ramps. */
    CHECK_NEAR(rjc_pid_update(&pid, 1.0, 0.0), 0.0, 1e-12);
    CHECK_NEAR(rjc_pid_update(&pid, 1.0, 0.0), 0.1, 1e-12);
    CHECK_NEAR(rjc_pid_update(&pid, 1.0, 0.0), 0.2, 1e-12);
}

static void test_antiwindup_freezes_integrator(void)
{
    rjc_pid_t pid;
    rjc_pid_config_t cfg = base_cfg();
    cfg.kp = 0.0;
    cfg.ki = 1000.0;
    rjc_pid_init(&pid, &cfg);
    /* Drive hard into saturation for 100 ticks. */
    for (int k = 0; k < 100; k++) {
        (void)rjc_pid_update(&pid, 100.0, 0.0);
    }
    /* Integrator must be clamped near out_max, not ki*e*t = 10000. */
    CHECK(pid.integ <= cfg.out_max + 1.0);
    /* Recovery after the error reverses must be immediate-ish: within a
     * few ticks the output must leave the positive rail. */
    double u = 0.0;
    for (int k = 0; k < 5; k++) {
        u = rjc_pid_update(&pid, -1.0, 0.0);
    }
    CHECK(u < cfg.out_max);
}

static void test_no_derivative_kick_on_first_sample(void)
{
    rjc_pid_t pid;
    rjc_pid_config_t cfg = base_cfg();
    cfg.kp = 0.0;
    cfg.kd = 1.0;
    rjc_pid_init(&pid, &cfg);
    /* Large initial error but no previous sample: derivative must be 0. */
    CHECK_NEAR(rjc_pid_update(&pid, 5.0, 0.0), 0.0, 1e-12);
}

static void test_derivative_filter_smooths(void)
{
    rjc_pid_t pid_nf;
    rjc_pid_t pid_f;
    rjc_pid_config_t cfg = base_cfg();
    cfg.kp = 0.0;
    cfg.kd = 1.0;
    /* Wide rails: the point is to compare derivative terms, and the
     * unfiltered spike (kd * 1000) must not be masked by saturation. */
    cfg.out_min = -1.0e6;
    cfg.out_max = 1.0e6;
    rjc_pid_init(&pid_nf, &cfg);
    cfg.d_tau = 0.01;
    rjc_pid_init(&pid_f, &cfg);
    (void)rjc_pid_update(&pid_nf, 0.0, 0.0);
    (void)rjc_pid_update(&pid_f, 0.0, 0.0);
    /* Step in error: unfiltered derivative spikes, filtered is smaller. */
    double u_nf = rjc_pid_update(&pid_nf, 1.0, 0.0);
    double u_f = rjc_pid_update(&pid_f, 1.0, 0.0);
    CHECK(u_f < u_nf);
    CHECK(u_f > 0.0);
}

static void test_reset_clears_state(void)
{
    rjc_pid_t pid;
    rjc_pid_config_t cfg = base_cfg();
    cfg.ki = 50.0;
    rjc_pid_init(&pid, &cfg);
    for (int k = 0; k < 10; k++) {
        (void)rjc_pid_update(&pid, 1.0, 0.0);
    }
    rjc_pid_reset(&pid);
    CHECK_NEAR(pid.integ, 0.0, 1e-15);
    CHECK(!pid.initialised);
    CHECK_NEAR(rjc_pid_update(&pid, 1.0, 0.0), 2.0, 1e-12);
}

int main(void)
{
    RUN_TEST(test_proportional_action);
    RUN_TEST(test_output_saturation);
    RUN_TEST(test_integral_accumulates);
    RUN_TEST(test_antiwindup_freezes_integrator);
    RUN_TEST(test_no_derivative_kick_on_first_sample);
    RUN_TEST(test_derivative_filter_smooths);
    RUN_TEST(test_reset_clears_state);
    return TEST_SUMMARY();
}
