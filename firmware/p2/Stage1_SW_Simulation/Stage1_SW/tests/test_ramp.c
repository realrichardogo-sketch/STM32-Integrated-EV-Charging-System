/*
 * test_ramp.c - unit tests for the reference slew limiter (src/ramp.c).
 *
 * Coverage map (S1-3 authorization section 5):
 *   1 init                      test_init
 *   2 reset to zero             test_reset
 *   3/4/5 0->2/5/8 V            test_ramp_0_to_2, test_ramp_0_to_5, test_ramp_0_to_8
 *   6 exact 2000 steps          test_exact_2000_steps_0_to_8
 *   7 8->2 V                    test_ramp_8_to_2
 *   8 no overshoot              test_no_overshoot_non_multiple (+ every ramp via run_to_target_)
 *   9 unchanged after done      test_hold_after_completion
 *  10 retarget while rising     test_retarget_during_upward
 *  11 retarget while falling    test_retarget_during_downward
 *  12 already at target         test_already_at_target
 *  13 invalid rate              test_invalid_rate
 *  14 invalid Ts                test_invalid_period
 *  15 NaN / Inf / bad values    test_nonfinite_and_out_of_range
 *  16 NULL                      test_null_pointers
 *  extra                        test_independent_instances
 */
#include <float.h>
#include <stdint.h>

#include "config.h"
#include "ramp.h"
#include "test_util.h"

static const float k_step = P2_CFG_RAMP_RATE_V_PER_S * P2_CFG_CONTROL_PERIOD_S;   /* 0.004 V */
#define VTOL (2.0e-6f)        /* reference tolerance vs exact decimal values (~2 ulp at 8 V) */

static void init_or_fail_(ramp_t *r)
{
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_init(r, P2_CFG_RAMP_RATE_V_PER_S, P2_CFG_CONTROL_PERIOD_S));
}

/* Step until the target is reached (max_steps guard). Checks on EVERY step: at most one step of
 * motion, motion only toward the target (monotonic), never beyond the target, finite values.
 * Returns the number of ramp_step() calls needed; 0 if already at target. */
static int run_to_target_(ramp_t *r, int max_steps)
{
    const float target = r->target_v;
    const float start = r->value_v;
    const bool rising = target > start;
    float prev = start;
    int n = 0;
    while (!ramp_at_target(r)) {
        if (n >= max_steps) {
            TEST_FAIL_MSG("target %.6g not reached within %d steps (value %.9g)",
                          (double)target, max_steps, (double)r->value_v);
            return n;
        }
        float v = ramp_step(r);
        ++n;
        float d = v - prev;
        if (!isfinite(v) || fabsf(d) > k_step * (1.0f + RAMP_SNAP_TOL_REL) + 1.0e-6f) {
            TEST_FAIL_MSG("step %d moved %.9g V (more than one step)", n, (double)d);
        }
        if ((rising && (v < prev || v > target)) || (!rising && (v > prev || v < target))) {
            TEST_FAIL_MSG("step %d: non-monotonic or overshoot (prev %.9g, v %.9g, target %.9g)",
                          n, (double)prev, (double)v, (double)target);
        }
        prev = v;
    }
    g_test_checks += n;
    return n;
}

/* ---------------------------------------------------------------------------------------- 1 */
static void test_init(void)
{
    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_INIT_MARKER, r.init_marker);
    TEST_ASSERT_FLOAT_BITEQ(40.0f * 0.0001f, r.step_v);           /* 0.004 V per step */
    TEST_ASSERT_FLOAT_NEAR(0.004f, r.step_v, 1.0e-9f);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, r.value_v);                     /* initial reference 0 V */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, r.target_v);
    TEST_ASSERT(ramp_at_target(&r));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, ramp_step(&r));                 /* no motion without a target */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, r.value_v);
    /* other valid configurations compute their own step */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_init(&r, 80.0f, 50.0e-6f));
    TEST_ASSERT_FLOAT_BITEQ(80.0f * 50.0e-6f, r.step_v);
}

/* ---------------------------------------------------------------------------------------- 2 */
static void test_reset(void)
{
    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 8.0f));
    for (int k = 0; k < 750; ++k) {
        (void)ramp_step(&r);
    }
    TEST_ASSERT_FLOAT_NEAR(3.0f, r.value_v, VTOL);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, 0.0f));            /* new start: 0 V (D6) */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, r.value_v);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, r.target_v);
    TEST_ASSERT(ramp_at_target(&r));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, ramp_step(&r));                 /* stays at 0 V */
    /* after reset a full start takes the full time again */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 2.0f));
    TEST_ASSERT_INT_EQ(500, run_to_target_(&r, 10000));
    /* reset to other valid values holds there */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, 8.0f));
    TEST_ASSERT_FLOAT_BITEQ(8.0f, r.value_v);
    TEST_ASSERT(ramp_at_target(&r));
}

/* ------------------------------------------------------------------------------------ 3/4/5 */
static void check_start_ramp_(float target, int expected_steps)
{
    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, target));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, r.value_v);                     /* set_target does not jump */
    /* intermediate values: k steps -> k * 4 mV */
    const int probes[] = {1, 2, 10, 100, expected_steps / 2, expected_steps - 1};
    int done = 0;
    for (unsigned i = 0; i < sizeof probes / sizeof probes[0]; ++i) {
        while (done < probes[i]) {
            (void)ramp_step(&r);
            ++done;
        }
        TEST_ASSERT_FLOAT_NEAR(0.004f * (float)probes[i], r.value_v, VTOL);
        TEST_ASSERT(!ramp_at_target(&r));
    }
    TEST_ASSERT_FLOAT_BITEQ(target, ramp_step(&r));               /* final step snaps exactly */
    ++done;
    TEST_ASSERT_INT_EQ(expected_steps, done);
    TEST_ASSERT(ramp_at_target(&r));
    /* duration in time */
    TEST_ASSERT_FLOAT_NEAR(target / P2_CFG_RAMP_RATE_V_PER_S,
                           (float)done * P2_CFG_CONTROL_PERIOD_S, 1.0e-6f);
    /* the same ramp checked step-by-step for monotonicity / step size / no overshoot */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, 0.0f));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, target));
    TEST_ASSERT_INT_EQ(expected_steps, run_to_target_(&r, 100000));
}

static void test_ramp_0_to_2(void) { check_start_ramp_(2.0f, 500); }     /*  50 ms */
static void test_ramp_0_to_5(void) { check_start_ramp_(5.0f, 1250); }    /* 125 ms */
static void test_ramp_0_to_8(void) { check_start_ramp_(8.0f, 2000); }    /* 200 ms */

/* ---------------------------------------------------------------------------------------- 6 */
static void test_exact_2000_steps_0_to_8(void)
{
    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 8.0f));
    for (int k = 0; k < 1999; ++k) {
        (void)ramp_step(&r);
    }
    TEST_ASSERT(!ramp_at_target(&r));                             /* not early */
    TEST_ASSERT_FLOAT_NEAR(7.996f, r.value_v, VTOL);              /* no accumulated drift */
    TEST_ASSERT_FLOAT_BITEQ(8.0f, ramp_step(&r));                 /* step 2000: exactly 8 V */
    TEST_ASSERT(ramp_at_target(&r));
    TEST_ASSERT_FLOAT_BITEQ(8.0f, ramp_step(&r));                 /* step 2001: unchanged */
}

/* ---------------------------------------------------------------------------------------- 7 */
static void test_ramp_8_to_2(void)
{
    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, 8.0f));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 2.0f));
    TEST_ASSERT_FLOAT_BITEQ(8.0f, r.value_v);
    TEST_ASSERT_FLOAT_NEAR(7.996f, ramp_step(&r), VTOL);
    for (int k = 1; k < 750; ++k) {
        (void)ramp_step(&r);
    }
    TEST_ASSERT_FLOAT_NEAR(5.0f, r.value_v, VTOL);                /* half way after 75 ms */
    for (int k = 750; k < 1499; ++k) {
        (void)ramp_step(&r);
    }
    TEST_ASSERT_FLOAT_NEAR(2.004f, r.value_v, VTOL);
    TEST_ASSERT(!ramp_at_target(&r));
    TEST_ASSERT_FLOAT_BITEQ(2.0f, ramp_step(&r));                 /* step 1500 = 150 ms */
    TEST_ASSERT(ramp_at_target(&r));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, 8.0f));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 2.0f));
    TEST_ASSERT_INT_EQ(1500, run_to_target_(&r, 100000));
}

/* ---------------------------------------------------------------------------------------- 8 */
static void test_no_overshoot_non_multiple(void)
{
    /* 0 -> 2.0021 V is 500.525 steps: 500 full steps, then a 2.1 mV final step onto the target */
    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 2.0021f));
    for (int k = 0; k < 500; ++k) {
        (void)ramp_step(&r);
    }
    TEST_ASSERT_FLOAT_NEAR(2.0f, r.value_v, VTOL);
    TEST_ASSERT(r.value_v < 2.0021f);
    TEST_ASSERT_FLOAT_BITEQ(2.0021f, ramp_step(&r));
    TEST_ASSERT(ramp_at_target(&r));
    /* downward, non-multiple: 7.9999 -> 2 V */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, 7.9999f));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 2.0f));
    TEST_ASSERT_INT_EQ(1500, run_to_target_(&r, 100000));
    TEST_ASSERT_FLOAT_BITEQ(2.0f, r.value_v);
    /* many start/target pairs: never overshoot, always end exactly on target */
    uint32_t s = 7u;
    for (int i = 0; i < 300; ++i) {
        s = s * 1664525u + 1013904223u;
        float a = 8.0f * (float)(s >> 8) * (1.0f / 16777216.0f);
        s = s * 1664525u + 1013904223u;
        float b = 2.0f + 6.0f * (float)(s >> 8) * (1.0f / 16777216.0f);
        TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, a));
        TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, b));
        (void)run_to_target_(&r, 100000);
        TEST_ASSERT_FLOAT_BITEQ(b, r.value_v);
    }
}

/* ---------------------------------------------------------------------------------------- 9 */
static void test_hold_after_completion(void)
{
    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 5.0f));
    TEST_ASSERT_INT_EQ(1250, run_to_target_(&r, 100000));
    int changed = 0;
    for (int k = 0; k < 10000; ++k) {
        float v = ramp_step(&r);
        if (memcmp(&v, &(float){5.0f}, sizeof v) != 0) {
            ++changed;
        }
    }
    TEST_ASSERT_INT_EQ(0, changed);
    TEST_ASSERT(ramp_at_target(&r));
}

/* --------------------------------------------------------------------------------------- 10 */
static void test_retarget_during_upward(void)
{
    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 8.0f));
    for (int k = 0; k < 1000; ++k) {
        (void)ramp_step(&r);
    }
    const float v_before = r.value_v;                             /* 4.0 V after 100 ms */
    TEST_ASSERT_FLOAT_NEAR(4.0f, v_before, VTOL);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 5.0f));       /* lower target, still above */
    TEST_ASSERT_FLOAT_BITEQ(v_before, r.value_v);                 /* no immediate change */
    TEST_ASSERT_FLOAT_NEAR(4.004f, ramp_step(&r), VTOL);          /* continues from 4.0 V */
    TEST_ASSERT_INT_EQ(249, run_to_target_(&r, 100000));          /* 250 steps in total for 1 V */
    TEST_ASSERT_FLOAT_BITEQ(5.0f, r.value_v);
    /* reverse direction during an upward ramp: 5 -> 8, at 6 V retarget to 2 V */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 8.0f));
    for (int k = 0; k < 250; ++k) {
        (void)ramp_step(&r);
    }
    TEST_ASSERT_FLOAT_NEAR(6.0f, r.value_v, VTOL);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 2.0f));
    TEST_ASSERT_FLOAT_NEAR(6.0f, r.value_v, VTOL);
    TEST_ASSERT_FLOAT_NEAR(5.996f, ramp_step(&r), VTOL);          /* turns around, no jump */
    TEST_ASSERT_INT_EQ(999, run_to_target_(&r, 100000));          /* 4 V down = 1000 steps */
    /* re-sending the SAME target mid-ramp does not restart the timing */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, 0.0f));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 8.0f));
    for (int k = 0; k < 100; ++k) {
        (void)ramp_step(&r);
    }
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 8.0f));
    TEST_ASSERT_INT_EQ(1900, run_to_target_(&r, 100000));
}

/* --------------------------------------------------------------------------------------- 11 */
static void test_retarget_during_downward(void)
{
    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, 8.0f));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 2.0f));
    for (int k = 0; k < 500; ++k) {
        (void)ramp_step(&r);
    }
    TEST_ASSERT_FLOAT_NEAR(6.0f, r.value_v, VTOL);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 3.0f));       /* higher target, still below */
    TEST_ASSERT_FLOAT_NEAR(6.0f, r.value_v, VTOL);
    TEST_ASSERT_INT_EQ(750, run_to_target_(&r, 100000));          /* 3 V down */
    TEST_ASSERT_FLOAT_BITEQ(3.0f, r.value_v);
    /* reverse direction during a downward ramp: 3 -> 2, at 2.5 V retarget to 7 V */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 2.0f));
    for (int k = 0; k < 125; ++k) {
        (void)ramp_step(&r);
    }
    TEST_ASSERT_FLOAT_NEAR(2.5f, r.value_v, VTOL);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 7.0f));
    TEST_ASSERT_FLOAT_NEAR(2.504f, ramp_step(&r), VTOL);
    TEST_ASSERT_INT_EQ(1124, run_to_target_(&r, 100000));         /* 4.5 V up = 1125 steps */
    TEST_ASSERT_FLOAT_BITEQ(7.0f, r.value_v);
}

/* --------------------------------------------------------------------------------------- 12 */
static void test_already_at_target(void)
{
    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, 5.0f));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 5.0f));
    TEST_ASSERT(ramp_at_target(&r));
    TEST_ASSERT_INT_EQ(0, run_to_target_(&r, 10));
    for (int k = 0; k < 1000; ++k) {
        TEST_ASSERT_FLOAT_BITEQ(5.0f, ramp_step(&r));
    }
    /* target within the snap tolerance of the present value: reached on the next step */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 5.001f));
    TEST_ASSERT_FLOAT_BITEQ(5.001f, ramp_step(&r));
    TEST_ASSERT(ramp_at_target(&r));
}

/* --------------------------------------------------------------------------------------- 13 */
static void expect_init_rejected_(float rate, float ts, const char *what)
{
    ramp_t r;
    ramp_status_t st = ramp_init(&r, rate, ts);
    ++g_test_checks;
    if (st != RAMP_ERR_PARAM) {
        TEST_FAIL_MSG("init '%s' returned %d, expected RAMP_ERR_PARAM", what, (int)st);
    }
    /* rejected object is safe: 0 V, no motion, all other calls refused */
    TEST_ASSERT(r.init_marker != RAMP_INIT_MARKER);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, r.value_v);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, r.step_v);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, ramp_step(&r));
    TEST_ASSERT(!ramp_at_target(&r));
    TEST_ASSERT_INT_EQ(RAMP_ERR_NOT_INIT, ramp_set_target(&r, 5.0f));
    TEST_ASSERT_INT_EQ(RAMP_ERR_NOT_INIT, ramp_reset(&r, 0.0f));
}

static void test_invalid_rate(void)
{
    const float ts = P2_CFG_CONTROL_PERIOD_S;
    expect_init_rejected_(0.0f, ts, "rate 0");
    expect_init_rejected_(-0.0f, ts, "rate -0");
    expect_init_rejected_(-40.0f, ts, "rate negative");
    expect_init_rejected_(RAMP_RATE_MAX_VPS * 2.0f, ts, "rate too large");
    expect_init_rejected_(0.05f, ts, "rate gives step < RAMP_STEP_MIN_V");   /* 5 uV per step */
    ramp_t r;                                                     /* boundary that is valid */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_init(&r, 0.1f, ts));         /* 10 uV per step */
    /* re-init of a working ramp with a bad rate disables it */
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 8.0f));
    (void)ramp_step(&r);
    TEST_ASSERT_INT_EQ(RAMP_ERR_PARAM, ramp_init(&r, -1.0f, ts));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, ramp_step(&r));
}

/* --------------------------------------------------------------------------------------- 14 */
static void test_invalid_period(void)
{
    const float rate = P2_CFG_RAMP_RATE_V_PER_S;
    expect_init_rejected_(rate, 0.0f, "Ts 0");
    expect_init_rejected_(rate, -100.0e-6f, "Ts negative");
    expect_init_rejected_(rate, RAMP_TS_MIN_S * 0.5f, "Ts too small");
    expect_init_rejected_(rate, RAMP_TS_MAX_S * 2.0f, "Ts too large");
    ramp_t r;
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_init(&r, rate, RAMP_TS_MAX_S));   /* boundary valid */
}

/* --------------------------------------------------------------------------------------- 15 */
static void test_nonfinite_and_out_of_range(void)
{
    expect_init_rejected_(NAN, P2_CFG_CONTROL_PERIOD_S, "rate NaN");
    expect_init_rejected_(INFINITY, P2_CFG_CONTROL_PERIOD_S, "rate +Inf");
    expect_init_rejected_(-INFINITY, P2_CFG_CONTROL_PERIOD_S, "rate -Inf");
    expect_init_rejected_(P2_CFG_RAMP_RATE_V_PER_S, NAN, "Ts NaN");
    expect_init_rejected_(P2_CFG_RAMP_RATE_V_PER_S, INFINITY, "Ts Inf");

    ramp_t r;
    init_or_fail_(&r);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 6.0f));
    for (int k = 0; k < 10; ++k) {
        (void)ramp_step(&r);
    }
    const float v = r.value_v;
    /* invalid targets are rejected; target and value unchanged */
    const float bad_targets[] = {NAN, INFINITY, -INFINITY, 0.0f, 1.999f, 8.001f, -2.0f, FLT_MAX};
    for (unsigned i = 0; i < sizeof bad_targets / sizeof bad_targets[0]; ++i) {
        TEST_ASSERT_INT_EQ(RAMP_ERR_PARAM, ramp_set_target(&r, bad_targets[i]));
        TEST_ASSERT_FLOAT_BITEQ(6.0f, r.target_v);
        TEST_ASSERT_FLOAT_BITEQ(v, r.value_v);
    }
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 2.0f));       /* range boundaries valid */
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&r, 8.0f));
    /* invalid reset values -> safe 0 V reference, error reported */
    const float bad_resets[] = {NAN, INFINITY, -INFINITY, -0.001f, 8.001f};
    for (unsigned i = 0; i < sizeof bad_resets / sizeof bad_resets[0]; ++i) {
        TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&r, 4.0f));
        TEST_ASSERT_INT_EQ(RAMP_ERR_PARAM, ramp_reset(&r, bad_resets[i]));
        TEST_ASSERT_FLOAT_BITEQ(0.0f, r.value_v);
        TEST_ASSERT_FLOAT_BITEQ(0.0f, r.target_v);
        TEST_ASSERT(ramp_at_target(&r));
        TEST_ASSERT(isfinite(ramp_step(&r)));
    }
}

/* --------------------------------------------------------------------------------------- 16 */
static void test_null_pointers(void)
{
    TEST_ASSERT_INT_EQ(RAMP_ERR_NULL, ramp_init(NULL, 40.0f, 100.0e-6f));
    TEST_ASSERT_INT_EQ(RAMP_ERR_NULL, ramp_reset(NULL, 0.0f));
    TEST_ASSERT_INT_EQ(RAMP_ERR_NULL, ramp_set_target(NULL, 5.0f));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, ramp_step(NULL));
    TEST_ASSERT(!ramp_at_target(NULL));
    ramp_t zeroed = {0};                                          /* never initialized */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, ramp_step(&zeroed));
    TEST_ASSERT(!ramp_at_target(&zeroed));
    TEST_ASSERT_INT_EQ(RAMP_ERR_NOT_INIT, ramp_set_target(&zeroed, 5.0f));
    TEST_ASSERT_INT_EQ(RAMP_ERR_NOT_INIT, ramp_reset(&zeroed, 0.0f));
}

/* ------------------------------------------------------------------------------------- extra */
static void test_independent_instances(void)
{
    ramp_t a, b;
    init_or_fail_(&a);
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_init(&b, 20.0f, P2_CFG_CONTROL_PERIOD_S));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&a, 8.0f));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_reset(&b, 8.0f));
    TEST_ASSERT_INT_EQ(RAMP_OK, ramp_set_target(&b, 2.0f));
    for (int k = 0; k < 1000; ++k) {                              /* interleaved */
        (void)ramp_step(&a);
        (void)ramp_step(&b);
    }
    TEST_ASSERT_FLOAT_NEAR(4.0f, a.value_v, VTOL);                /* 40 V/s for 100 ms */
    TEST_ASSERT_FLOAT_NEAR(6.0f, b.value_v, VTOL);                /* 20 V/s down for 100 ms */
}

int main(void)
{
    printf("== test_ramp ==\n");
    RUN_TEST(test_init);
    RUN_TEST(test_reset);
    RUN_TEST(test_ramp_0_to_2);
    RUN_TEST(test_ramp_0_to_5);
    RUN_TEST(test_ramp_0_to_8);
    RUN_TEST(test_exact_2000_steps_0_to_8);
    RUN_TEST(test_ramp_8_to_2);
    RUN_TEST(test_no_overshoot_non_multiple);
    RUN_TEST(test_hold_after_completion);
    RUN_TEST(test_retarget_during_upward);
    RUN_TEST(test_retarget_during_downward);
    RUN_TEST(test_already_at_target);
    RUN_TEST(test_invalid_rate);
    RUN_TEST(test_invalid_period);
    RUN_TEST(test_nonfinite_and_out_of_range);
    RUN_TEST(test_null_pointers);
    RUN_TEST(test_independent_instances);
    return TEST_REPORT();
}
