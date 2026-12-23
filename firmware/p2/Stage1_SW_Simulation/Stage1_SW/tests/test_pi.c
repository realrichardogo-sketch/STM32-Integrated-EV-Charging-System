/*
 * test_pi.c - unit tests for the positional PI controller (src/pi.c).
 *
 * Coverage map (authorization section 4):
 *   1 init valid            test_init_valid_defaults, test_init_reports_rev_b_first_step
 *   2 reset                 test_reset_behaviour
 *   3 P-only                test_proportional_only
 *   4 integral accumulation test_integral_accumulation
 *   5 Ts scaling            test_control_period_scaling
 *   6 lower saturation      test_lower_saturation
 *   7 upper saturation      test_upper_saturation
 *   8 integrator clamp      test_integrator_clamping, test_integrator_invariant_random
 *   9 anti-windup high      test_antiwindup_upper
 *  10 anti-windup low       test_antiwindup_lower
 *  11 recovery high         test_recovery_from_upper
 *  12 recovery low          test_recovery_from_lower
 *  13 zero error            test_zero_error
 *  14 invalid config        test_invalid_parameters, test_uninitialized_and_null, test_nonfinite_error
 *  15 no hidden state       test_independent_instances
 *  boundary / regression    test_exact_limit_boundary, test_large_integral_step_reaches_limit,
 *                           test_huge_finite_error
 */
#include <float.h>
#include <stdint.h>

#include "config.h"
#include "pi.h"
#include "test_util.h"

static pi_params_t params_(float kp, float ki, float ts, float lo, float hi)
{
    pi_params_t p;
    p.kp = kp;
    p.ki = ki;
    p.ts_s = ts;
    p.out_min = lo;
    p.out_max = hi;
    return p;
}

static void init_or_fail_(pi_t *pi, const pi_params_t *p)
{
    pi_status_t st = pi_init(pi, p);
    TEST_ASSERT_INT_EQ(PI_OK, st);
}

/* deterministic pseudo-random generator for property tests (no libc rand state) */
static uint32_t lcg_(uint32_t *s)
{
    *s = (*s * 1664525u) + 1013904223u;
    return *s;
}
static float lcg_float_(uint32_t *s, float lo, float hi)
{
    float u = (float)(lcg_(s) >> 8) * (1.0f / 16777216.0f);
    return lo + (hi - lo) * u;
}

/* ---------------------------------------------------------------------------------------- 1 */
static void test_init_valid_defaults(void)
{
    pi_params_t p;
    pi_t pi;
    TEST_ASSERT_INT_EQ(PI_OK, pi_params_default(&p));
    TEST_ASSERT_FLOAT_BITEQ(P2_CFG_PI_KP, p.kp);
    TEST_ASSERT_FLOAT_BITEQ(P2_CFG_PI_KI, p.ki);
    TEST_ASSERT_FLOAT_BITEQ(P2_CFG_CONTROL_PERIOD_S, p.ts_s);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, p.out_min);
    TEST_ASSERT_FLOAT_BITEQ(0.80f, p.out_max);
    init_or_fail_(&pi, &p);
    TEST_ASSERT(pi_is_initialized(&pi));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));    /* integrator starts at out_min */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_output(&pi));
    TEST_ASSERT_INT_EQ(PI_SAT_NONE, pi_get_saturation(&pi));
    TEST_ASSERT(!pi_integration_held(&pi));
    TEST_ASSERT_FLOAT_BITEQ(P2_CFG_PI_KI * P2_CFG_CONTROL_PERIOD_S, pi.ki_ts);
    TEST_ASSERT_INT_EQ(0, pi.nonfinite_errors);
}

static void test_init_reports_rev_b_first_step(void)
{
    /* Rev B gains, 1 V error from rest: u = 0.01*1 + 0.0021*1 = 0.0121 */
    pi_params_t p;
    pi_t pi;
    (void)pi_params_default(&p);
    init_or_fail_(&pi, &p);
    float u = pi_step(&pi, 1.0f);
    TEST_ASSERT_FLOAT_NEAR(0.0121f, u, 1.0e-7f);
    TEST_ASSERT_FLOAT_NEAR(0.0021f, pi_get_integrator(&pi), 1.0e-9f);
    TEST_ASSERT_INT_EQ(PI_SAT_NONE, pi_get_saturation(&pi));
}

/* ---------------------------------------------------------------------------------------- 2 */
static void test_reset_behaviour(void)
{
    pi_params_t p = params_(0.01f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    for (int k = 0; k < 50; ++k) {
        (void)pi_step(&pi, 2.0f);
    }
    TEST_ASSERT(pi_get_integrator(&pi) > 0.0f);

    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.3f));
    TEST_ASSERT_FLOAT_BITEQ(0.3f, pi_get_integrator(&pi));
    TEST_ASSERT_FLOAT_BITEQ(0.3f, pi_get_output(&pi));         /* output for zero error */
    TEST_ASSERT_INT_EQ(PI_SAT_NONE, pi_get_saturation(&pi));
    TEST_ASSERT(!pi_integration_held(&pi));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi.p_term);

    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.0f));            /* every start: integrator 0 (D6) */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));

    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, -1.0f));           /* clamped to out_min */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 5.0f));            /* clamped to out_max */
    TEST_ASSERT_FLOAT_BITEQ(0.8f, pi_get_integrator(&pi));

    TEST_ASSERT_INT_EQ(PI_ERR_PARAM, pi_reset(&pi, NAN));      /* rejected, safe minimum */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));
    TEST_ASSERT_INT_EQ(PI_ERR_PARAM, pi_reset(&pi, INFINITY));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));
    TEST_ASSERT(pi_is_initialized(&pi));                       /* reset never de-initializes */

    /* Reset reproduces the post-init trajectory exactly */
    pi_t fresh;
    init_or_fail_(&fresh, &p);
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.0f));
    for (int k = 0; k < 20; ++k) {
        float e = 0.1f * (float)(k - 10);
        TEST_ASSERT_FLOAT_BITEQ(pi_step(&fresh, e), pi_step(&pi, e));
    }
}

/* ---------------------------------------------------------------------------------------- 3 */
static void test_proportional_only(void)
{
    pi_params_t p = params_(0.01f, 0.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    TEST_ASSERT_FLOAT_NEAR(0.10f, pi_step(&pi, 10.0f), 1.0e-7f);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));     /* Ki = 0: integrator never moves */

    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.4f));            /* P around an operating point */
    TEST_ASSERT_FLOAT_NEAR(0.50f, pi_step(&pi, 10.0f), 1.0e-6f);
    TEST_ASSERT_FLOAT_NEAR(0.30f, pi_step(&pi, -10.0f), 1.0e-6f);
    TEST_ASSERT_FLOAT_NEAR(0.40f + 0.01f * 3.3f, pi_step(&pi, 3.3f), 1.0e-6f);
    TEST_ASSERT_FLOAT_BITEQ(0.4f, pi_get_integrator(&pi));
    TEST_ASSERT_FLOAT_NEAR(0.033f, pi.p_term, 1.0e-7f);
}

/* ---------------------------------------------------------------------------------------- 4 */
static void test_integral_accumulation(void)
{
    pi_params_t p = params_(0.0f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    /* first step is exact: 0 + ki_ts * 1 */
    (void)pi_step(&pi, 1.0f);
    TEST_ASSERT_FLOAT_BITEQ(pi.ki_ts, pi_get_integrator(&pi));
    /* 100 steps of 1 V: 100 * 0.0021 = 0.21 */
    for (int k = 1; k < 100; ++k) {
        (void)pi_step(&pi, 1.0f);
    }
    TEST_ASSERT_FLOAT_NEAR(0.21f, pi_get_integrator(&pi), 2.0e-6f);
    TEST_ASSERT_FLOAT_NEAR(0.21f, pi_get_output(&pi), 2.0e-6f);
    /* negative errors integrate back down */
    for (int k = 0; k < 50; ++k) {
        (void)pi_step(&pi, -1.0f);
    }
    TEST_ASSERT_FLOAT_NEAR(0.105f, pi_get_integrator(&pi), 2.0e-6f);
    /* continuous-time check: 10 mV for 0.1 s -> Ki * e * t = 21 * 0.01 * 0.1 = 0.021 */
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.0f));
    for (int k = 0; k < 1000; ++k) {
        (void)pi_step(&pi, 0.01f);
    }
    TEST_ASSERT_FLOAT_NEAR(0.021f, pi_get_integrator(&pi), 1.0e-6f);
}

/* ---------------------------------------------------------------------------------------- 5 */
static void test_control_period_scaling(void)
{
    pi_params_t p1 = params_(0.0f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_params_t p2 = params_(0.0f, 21.0f, 200.0e-6f, 0.0f, 0.8f);
    pi_t a, b;
    init_or_fail_(&a, &p1);
    init_or_fail_(&b, &p2);
    TEST_ASSERT_FLOAT_BITEQ(21.0f * 100.0e-6f, a.ki_ts);
    TEST_ASSERT_FLOAT_BITEQ(2.0f * a.ki_ts, b.ki_ts);           /* exact power-of-two scaling */
    (void)pi_step(&a, 0.5f);
    (void)pi_step(&b, 0.5f);
    TEST_ASSERT_FLOAT_BITEQ(2.0f * pi_get_integrator(&a), pi_get_integrator(&b));
    /* the same elapsed time gives the same integral: 2N steps of Ts == N steps of 2Ts */
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&a, 0.0f));
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&b, 0.0f));
    for (int k = 0; k < 400; ++k) {
        (void)pi_step(&a, 0.25f);
    }
    for (int k = 0; k < 200; ++k) {
        (void)pi_step(&b, 0.25f);
    }
    TEST_ASSERT_FLOAT_NEAR(pi_get_integrator(&a), pi_get_integrator(&b), 1.0e-6f);
    TEST_ASSERT_FLOAT_NEAR(21.0f * 0.25f * 0.04f, pi_get_integrator(&a), 1.0e-6f);  /* 0.21 */
}

/* ---------------------------------------------------------------------------------------- 6 */
static void test_lower_saturation(void)
{
    pi_params_t p = params_(0.01f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    float u = pi_step(&pi, -3.0f);           /* P = -0.03 with integrator at 0 */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, u);
    TEST_ASSERT_INT_EQ(PI_SAT_LOW, pi_get_saturation(&pi));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));
    TEST_ASSERT(u >= p.out_min);
}

/* ---------------------------------------------------------------------------------------- 7 */
static void test_upper_saturation(void)
{
    pi_params_t p = params_(0.01f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.79f));
    float u = pi_step(&pi, 5.0f);            /* P = 0.05 -> unclamped 0.84 */
    TEST_ASSERT_FLOAT_BITEQ(0.8f, u);
    TEST_ASSERT_INT_EQ(PI_SAT_HIGH, pi_get_saturation(&pi));
    TEST_ASSERT(u <= p.out_max);
}

/* ---------------------------------------------------------------------------------------- 8 */
static void test_integrator_clamping(void)
{
    /* Kp = 0, very large Ki: one 1 V step would add 50 duty; the integrator must stop at 0.8 */
    pi_params_t p = params_(0.0f, 500000.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    TEST_ASSERT_FLOAT_BITEQ(0.8f, pi_step(&pi, 1.0f));
    TEST_ASSERT_FLOAT_BITEQ(0.8f, pi_get_integrator(&pi));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(&pi, -1.0f));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));
}

static void test_integrator_invariant_random(void)
{
    /* Property: for any finite error sequence, integrator and output stay inside the limits. */
    pi_params_t p = params_(0.05f, 300.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    uint32_t seed = 12345u;
    int violations = 0;
    for (int k = 0; k < 200000; ++k) {
        float e = lcg_float_(&seed, -20.0f, 20.0f);
        float u = pi_step(&pi, e);
        float i = pi_get_integrator(&pi);
        if (!(u >= 0.0f && u <= 0.8f && i >= 0.0f && i <= 0.8f && isfinite(u) && isfinite(i))) {
            ++violations;
        }
    }
    TEST_ASSERT_INT_EQ(0, violations);
}

/* ---------------------------------------------------------------------------------------- 9 */
static void test_antiwindup_upper(void)
{
    pi_params_t p = params_(0.01f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.79f));
    for (int k = 0; k < 1000; ++k) {           /* 100 ms of +5 V error, output pinned high */
        TEST_ASSERT_FLOAT_BITEQ(0.8f, pi_step(&pi, 5.0f));
    }
    TEST_ASSERT_FLOAT_BITEQ(0.79f, pi_get_integrator(&pi));     /* no wind-up at all */
    TEST_ASSERT(pi_integration_held(&pi));
    TEST_ASSERT_INT_EQ(PI_SAT_HIGH, pi_get_saturation(&pi));
}

/* --------------------------------------------------------------------------------------- 10 */
static void test_antiwindup_lower(void)
{
    pi_params_t p = params_(0.01f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.01f));
    for (int k = 0; k < 1000; ++k) {           /* -5 V error: P = -0.05 drives below 0 */
        TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(&pi, -5.0f));
    }
    TEST_ASSERT_FLOAT_BITEQ(0.01f, pi_get_integrator(&pi));
    TEST_ASSERT(pi_integration_held(&pi));
    TEST_ASSERT_INT_EQ(PI_SAT_LOW, pi_get_saturation(&pi));
}

/* --------------------------------------------------------------------------------------- 11 */
static void test_recovery_from_upper(void)
{
    pi_params_t p = params_(0.01f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    for (int k = 0; k < 5000; ++k) {           /* long +2 V error, P term = 0.02 duty */
        (void)pi_step(&pi, 2.0f);
    }
    /* D8: integration stops once P + I exceeds 0.8, so the integrator is held just above
     * 0.8 - 0.02 = 0.78 (at most one integral step, 2 V x 0.0021 = 0.0042, beyond it) - no wind-up. */
    const float i_sat = pi_get_integrator(&pi);
    TEST_ASSERT(i_sat > 0.78f - 1.0e-6f);
    TEST_ASSERT(i_sat <= 0.78f + 0.0042f + 1.0e-6f);
    TEST_ASSERT(pi_integration_held(&pi));
    TEST_ASSERT_FLOAT_BITEQ(0.8f, pi_get_output(&pi));
    /* error reverses: the very first sample must leave saturation and integrate downwards */
    float u = pi_step(&pi, -0.1f);
    TEST_ASSERT(u < 0.8f);
    TEST_ASSERT(!pi_integration_held(&pi));
    TEST_ASSERT_FLOAT_NEAR(i_sat - 0.0021f * 0.1f, pi_get_integrator(&pi), 1.0e-7f);
    TEST_ASSERT_FLOAT_NEAR(-0.001f + i_sat - 0.00021f, u, 1.0e-6f);
    TEST_ASSERT_INT_EQ(PI_SAT_NONE, pi_get_saturation(&pi));

    /* With Kp = 0 the integrator alone saturates and is clamped exactly at the limit. */
    pi_params_t p0 = params_(0.0f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    init_or_fail_(&pi, &p0);
    for (int k = 0; k < 5000; ++k) {
        (void)pi_step(&pi, 2.0f);
    }
    TEST_ASSERT_FLOAT_BITEQ(0.8f, pi_get_integrator(&pi));
    TEST_ASSERT(pi_step(&pi, -0.1f) < 0.8f);          /* immediate recovery */
}

/* --------------------------------------------------------------------------------------- 12 */
static void test_recovery_from_lower(void)
{
    pi_params_t p = params_(0.01f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    for (int k = 0; k < 5000; ++k) {
        (void)pi_step(&pi, -2.0f);
    }
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));
    float u = pi_step(&pi, 0.1f);
    TEST_ASSERT(u > 0.0f);
    TEST_ASSERT(!pi_integration_held(&pi));
    TEST_ASSERT_FLOAT_NEAR(0.00021f, pi_get_integrator(&pi), 1.0e-9f);
    TEST_ASSERT_FLOAT_NEAR(0.001f + 0.00021f, u, 1.0e-8f);
}

/* --------------------------------------------------------------------------------------- 13 */
static void test_zero_error(void)
{
    pi_params_t p = params_(0.01f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.37f));
    for (int k = 0; k < 10000; ++k) {
        TEST_ASSERT_FLOAT_BITEQ(0.37f, pi_step(&pi, (k & 1) ? 0.0f : -0.0f));
    }
    TEST_ASSERT_FLOAT_BITEQ(0.37f, pi_get_integrator(&pi));
    TEST_ASSERT(!pi_integration_held(&pi));
    TEST_ASSERT_INT_EQ(PI_SAT_NONE, pi_get_saturation(&pi));
}

/* --------------------------------------------------------------------------------------- 14 */
static void expect_invalid_(pi_params_t p, const char *what)
{
    pi_t pi;
    pi_status_t v = pi_params_validate(&p);
    pi_status_t s = pi_init(&pi, &p);
    if (v != PI_ERR_PARAM || s != PI_ERR_PARAM || pi_is_initialized(&pi)) {
        TEST_FAIL_MSG("parameter set '%s' was not rejected (validate=%d init=%d)", what, (int)v, (int)s);
    }
    ++g_test_checks;
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(&pi, 1.0f));          /* unusable object -> zero duty */
}

static void test_invalid_parameters(void)
{
    const float ts = 100.0e-6f;
    expect_invalid_(params_(NAN, 21.0f, ts, 0.0f, 0.8f), "kp NaN");
    expect_invalid_(params_(INFINITY, 21.0f, ts, 0.0f, 0.8f), "kp Inf");
    expect_invalid_(params_(-0.01f, 21.0f, ts, 0.0f, 0.8f), "kp negative");
    expect_invalid_(params_(PI_KP_MAX * 2.0f, 21.0f, ts, 0.0f, 0.8f), "kp too large");
    expect_invalid_(params_(0.01f, NAN, ts, 0.0f, 0.8f), "ki NaN");
    expect_invalid_(params_(0.01f, -21.0f, ts, 0.0f, 0.8f), "ki negative");
    expect_invalid_(params_(0.01f, PI_KI_MAX * 2.0f, ts, 0.0f, 0.8f), "ki too large");
    expect_invalid_(params_(0.01f, 21.0f, 0.0f, 0.0f, 0.8f), "ts zero");
    expect_invalid_(params_(0.01f, 21.0f, -ts, 0.0f, 0.8f), "ts negative");
    expect_invalid_(params_(0.01f, 21.0f, PI_TS_MIN_S * 0.5f, 0.0f, 0.8f), "ts too small");
    expect_invalid_(params_(0.01f, 21.0f, PI_TS_MAX_S * 2.0f, 0.0f, 0.8f), "ts too large");
    expect_invalid_(params_(0.01f, 21.0f, NAN, 0.0f, 0.8f), "ts NaN");
    expect_invalid_(params_(0.01f, 21.0f, ts, -0.1f, 0.8f), "out_min negative");
    expect_invalid_(params_(0.01f, 21.0f, ts, 0.0f, 1.1f), "out_max above 1");
    expect_invalid_(params_(0.01f, 21.0f, ts, 0.5f, 0.5f), "out_min == out_max");
    expect_invalid_(params_(0.01f, 21.0f, ts, 0.8f, 0.0f), "out_min > out_max");
    expect_invalid_(params_(0.01f, 21.0f, ts, NAN, 0.8f), "out_min NaN");
    expect_invalid_(params_(0.01f, 21.0f, ts, 0.0f, NAN), "out_max NaN");

    /* boundary values that ARE valid */
    pi_params_t ok = params_(0.0f, 0.0f, PI_TS_MIN_S, 0.0f, 1.0f);
    TEST_ASSERT_INT_EQ(PI_OK, pi_params_validate(&ok));
    ok = params_(PI_KP_MAX, PI_KI_MAX, PI_TS_MAX_S, 0.0f, 1.0f);
    TEST_ASSERT_INT_EQ(PI_OK, pi_params_validate(&ok));

    /* re-initializing a working controller with bad parameters disables it (no stale gains) */
    pi_params_t good = params_(0.01f, 21.0f, ts, 0.0f, 0.8f);
    pi_params_t bad = params_(0.01f, 21.0f, ts, 0.9f, 0.1f);
    pi_t pi;
    init_or_fail_(&pi, &good);
    (void)pi_step(&pi, 3.0f);
    TEST_ASSERT_INT_EQ(PI_ERR_PARAM, pi_init(&pi, &bad));
    TEST_ASSERT(!pi_is_initialized(&pi));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(&pi, 3.0f));
    TEST_ASSERT_INT_EQ(PI_ERR_NOT_INIT, pi_reset(&pi, 0.2f));
}

static void test_uninitialized_and_null(void)
{
    pi_params_t p;
    (void)pi_params_default(&p);
    TEST_ASSERT_INT_EQ(PI_ERR_NULL, pi_params_default(NULL));
    TEST_ASSERT_INT_EQ(PI_ERR_NULL, pi_params_validate(NULL));
    TEST_ASSERT_INT_EQ(PI_ERR_NULL, pi_init(NULL, &p));
    pi_t pi;
    TEST_ASSERT_INT_EQ(PI_ERR_NULL, pi_init(&pi, NULL));
    TEST_ASSERT(!pi_is_initialized(&pi));
    TEST_ASSERT_INT_EQ(PI_ERR_NULL, pi_reset(NULL, 0.0f));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(NULL, 1.0f));
    TEST_ASSERT(!pi_is_initialized(NULL));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(NULL));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_output(NULL));
    TEST_ASSERT_INT_EQ(PI_SAT_NONE, pi_get_saturation(NULL));
    TEST_ASSERT(!pi_integration_held(NULL));
    pi_t zeroed = {0};                                           /* zero-initialized, never init'ed */
    TEST_ASSERT(!pi_is_initialized(&zeroed));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(&zeroed, 5.0f));
    TEST_ASSERT_INT_EQ(PI_ERR_NOT_INIT, pi_reset(&zeroed, 0.5f));
}

static void test_nonfinite_error(void)
{
    pi_params_t p = params_(0.01f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.5f));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(&pi, NAN));            /* safe minimum duty */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(&pi, INFINITY));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(&pi, -INFINITY));
    TEST_ASSERT_INT_EQ(3, pi.nonfinite_errors);
    TEST_ASSERT_FLOAT_BITEQ(0.5f, pi_get_integrator(&pi));       /* integrator held, not corrupted */
    TEST_ASSERT(pi_integration_held(&pi));
    /* normal operation resumes with the next finite sample */
    TEST_ASSERT_FLOAT_NEAR(0.5f, pi_step(&pi, 0.0f), 0.0f);
    TEST_ASSERT(!pi_integration_held(&pi));
}

static void test_huge_finite_error(void)
{
    pi_params_t p = params_(PI_KP_MAX, PI_KI_MAX, PI_TS_MAX_S, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    const float errs[] = {FLT_MAX, -FLT_MAX, 1.0e30f, -1.0e30f, FLT_MIN, -FLT_MIN, 0.0f};
    for (unsigned k = 0; k < sizeof errs / sizeof errs[0]; ++k) {
        float u = pi_step(&pi, errs[k]);
        TEST_ASSERT(isfinite(u) && u >= 0.0f && u <= 0.8f);
        TEST_ASSERT(isfinite(pi_get_integrator(&pi)));
        TEST_ASSERT(isfinite(pi.p_term));
    }
    TEST_ASSERT_INT_EQ(0, pi.nonfinite_errors);
}

/* --------------------------------------------------------------------------------------- 15 */
static void test_independent_instances(void)
{
    pi_params_t pa = params_(0.01f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_params_t pb = params_(0.02f, 50.0f, 100.0e-6f, 0.1f, 0.6f);
    const pi_params_t pa_copy = pa;
    float ref_a[300], ref_b[300];
    pi_t a, b;

    /* reference: each controller run alone */
    init_or_fail_(&a, &pa);
    for (int k = 0; k < 300; ++k) {
        ref_a[k] = pi_step(&a, 0.03f * (float)(k % 37) - 0.5f);
    }
    init_or_fail_(&b, &pb);
    for (int k = 0; k < 300; ++k) {
        ref_b[k] = pi_step(&b, 2.0f - 0.02f * (float)(k % 53));
    }
    /* interleaved run of two fresh instances must reproduce both sequences bit-exactly */
    init_or_fail_(&a, &pa);
    init_or_fail_(&b, &pb);
    int mismatches = 0;
    for (int k = 0; k < 300; ++k) {
        float ua = pi_step(&a, 0.03f * (float)(k % 37) - 0.5f);
        float ub = pi_step(&b, 2.0f - 0.02f * (float)(k % 53));
        if (memcmp(&ua, &ref_a[k], sizeof ua) != 0 || memcmp(&ub, &ref_b[k], sizeof ub) != 0) {
            ++mismatches;
        }
    }
    TEST_ASSERT_INT_EQ(0, mismatches);
    /* init copies the parameters and never writes to the caller's struct */
    TEST_ASSERT(memcmp(&pa, &pa_copy, sizeof pa) == 0);
    pa.kp = 99.0f;                                    /* later caller changes do not leak in */
    TEST_ASSERT_FLOAT_BITEQ(0.01f, a.params.kp);
}

/* ----------------------------------------------------------------------- boundary / regression */
static void test_exact_limit_boundary(void)
{
    /* Output exactly AT the upper limit with positive error is not "beyond" the limit (strict
     * comparison): integration is allowed and the integrator clamp keeps it at the limit. */
    pi_params_t p = params_(0.0f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.8f));
    TEST_ASSERT_FLOAT_BITEQ(0.8f, pi_step(&pi, 1.0f));
    TEST_ASSERT(!pi_integration_held(&pi));
    TEST_ASSERT_FLOAT_BITEQ(0.8f, pi_get_integrator(&pi));
    TEST_ASSERT_INT_EQ(PI_SAT_NONE, pi_get_saturation(&pi));
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.0f));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(&pi, -1.0f));
    TEST_ASSERT(!pi_integration_held(&pi));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));
}

static void test_large_integral_step_reaches_limit(void)
{
    /* Regression for the candidate-based variant rejected during review: a single integral step
     * that crosses the limit must still drive the output TO the limit, not leave it stuck. */
    pi_params_t p = params_(0.0f, 21.0f, 100.0e-6f, 0.0f, 0.8f);
    pi_t pi;
    init_or_fail_(&pi, &p);
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.5f));
    TEST_ASSERT_FLOAT_BITEQ(0.8f, pi_step(&pi, 1000.0f));       /* +2.1 duty requested */
    TEST_ASSERT_FLOAT_BITEQ(0.8f, pi_get_integrator(&pi));
    TEST_ASSERT_INT_EQ(PI_OK, pi_reset(&pi, 0.5f));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_step(&pi, -1000.0f));
    TEST_ASSERT_FLOAT_BITEQ(0.0f, pi_get_integrator(&pi));
}

int main(void)
{
    printf("== test_pi ==\n");
    RUN_TEST(test_init_valid_defaults);
    RUN_TEST(test_init_reports_rev_b_first_step);
    RUN_TEST(test_reset_behaviour);
    RUN_TEST(test_proportional_only);
    RUN_TEST(test_integral_accumulation);
    RUN_TEST(test_control_period_scaling);
    RUN_TEST(test_lower_saturation);
    RUN_TEST(test_upper_saturation);
    RUN_TEST(test_integrator_clamping);
    RUN_TEST(test_integrator_invariant_random);
    RUN_TEST(test_antiwindup_upper);
    RUN_TEST(test_antiwindup_lower);
    RUN_TEST(test_recovery_from_upper);
    RUN_TEST(test_recovery_from_lower);
    RUN_TEST(test_zero_error);
    RUN_TEST(test_invalid_parameters);
    RUN_TEST(test_uninitialized_and_null);
    RUN_TEST(test_nonfinite_error);
    RUN_TEST(test_huge_finite_error);
    RUN_TEST(test_independent_instances);
    RUN_TEST(test_exact_limit_boundary);
    RUN_TEST(test_large_integral_step_reaches_limit);
    return TEST_REPORT();
}
