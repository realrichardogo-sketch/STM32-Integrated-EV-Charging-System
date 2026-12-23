/*
 * test_buck_model.c - unit tests for the averaged buck plant (simulation/buck_model.c, PC only).
 *
 * Coverage map (S1-7 authorization section 6):
 *   1 zero initial conditions              test_zero_initial
 *   2 zero duty, no stored energy          test_zero_duty_no_energy
 *   3/6 constant duty at 12 V, iL/vC       test_step_response_analytic (ideal, closed form)
 *   4 ideal steady state                   test_ideal_steady_state
 *   5 non-ideal steady state               test_nonideal_steady_state (independent KCL reference)
 *   7 PWM-disabled discharge               test_pwm_disabled_discharge
 *   8 non-negative current (DCM approx.)   test_nonnegative_current
 *   9 convergence h vs h/2                 test_convergence
 *  10 invalid parameters / inputs          test_invalid
 *  extra                                   test_deterministic_and_stable
 *
 * References are derived independently of the model code: the closed-form step response of the
 * ideal 2nd-order L-C-R filter, and the steady state of the non-ideal circuit solved from KCL/KVL
 * with dI/dt = dV/dt = 0 (see nonideal_ref_()).
 */
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "buck_model.h"
#include "test_util.h"

/* double-precision near-check (test_util's helper is float) */
#define ASSERT_NEAR_D(exp, act, tol)                                                       \
    do {                                                                                   \
        const double e_ = (exp), a_ = (act), t_ = (tol);                                   \
        ++g_test_checks;                                                                   \
        if (!(fabs(a_ - e_) <= t_)) {                                                      \
            TEST_FAIL_MSG("%s ~= %s: expected %.12g, got %.12g (tol %.3g)", #exp, #act,   \
                          e_, a_, t_);                                                     \
        }                                                                                  \
    } while (0)

#define H (1.0e-6)

static buck_model_t make_(const buck_params_t *p)
{
    buck_model_t m;
    TEST_ASSERT_INT_EQ(BUCK_OK, buck_init(&m, p));
    return m;
}

static buck_outputs_t out_(const buck_model_t *m)
{
    buck_outputs_t o;
    TEST_ASSERT_INT_EQ(BUCK_OK, buck_outputs(m, &o));
    return o;
}

/* Run for t seconds; returns the minimum iL seen (to check iL >= 0). */
static double run_(buck_model_t *m, double vin, double duty, bool en, double t, double h)
{
    const long n = lround(t / h);
    double imin = m->il_a;
    for (long k = 0; k < n; ++k) {
        if (buck_step(m, vin, duty, en, h) != BUCK_OK) {
            TEST_FAIL_MSG("buck_step failed at step %ld", k);
            return -1.0;
        }
        if (m->il_a < imin) {
            imin = m->il_a;
        }
    }
    return imin;
}

/* Non-ideal CCM steady state from KCL/KVL (independent derivation):
 *   capacitor current 0  -> Vc = Vload, loads draw G*Vload through R6 (RTN), so Vrtn = R6*G*Vload
 *   divider current      = (Vload + Vrtn)/Rdiv
 *   inductor current     = G*Vload + (Vload + Vrtn)/Rdiv
 *   inductor voltage 0   -> D*Vin - (1-D)*Vf = IL*DCR + Vload + Vrtn                         */
static double nonideal_ref_(const buck_params_t *p, double vin, double d, double *il)
{
    const double g = 1.0 / p->r_load_ohm + 1.0 / p->r_bleed_ohm;
    const double gd = 1.0 / p->r_div_ohm;
    const double a = 1.0 + p->r_shunt_ohm * g;               /* Vout_gnd = a * Vload        */
    const double b = g + gd * a;                             /* IL = b * Vload              */
    const double vload = (d * vin - (1.0 - d) * p->v_diode_v) / (b * p->dcr_ohm + a);
    *il = b * vload;
    return vload;
}

/* ---- tests -------------------------------------------------------------------------------- */

static void test_zero_initial(void)
{
    buck_params_t p;
    TEST_ASSERT_INT_EQ(BUCK_OK, buck_params_default(&p));
    const buck_model_t m = make_(&p);
    const buck_outputs_t o = out_(&m);
    const double v[] = { o.il_a, o.vc_v, o.vload_v, o.vout_gnd_v, o.v_rtn_v, o.ishunt_a,
                         o.iload_a, o.icap_a, m.t_s };
    for (unsigned k = 0u; k < sizeof v / sizeof v[0]; ++k) {
        ASSERT_NEAR_D(0.0, v[k], 0.0);
    }
    /* Defaults are the Rev B values (config.h) plus the documented assumptions. */
    ASSERT_NEAR_D(330e-6, p.l_h, 1e-11);
    ASSERT_NEAR_D(0.103, p.dcr_ohm, 1e-8);
    ASSERT_NEAR_D(470e-6, p.c_f, 1e-11);
    ASSERT_NEAR_D(10.0, p.r_load_ohm, 0.0);
    ASSERT_NEAR_D(0.1, p.r_shunt_ohm, 1e-8);
    ASSERT_NEAR_D(0.1, p.esr_ohm, 0.0);
    ASSERT_NEAR_D(0.5, p.v_diode_v, 0.0);
    ASSERT_NEAR_D(1000.0, p.r_bleed_ohm, 0.0);
    ASSERT_NEAR_D(9000.0, p.r_div_ohm, 0.0);
}

static void test_zero_duty_no_energy(void)
{
    buck_params_t p;
    (void)buck_params_default(&p);
    for (int en = 0; en < 2; ++en) {
        buck_model_t m = make_(&p);
        TEST_ASSERT(run_(&m, 12.0, 0.0, en != 0, 0.1, H) >= 0.0);
        const buck_outputs_t o = out_(&m);
        ASSERT_NEAR_D(0.0, o.il_a, 0.0);                           /* exactly nothing happens */
        ASSERT_NEAR_D(0.0, o.vload_v, 0.0);
        ASSERT_NEAR_D(0.1, m.t_s, 1e-9);
    }
    /* Duty > 0 with PWM disabled is treated as 0. */
    buck_model_t m = make_(&p);
    (void)run_(&m, 12.0, 0.7, false, 0.05, H);
    ASSERT_NEAR_D(0.0, out_(&m).vout_gnd_v, 0.0);
}

/* Ideal plant, D = 0.5 at 12 V from rest: closed-form response of
 *   V/Vs = 1 / (LC s^2 + (L/R) s + 1),  Vs = D*Vin = 6 V,
 *   v(t)  = Vs [1 - e^(-a t) (cos wd t + (a/wd) sin wd t)],  a = 1/(2RC), wd = sqrt(1/LC - a^2)
 *   iL(t) = v/R + C dv/dt,  dv/dt = Vs (wn^2/wd) e^(-a t) sin wd t.
 * Compared over the first half period of the current, where iL > 0 (diode clamp inactive). */
static void test_step_response_analytic(void)
{
    buck_params_t p;
    (void)buck_params_ideal(&p);
    buck_model_t m = make_(&p);
    const double vs = 6.0, R = p.r_load_ohm, L = p.l_h, C = p.c_f;
    const double a = 1.0 / (2.0 * R * C);
    const double wn2 = 1.0 / (L * C);
    const double wd = sqrt(wn2 - a * a);
    const double t_check[] = { 50e-6, 200e-6, 500e-6, 800e-6, 1100e-6 };
    double t = 0.0;
    for (unsigned k = 0u; k < 5u; ++k) {
        (void)run_(&m, 12.0, 0.5, true, t_check[k] - t, H);
        t = t_check[k];
        const double e = exp(-a * t);
        const double v = vs * (1.0 - e * (cos(wd * t) + (a / wd) * sin(wd * t)));
        const double il = v / R + C * vs * (wn2 / wd) * e * sin(wd * t);
        const buck_outputs_t o = out_(&m);
        ASSERT_NEAR_D(v, o.vload_v, 1e-7);
        ASSERT_NEAR_D(il, o.il_a, 1e-7);
        TEST_ASSERT(o.il_a > 0.0);
    }
    /* Sanity of the physics: first voltage peak overshoots (lightly damped, zeta ~ 0.04). */
    TEST_ASSERT(out_(&m).vload_v > 6.0);
}

static void test_ideal_steady_state(void)
{
    buck_params_t p;
    (void)buck_params_ideal(&p);
    const double duty[] = { 0.17, 0.42, 0.5, 0.67, 0.8 };
    for (unsigned k = 0u; k < 5u; ++k) {
        buck_model_t m = make_(&p);
        TEST_ASSERT(run_(&m, 12.0, duty[k], true, 0.6, H) >= 0.0);
        const buck_outputs_t o = out_(&m);
        ASSERT_NEAR_D(duty[k] * 12.0, o.vload_v, 1e-3);           /* D x Vin */
        ASSERT_NEAR_D(duty[k] * 12.0 / 10.0, o.il_a, 1e-4);
        ASSERT_NEAR_D(o.vload_v, o.vout_gnd_v, 0.0);               /* no shunt in ideal model */
    }
}

static void test_nonideal_steady_state(void)
{
    buck_params_t p;
    (void)buck_params_default(&p);
    const double duty[] = { 0.2, 0.5, 0.7 };
    for (unsigned k = 0u; k < 3u; ++k) {
        buck_model_t m = make_(&p);
        TEST_ASSERT(run_(&m, 12.0, duty[k], true, 0.4, H) >= 0.0);
        double il_ref;
        const double v_ref = nonideal_ref_(&p, 12.0, duty[k], &il_ref);
        const buck_outputs_t o = out_(&m);
        ASSERT_NEAR_D(v_ref, o.vload_v, 1e-5);
        ASSERT_NEAR_D(il_ref, o.il_a, 1e-6);
        TEST_ASSERT(o.vload_v < duty[k] * 12.0);                   /* losses lower the output */
        ASSERT_NEAR_D(o.vload_v, o.vc_v, 1e-5);                    /* no capacitor current   */
        ASSERT_NEAR_D(p.r_shunt_ohm * o.ishunt_a, o.vout_gnd_v - o.vload_v, 1e-12);   /* R6 drop */
        ASSERT_NEAR_D(o.vload_v / 10.0, o.iload_a, 1e-12);
    }
    /* D = 0.5 hand value: (6 - 0.25) / 1.0205153 = 5.6344 V (vs 6 V ideal). */
    buck_model_t m = make_(&p);
    (void)run_(&m, 12.0, 0.5, true, 0.4, H);
    ASSERT_NEAR_D(5.6344, out_(&m).vload_v, 1e-3);
}

static void test_pwm_disabled_discharge(void)
{
    /* DCR and Vf present, ESR = R6 = 0 and no divider so that, once iL = 0, the capacitor decays
     * with tau = C / (1/Rload + 1/Rbleed) = 470 uF / 0.101 S = 4.6535 ms (hand value). */
    buck_params_t p;
    (void)buck_params_default(&p);
    p.esr_ohm = 0.0;
    p.r_shunt_ohm = 0.0;
    p.r_div_ohm = INFINITY;
    buck_model_t m = make_(&p);
    TEST_ASSERT_INT_EQ(BUCK_OK, buck_set_state(&m, 0.6, 6.0));
    /* Freewheel: diL/dt ~ -(Vf + Vout)/L = -19.7 A/ms -> zero after ~31 us. */
    (void)run_(&m, 12.0, 0.5, false, 10e-6, H);
    TEST_ASSERT(m.il_a < 0.6 - 0.19 && m.il_a > 0.6 - 0.21);
    TEST_ASSERT(run_(&m, 12.0, 0.5, false, 90e-6, H) >= 0.0);
    ASSERT_NEAR_D(0.0, m.il_a, 0.0);
    const double v0 = out_(&m).vload_v;
    TEST_ASSERT(run_(&m, 12.0, 0.5, false, 5e-3, H) >= 0.0);
    ASSERT_NEAR_D(0.0, m.il_a, 0.0);                               /* stays blocked */
    ASSERT_NEAR_D(v0 * exp(-5e-3 / 4.6535e-3), out_(&m).vload_v, 1e-4 * v0);
    (void)run_(&m, 12.0, 0.0, true, 0.2, H);                       /* fully discharged */
    TEST_ASSERT(out_(&m).vload_v < 1e-15 && out_(&m).vload_v >= 0.0);
}

static void test_nonnegative_current(void)
{
    buck_params_t p;
    (void)buck_params_default(&p);
    p.r_load_ohm = INFINITY;                                       /* bleeder + divider only */
    buck_model_t m = make_(&p);
    double imin = run_(&m, 12.0, 0.1, true, 0.1, H);               /* light load, small duty */
    TEST_ASSERT(imin >= 0.0);
    /* Burst operation: 2 ms on at D = 0.8, 3 ms off, repeated; iL must never go negative. */
    for (int k = 0; k < 20; ++k) {
        imin = fmin(imin, run_(&m, 12.0, 0.8, true, 2e-3, H));
        imin = fmin(imin, run_(&m, 12.0, 0.8, false, 3e-3, H));
    }
    TEST_ASSERT(imin >= 0.0);
    TEST_ASSERT(out_(&m).vload_v >= 0.0);
    /* Direct check of the clamp: state with output above D*Vin, no current. */
    TEST_ASSERT_INT_EQ(BUCK_OK, buck_set_state(&m, 0.0, 9.0));
    TEST_ASSERT(run_(&m, 12.0, 0.25, true, 1e-3, H) >= 0.0);
    ASSERT_NEAR_D(0.0, m.il_a, 0.0);
}

/* Run one scenario at step h and return the final outputs. */
static buck_outputs_t scenario_(const buck_params_t *p, int smooth, double h)
{
    buck_model_t m = make_(p);
    if (smooth) {
        /* CCM only: start at the D = 0.5 steady state, small duty step 0.50 -> 0.48 (the
         * current oscillation, ~0.3 A, stays above 0: the diode clamp is never active). */
        double il;
        const double v = nonideal_ref_(p, 12.0, 0.5, &il);
        (void)buck_set_state(&m, il, v);
        const double imin = run_(&m, 12.0, 0.48, true, 4e-3, h);
        TEST_ASSERT(imin > 0.1);
    } else {
        /* Start-up from rest and a large duty step: iL reaches 0, the clamp acts. */
        (void)run_(&m, 12.0, 0.5, true, 3e-3, h);
        (void)run_(&m, 12.0, 0.3, true, 3e-3, h);
    }
    return out_(&m);
}

static void test_convergence(void)
{
    buck_params_t p;
    (void)buck_params_default(&p);
    const double hs[] = { 4e-6, 2e-6, 1e-6, 0.5e-6 };
    for (int smooth = 1; smooth >= 0; --smooth) {
        buck_outputs_t o[4];
        for (unsigned k = 0u; k < 4u; ++k) {
            o[k] = scenario_(&p, smooth, hs[k]);
        }
        const double e1 = fabs(o[1].vload_v - o[2].vload_v);      /* 2 us vs 1 us   */
        const double e2 = fabs(o[2].vload_v - o[3].vload_v);      /* 1 us vs 0.5 us */
        const double i2 = fabs(o[2].il_a - o[3].il_a);
        const double e0 = fabs(o[0].vload_v - o[1].vload_v);      /* 4 us vs 2 us   */
        printf("    %s: |dV| 4/2 us %.3g, 2/1 us %.3g, 1/0.5 us %.3g V; |dI| 1/0.5 us %.3g A\n",
               smooth ? "CCM (smooth)" : "start-up (clamp)", e0, e1, e2, i2);
        TEST_ASSERT(e2 < 1e-6);                                    /* far below an ADC LSB */
        TEST_ASSERT(i2 < 1e-6);
        TEST_ASSERT(e2 <= e1 && e1 <= e0);                         /* error shrinks with h */
        if (smooth) {
            /* 4th order: halving h divides the error by ~16 (>= 8 accepted), unless it is
             * already at round-off level. */
            TEST_ASSERT(e0 >= 8.0 * e1 || e1 < 1e-12);
        }
    }
}

static void test_invalid(void)
{
    buck_params_t good;
    (void)buck_params_default(&good);
    TEST_ASSERT_INT_EQ(BUCK_OK, buck_params_validate(&good));

    typedef struct { const char *name; size_t off; double val; } bad_t;
    const bad_t bad[] = {
        { "L = 0", offsetof(buck_params_t, l_h), 0.0 },
        { "L NaN", offsetof(buck_params_t, l_h), NAN },
        { "L inf", offsetof(buck_params_t, l_h), INFINITY },
        { "DCR < 0", offsetof(buck_params_t, dcr_ohm), -0.01 },
        { "C = 0", offsetof(buck_params_t, c_f), 0.0 },
        { "C < 0", offsetof(buck_params_t, c_f), -1e-6 },
        { "ESR NaN", offsetof(buck_params_t, esr_ohm), NAN },
        { "Rload = 0", offsetof(buck_params_t, r_load_ohm), 0.0 },
        { "Rload < 0", offsetof(buck_params_t, r_load_ohm), -10.0 },
        { "R6 < 0", offsetof(buck_params_t, r_shunt_ohm), -0.1 },
        { "Rbleed = 0", offsetof(buck_params_t, r_bleed_ohm), 0.0 },
        { "Rdiv NaN", offsetof(buck_params_t, r_div_ohm), NAN },
        { "Vf < 0", offsetof(buck_params_t, v_diode_v), -0.1 },
        { "Vf > 2", offsetof(buck_params_t, v_diode_v), 2.5 },
    };
    for (unsigned k = 0u; k < sizeof bad / sizeof bad[0]; ++k) {
        buck_params_t p = good;
        memcpy((char *)&p + bad[k].off, &bad[k].val, sizeof(double));
        buck_model_t m;
        const buck_status_t st = buck_init(&m, &p);
        if (st != BUCK_ERR_PARAM || buck_step(&m, 12.0, 0.5, true, H) != BUCK_ERR_NOT_INIT) {
            TEST_FAIL_MSG("%s accepted", bad[k].name);
        }
        g_test_checks += 1;
    }
    /* Open load / no bleeder / no divider are valid (+INFINITY). */
    buck_params_t p = good;
    p.r_load_ohm = INFINITY;
    TEST_ASSERT_INT_EQ(BUCK_OK, buck_params_validate(&p));

    /* Invalid step inputs: rejected, state unchanged. */
    buck_model_t m = make_(&good);
    (void)run_(&m, 12.0, 0.5, true, 1e-3, H);
    const buck_model_t snap = m;
    const double bad_in[][3] = { { NAN, 0.5, H }, { -1.0, 0.5, H }, { 101.0, 0.5, H },
                                 { 12.0, -0.01, H }, { 12.0, 1.01, H }, { 12.0, NAN, H },
                                 { 12.0, 0.5, 0.0 }, { 12.0, 0.5, -H }, { 12.0, 0.5, 2e-5 },
                                 { 12.0, 0.5, INFINITY } };
    for (unsigned k = 0u; k < sizeof bad_in / sizeof bad_in[0]; ++k) {
        TEST_ASSERT_INT_EQ(BUCK_ERR_PARAM, buck_step(&m, bad_in[k][0], bad_in[k][1], true, bad_in[k][2]));
    }
    TEST_ASSERT(memcmp(&snap, &m, sizeof m) == 0);
    TEST_ASSERT_INT_EQ(BUCK_ERR_PARAM, buck_set_state(&m, -0.1, 1.0));
    TEST_ASSERT_INT_EQ(BUCK_ERR_PARAM, buck_set_state(&m, 0.1, NAN));

    /* NULL / not initialized. */
    buck_outputs_t o;
    TEST_ASSERT_INT_EQ(BUCK_ERR_NULL, buck_params_default(NULL));
    TEST_ASSERT_INT_EQ(BUCK_ERR_NULL, buck_params_ideal(NULL));
    TEST_ASSERT_INT_EQ(BUCK_ERR_NULL, buck_params_validate(NULL));
    TEST_ASSERT_INT_EQ(BUCK_ERR_NULL, buck_init(NULL, &good));
    TEST_ASSERT_INT_EQ(BUCK_ERR_NULL, buck_init(&m, NULL));
    TEST_ASSERT_INT_EQ(BUCK_ERR_NOT_INIT, buck_step(&m, 12.0, 0.5, true, H));   /* init failed */
    TEST_ASSERT_INT_EQ(BUCK_ERR_NULL, buck_step(NULL, 12.0, 0.5, true, H));
    TEST_ASSERT_INT_EQ(BUCK_ERR_NULL, buck_outputs(NULL, &o));
    TEST_ASSERT_INT_EQ(BUCK_ERR_NULL, buck_outputs(&m, NULL));
    TEST_ASSERT_INT_EQ(BUCK_ERR_NOT_INIT, buck_outputs(&m, &o));
    TEST_ASSERT_INT_EQ(BUCK_ERR_NOT_INIT, buck_set_state(&m, 0.0, 0.0));
    TEST_ASSERT_INT_EQ(BUCK_ERR_NULL, buck_set_state(NULL, 0.0, 0.0));
}

static void test_deterministic_and_stable(void)
{
    buck_params_t p;
    (void)buck_params_default(&p);
    buck_model_t a = make_(&p);
    buck_model_t b = make_(&p);
    for (int k = 0; k < 5; ++k) {
        const double d = 0.1 + 0.15 * (double)k;
        (void)run_(&a, 12.0, d, true, 0.02, H);
        (void)run_(&b, 12.0, d, true, 0.02, H);
    }
    TEST_ASSERT(memcmp(&a, &b, sizeof a) == 0);                    /* bit-identical repeat */

    /* 1 s at the extremes of the operating range: finite and physically bounded. */
    const double vin[] = { 10.0, 13.5 };
    for (unsigned k = 0u; k < 2u; ++k) {
        buck_model_t m = make_(&p);
        TEST_ASSERT(run_(&m, vin[k], 0.8, true, 1.0, H) >= 0.0);
        const buck_outputs_t o = out_(&m);
        TEST_ASSERT(isfinite(o.vload_v) && isfinite(o.il_a));
        TEST_ASSERT(o.vload_v > 0.0 && o.vload_v < 0.8 * vin[k]);
        double il_ref;
        ASSERT_NEAR_D(nonideal_ref_(&p, vin[k], 0.8, &il_ref), o.vload_v, 1e-5);
    }
}

int main(void)
{
    printf("== test_buck_model ==\n");
    RUN_TEST(test_zero_initial);
    RUN_TEST(test_zero_duty_no_energy);
    RUN_TEST(test_step_response_analytic);
    RUN_TEST(test_ideal_steady_state);
    RUN_TEST(test_nonideal_steady_state);
    RUN_TEST(test_pwm_disabled_discharge);
    RUN_TEST(test_nonnegative_current);
    RUN_TEST(test_convergence);
    RUN_TEST(test_invalid);
    RUN_TEST(test_deterministic_and_stable);
    return TEST_REPORT();
}
