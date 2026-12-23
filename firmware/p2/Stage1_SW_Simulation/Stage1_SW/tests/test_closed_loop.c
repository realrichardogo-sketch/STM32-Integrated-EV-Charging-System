/*
 * test_closed_loop.c - S1-9 closed-loop integration tests (PC only): buck plant + ADC/PWM
 * emulation + measurement + converter/PI, through the shared runner simulation/sim_loop.c.
 * Rev B parameters and the approved provisional gains (Kp 0.01, Ki 21), unchanged.
 *
 *   1 2 V start-up            test_startup_2v
 *   2 5 V start-up            test_startup_5v
 *   3 8 V start-up            test_startup_8v
 *   4 5 -> 6 -> 5 V           test_reference_steps
 *   5 break + manual recovery test_fault_recovery
 *   6 S1-8 invalid current    tests/test_sim_hw.c: test_negative_current_bound_s19
 *
 * Acceptance limits are the S1-9 / Rev B values and are not relaxed:
 *   steady-state error (mean plant load voltage, last 100 ms) +-50 / +-100 / +-160 mV;
 *   overshoot <= 0.2 V; settling (2 % band, from the command) <= 80 ms for the reference steps
 *   (T5); no fault latched; duty within 0..0.80; one-tick duty latency respected; the steady
 *   oscillation must not grow (bounded, stable).
 */
#include <math.h>
#include <string.h>

#include "sim_loop.h"
#include "test_util.h"

#define TICK_S (1.0e-4)

typedef struct {
    int    n;
    double v_ss, pp_early, pp_late, v_max, v_min, t_settle;
    int    t_run_tick;          /* ticks from the command to RUN (-1 if never) */
    uint32_t faults;
    int    errors;              /* API errors, duty limit or latency violations */
    conv_state_t final_state;
} win_t;

/* Run n ticks; first command on tick 0. Checks the invariants on every tick. */
static win_t run_(sim_loop_t *s, const conv_cmd_t *cmd0, int n, double target)
{
    win_t w;
    memset(&w, 0, sizeof w);
    w.n = n;
    w.v_max = -1e9;
    w.v_min = 1e9;
    w.t_run_tick = -1;
    double t_out = 0.0, sum = 0.0;
    int nss = 0;
    double lo_e = 1e9, hi_e = -1e9, lo_l = 1e9, hi_l = -1e9;
    float prev_cmd = 0.0f;
    bool prev_en = false;
    const conv_state_t st0 = s->conv.state;
    for (int k = 0; k < n; ++k) {
        sim_rec_t r;
        if (!sim_loop_tick(s, (k == 0) ? cmd0 : NULL, &r)) {
            w.errors++;
        }
        /* One-tick latency: the duty applied at the start of this tick is the quantized duty
         * commanded in the previous tick (when PWM stayed enabled and no break). */
        if (prev_en && r.pwm_enable && !r.break_latched) {
            const double q = (double)lround((double)prev_cmd * 1700.0) / 1700.0;   /* same rounding as sim_hw */
            if (fabs(r.duty_applied_first - q) > 1e-12) {
                w.errors++;
            }
        }
        if (r.duty_cmd < 0.0f || r.duty_cmd > 0.80f) {
            w.errors++;
        }
        prev_cmd = r.duty_cmd;
        prev_en = r.pwm_enable;
        if (w.t_run_tick < 0 && r.state == CONV_STATE_RUN && st0 != CONV_STATE_RUN) {
            w.t_run_tick = k + 1;
        }
        if (fabs(r.vload_v - target) > 0.02 * target) {
            t_out = (double)(k + 1) * TICK_S;
        }
        w.v_max = fmax(w.v_max, r.vload_v);
        w.v_min = fmin(w.v_min, r.vload_v);
        if (k >= n - 1000) {                                       /* last 100 ms */
            sum += r.vload_v;
            ++nss;
            lo_l = fmin(lo_l, r.vload_v);
            hi_l = fmax(hi_l, r.vload_v);
        } else if (k >= n - 2000) {                                /* the 100 ms before */
            lo_e = fmin(lo_e, r.vload_v);
            hi_e = fmax(hi_e, r.vload_v);
        }
        w.faults |= r.fault_latched;
        w.final_state = r.state;
    }
    w.v_ss = sum / (double)nss;
    w.pp_early = hi_e - lo_e;
    w.pp_late = hi_l - lo_l;
    w.t_settle = t_out;
    return w;
}

static win_t startup_(sim_loop_t *s, double v, int n)
{
    TEST_ASSERT(sim_loop_init(s, 12.0));
    const conv_cmd_t set = { CONV_CMD_SET_VREF, (float)v };
    const conv_cmd_t start = { CONV_CMD_START, 0.0f };
    sim_rec_t r;
    TEST_ASSERT(sim_loop_tick(s, &set, &r));
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, r.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, r.state);
    return run_(s, &start, n, v);
}

static void check_startup_(double v, double tol)
{
    sim_loop_t s;
    const win_t w = startup_(&s, v, 8000);                         /* 0.8 s */
    const int ramp_ticks = (int)lround(v / 0.004);                 /* 40 V/s, 4 mV per tick */
    printf("    %.0f V: v_ss %.4f V (err %+.2f mV), overshoot %.1f mV, RUN after %d ticks, "
           "settle %.1f ms, steady p-p %.1f mV\n", v, w.v_ss, 1e3 * (w.v_ss - v),
           1e3 * fmax(0.0, w.v_max - v), w.t_run_tick, 1e3 * w.t_settle, 1e3 * w.pp_late);
    TEST_ASSERT_INT_EQ(0, w.errors);
    TEST_ASSERT_INT_EQ(0, w.faults);                               /* no unexpected fault */
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, w.final_state);
    TEST_ASSERT_INT_EQ(ramp_ticks, w.t_run_tick);                  /* SOFT_START -> RUN at ramp end */
    TEST_ASSERT(fabs(w.v_ss - v) <= tol);                          /* regulation */
    TEST_ASSERT(w.v_max - v <= 0.2);                               /* no excessive overshoot */
    TEST_ASSERT(w.pp_late <= w.pp_early + 1e-3);                   /* oscillation not growing */
    TEST_ASSERT(w.pp_late <= tol);                                 /* and inside the band */
}

static void test_startup_2v(void) { check_startup_(2.0, 0.050); }
static void test_startup_5v(void) { check_startup_(5.0, 0.100); }

static void test_startup_8v(void)
{
    check_startup_(8.0, 0.160);                                    /* includes RUN at 2000 ticks */
    /* Reference reaches 8 V exactly at 200 ms after START; the output follows behind it. */
    sim_loop_t s;
    (void)startup_(&s, 8.0, 1);                                    /* START tick */
    sim_rec_t r;
    double lag_max = 0.0;
    for (int k = 2; k <= 2000; ++k) {
        TEST_ASSERT(sim_loop_tick(&s, NULL, &r));
        lag_max = fmax(lag_max, (double)r.vref_v - r.vload_v);
        TEST_ASSERT(r.vload_v <= (double)r.vref_v + 0.05);         /* never runs ahead of the ref */
    }
    TEST_ASSERT_FLOAT_BITEQ(8.0f, r.vref_v);
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, r.state);
    printf("    8 V ramp: reference 8.000 V at 200.0 ms, output %.4f V, max tracking lag %.0f mV\n",
           r.vload_v, 1e3 * lag_max);
}

static void test_reference_steps(void)
{
    sim_loop_t s;
    const win_t w0 = startup_(&s, 5.0, 6000);
    TEST_ASSERT(fabs(w0.v_ss - 5.0) <= 0.1);
    const conv_cmd_t s6 = { CONV_CMD_SET_VREF, 6.0f };
    const conv_cmd_t s5 = { CONV_CMD_SET_VREF, 5.0f };
    const win_t up = run_(&s, &s6, 3000, 6.0);
    const win_t dn = run_(&s, &s5, 3000, 5.0);
    printf("    5->6 V: overshoot %.1f mV, settle %.1f ms; 6->5 V: undershoot %.1f mV, settle %.1f ms\n",
           1e3 * fmax(0.0, up.v_max - 6.0), 1e3 * up.t_settle, 1e3 * fmax(0.0, 5.0 - dn.v_min),
           1e3 * dn.t_settle);
    const win_t *ws[] = { &up, &dn };
    const double tg[] = { 6.0, 5.0 };
    for (int k = 0; k < 2; ++k) {
        TEST_ASSERT_INT_EQ(0, ws[k]->errors);
        TEST_ASSERT_INT_EQ(0, ws[k]->faults);
        TEST_ASSERT_INT_EQ(CONV_STATE_RUN, ws[k]->final_state);    /* stays in RUN (D5) */
        TEST_ASSERT(fabs(ws[k]->v_ss - tg[k]) <= 0.1);
        TEST_ASSERT(ws[k]->t_settle <= 0.080);                     /* T5 settling */
    }
    TEST_ASSERT(up.v_max - 6.0 <= 0.2);                            /* T5 overshoot */
    TEST_ASSERT(5.0 - dn.v_min <= 0.2);
}

static void test_fault_recovery(void)
{
    sim_loop_t s;
    sim_rec_t r;
    (void)startup_(&s, 5.0, 6000);
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, s.conv.state);

    s.force_comp_at_step = 50;                                     /* COMP1 high mid-tick */
    TEST_ASSERT(sim_loop_tick(&s, NULL, &r));
    TEST_ASSERT(r.duty_applied_first > 0.4);                       /* was regulating          */
    TEST_ASSERT(!(r.duty_applied_last > 0.0));                     /* 1. drive removed at once */
    TEST_ASSERT(r.break_latched && r.comp_active);
    TEST_ASSERT(sim_loop_tick(&s, NULL, &r));
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, r.state);                 /* 2. FAULT next tick */
    TEST_ASSERT_INT_EQ(FAULT_HW_OC, r.fault_primary);
    TEST_ASSERT(!r.pwm_enable && !(r.duty_applied_last > 0.0));

    const conv_cmd_t clr = { CONV_CMD_CLEAR, 0.0f };
    TEST_ASSERT(sim_loop_tick(&s, &clr, &r));                      /* comparator still high */
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_UNSAFE, r.cmd_result);
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_REFUSED, sim_hw_break_clear(&s.hw));   /* 5. not while active */

    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_set_comp_mode(&s.hw, SIM_HW_COMP_FORCE_LOW));
    for (int k = 0; k < 50; ++k) {                                 /* 3./4. latched, PWM off */
        TEST_ASSERT(sim_loop_tick(&s, (k == 10) ? &clr : NULL, &r));
        TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, r.state);
        TEST_ASSERT(!r.pwm_enable && !(r.duty_applied_last > 0.0));
        TEST_ASSERT(r.fault_latched & FAULT_BIT(FAULT_HW_OC));
        if (k == 10) { TEST_ASSERT_INT_EQ(CONV_CMD_REJ_UNSAFE, r.cmd_result); }   /* break set */
    }
    TEST_ASSERT(!r.comp_active && r.break_latched);

    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_break_clear(&s.hw));      /* 5. hardware layer */
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_set_comp_mode(&s.hw, SIM_HW_COMP_AUTO));
    TEST_ASSERT(sim_loop_tick(&s, NULL, &r));                      /* 6. fresh valid sample */
    TEST_ASSERT_INT_EQ(MEAS_OK, r.meas_status);
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, r.state);                 /* nothing automatic */
    TEST_ASSERT(sim_loop_tick(&s, &clr, &r));                      /* 7. CLEAR */
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, r.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, r.state);                   /* 8. OFF */
    TEST_ASSERT_INT_EQ(0, r.fault_latched);
    for (int k = 0; k < 1000; ++k) {                               /* 9. stays off, 100 ms */
        TEST_ASSERT(sim_loop_tick(&s, NULL, &r));
        if (r.state != CONV_STATE_OFF || r.pwm_enable || r.duty_applied_last > 0.0) {
            TEST_FAIL_MSG("PWM restarted without START at tick %d", k);
            break;
        }
    }
    const conv_cmd_t start = { CONV_CMD_START, 0.0f };             /* 10. explicit START */
    TEST_ASSERT(sim_loop_tick(&s, &start, &r));
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, r.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_SOFT_START, r.state);
    TEST_ASSERT_FLOAT_NEAR(0.004f, r.vref_v, 1e-7f);               /* fresh soft start from 0 V */
    const win_t w = run_(&s, NULL, 6000, 5.0);
    TEST_ASSERT_INT_EQ(0, w.faults);
    TEST_ASSERT(fabs(w.v_ss - 5.0) <= 0.1);
}

int main(void)
{
    printf("== test_closed_loop ==\n");
    RUN_TEST(test_startup_2v);
    RUN_TEST(test_startup_5v);
    RUN_TEST(test_startup_8v);
    RUN_TEST(test_reference_steps);
    RUN_TEST(test_fault_recovery);
    return TEST_REPORT();
}
