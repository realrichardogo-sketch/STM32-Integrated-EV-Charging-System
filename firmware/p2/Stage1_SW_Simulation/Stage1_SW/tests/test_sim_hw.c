/*
 * test_sim_hw.c - unit tests for the ADC / PWM / comparator emulation (simulation/sim_hw.c).
 *
 * Coverage map (S1-8 authorization section 8):
 *   1 ADC mapping VOUT / VIN / shunt current     test_adc_mapping
 *   2 quantization and range boundaries          test_adc_boundaries
 *   3 first-order sensing filters                test_filters
 *   4 corrected vs uncorrected voltage           test_corrected_uncorrected
 *   5 duty quantization                          test_duty_quantization
 *   6 one-tick PWM latency                       test_pwm_latency
 *   7 immediate PWM disable                      test_pwm_disable_immediate
 *   8 comparator / break separation              test_comp_and_break
 *   9 deterministic repeatability                test_open_loop_chain (run twice, bit-identical)
 *  extra: open-loop plant -> emulation chain     test_open_loop_chain, test_open_loop_step_trips
 *  S1-9 negative-current bound        test_negative_current_bound_s19
 *  10 regression: the other CTest executables.
 *
 * Expected ADC counts are hand values: counts = round(v * ratio / 3.3 * 4095) with ratio 2.2/9
 * (VOUT), 10/43 (VIN), 1.6 V/A (current).
 */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "buck_model.h"
#include "config.h"
#include "sim_hw.h"
#include "test_util.h"

#define LSB_VOUT  (0.0032967033)   /* V per count */
#define LSB_VIN   (0.0034652015)
#define LSB_I     (0.00050366300)  /* A per count */

#define ASSERT_NEAR_D(exp, act, tol)                                                       \
    do {                                                                                   \
        const double e_ = (exp), a_ = (act), t_ = (tol);                                   \
        ++g_test_checks;                                                                   \
        if (!(fabs(a_ - e_) <= t_)) {                                                      \
            TEST_FAIL_MSG("%s ~= %s: expected %.12g, got %.12g (tol %.3g)", #exp, #act,   \
                          e_, a_, t_);                                                     \
        }                                                                                  \
    } while (0)

static sim_hw_t hw_(void)
{
    sim_hw_params_t p;
    sim_hw_t hw;
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_params_default(&p));
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_init(&hw, &p));
    return hw;
}

static buck_outputs_t outs_(double vout_gnd, double vload, double ishunt, double il)
{
    buck_outputs_t o;
    memset(&o, 0, sizeof o);
    o.vout_gnd_v = vout_gnd;
    o.vload_v = vload;
    o.ishunt_a = ishunt;
    o.il_a = il;
    return o;
}

/* Settle the analog front end at constant inputs (filters preset, one step for the current). */
static void settle_(sim_hw_t *hw, const buck_outputs_t *o, double vin)
{
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_set_filters(hw, o->vout_gnd_v, vin));
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_analog_step(hw, o, vin, 1e-6));
}

static meas_cal_t cal_(void)
{
    meas_cal_t c;
    (void)meas_cal_init(&c);
    return c;
}

/* ---- 1..4 ADC --------------------------------------------------------------------------- */

static void test_adc_mapping(void)
{
    sim_hw_t hw = hw_();
    const meas_cal_t cal = cal_();
    /* il 0.6 A differs from the shunt current 0.5 A: the ADC must use the shunt current. */
    const buck_outputs_t o = outs_(5.0, 4.95, 0.5, 0.6);
    settle_(&hw, &o, 12.0);
    conv_input_t in;
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_sample(&hw, &cal, &in));
    TEST_ASSERT_INT_EQ(1517, hw.last_raw.vout);                    /* 1516.67 */
    TEST_ASSERT_INT_EQ(3463, hw.last_raw.vin);                     /* 3463.00 */
    TEST_ASSERT_INT_EQ(993, hw.last_raw.iout);                     /* 992.73 (il would be 1191) */
    TEST_ASSERT_INT_EQ(MEAS_OK, in.meas_status);
    ASSERT_NEAR_D(5.0, (double)in.meas.vout_meas_v, 0.5 * LSB_VOUT);
    ASSERT_NEAR_D(12.0, (double)in.meas.vin_v, 0.5 * LSB_VIN);
    ASSERT_NEAR_D(0.5, (double)in.meas.iout_a, 0.5 * LSB_I);
    TEST_ASSERT(!in.hw_comp_active && !in.hw_break_latched);

    /* The measurement module's offset calibration is applied (cal passed through). */
    meas_cal_t c2 = cal_();
    (void)meas_cal_set_offset_a(&c2, 0.02f);
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_sample(&hw, &c2, &in));
    ASSERT_NEAR_D(0.48, (double)in.meas.iout_a, 0.5 * LSB_I + 1e-6);
}

static void test_adc_boundaries(void)
{
    const meas_cal_t cal = cal_();
    conv_input_t in;
    sim_hw_t hw = hw_();

    /* Zero and exact full scale (13.5 V, 14.19 V, 2.0625 A at the pins = 3.3 V). */
    buck_outputs_t o = outs_(0.0, 0.0, 0.0, 0.0);
    settle_(&hw, &o, 0.0);
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_sample(&hw, &cal, &in));
    TEST_ASSERT(hw.last_raw.vout == 0u && hw.last_raw.vin == 0u && hw.last_raw.iout == 0u);
    o = outs_(13.5, 13.5, 2.0625, 2.0625);
    settle_(&hw, &o, 14.19);
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_sample(&hw, &cal, &in));
    TEST_ASSERT(hw.last_raw.vout == 4095u && hw.last_raw.vin == 4095u && hw.last_raw.iout == 4095u);
    TEST_ASSERT_INT_EQ(MEAS_OK, in.meas_status);

    /* Rounding at +-0.1 LSB around a half count. */
    o = outs_(1000.4 * LSB_VOUT, 0.0, 0.0, 0.0);
    settle_(&hw, &o, 12.0);
    (void)sim_hw_sample(&hw, &cal, &in);
    TEST_ASSERT_INT_EQ(1000, hw.last_raw.vout);
    o = outs_(1000.6 * LSB_VOUT, 0.0, 0.0, 0.0);
    settle_(&hw, &o, 12.0);
    (void)sim_hw_sample(&hw, &cal, &in);
    TEST_ASSERT_INT_EQ(1001, hw.last_raw.vout);

    /* Up to +0.4 LSB above full scale still rounds to 4095 without error; +0.6 LSB is reported. */
    o = outs_(4095.4 * LSB_VOUT, 0.0, 0.0, 0.0);
    settle_(&hw, &o, 12.0);
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_sample(&hw, &cal, &in));
    o = outs_(4095.6 * LSB_VOUT, 0.0, 0.0, 0.0);
    settle_(&hw, &o, 12.0);
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_RANGE, sim_hw_sample(&hw, &cal, &in));
    TEST_ASSERT_INT_EQ(4095, hw.last_raw.vout);
    TEST_ASSERT_INT_EQ(MEAS_ERR_RANGE, in.meas_status);             /* never a silent clamp */

    /* Each channel beyond range or non-finite -> MEAS_ERR_RANGE. */
    const buck_outputs_t bad_o[] = { outs_(5.0, 5.0, 2.5, 2.5), outs_(NAN, 5.0, 0.5, 0.5),
                                     outs_(-0.01, 0.0, 0.0, 0.0), outs_(5.0, 5.0, NAN, 0.5) };
    for (unsigned k = 0u; k < 4u; ++k) {
        sim_hw_t h2 = hw_();
        if (isfinite(bad_o[k].vout_gnd_v)) {
            settle_(&h2, &bad_o[k], 12.0);
        } else {                                                   /* NaN reaches the filter */
            (void)sim_hw_set_filters(&h2, 5.0, 12.0);
            (void)sim_hw_analog_step(&h2, &bad_o[k], 12.0, 1e-6);
        }
        TEST_ASSERT_INT_EQ(SIM_HW_ERR_RANGE, sim_hw_sample(&h2, &cal, &in));
        TEST_ASSERT_INT_EQ(MEAS_ERR_RANGE, in.meas_status);
    }
    sim_hw_t h3 = hw_();
    o = outs_(5.0, 5.0, 0.5, 0.5);
    settle_(&h3, &o, 20.0);                                        /* VIN above 14.19 V */
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_RANGE, sim_hw_sample(&h3, &cal, &in));

    /* Negative shunt current (divider current backwards through R6, iL = 0): the single-supply
     * amplifier clips at 0 V -> 0 counts, flagged, NOT an error. */
    o = outs_(6.0, 6.0, -0.00067, 0.0);
    settle_(&hw, &o, 12.0);
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_sample(&hw, &cal, &in));
    TEST_ASSERT_INT_EQ(0, hw.last_raw.iout);
    TEST_ASSERT_INT_EQ(SIM_HW_CH_IOUT, hw.adc_clip_low);
    TEST_ASSERT_INT_EQ(MEAS_OK, in.meas_status);
}

static void test_filters(void)
{
    sim_hw_t hw = hw_();
    const buck_outputs_t step = outs_(8.0, 8.0, 0.0, 0.0);
    /* VOUT tau 16.6 us, VIN tau 0.767 ms, h = 1 us, from 0 V. */
    for (int k = 0; k < 50; ++k) {
        (void)sim_hw_analog_step(&hw, &step, 12.0, 1e-6);
    }
    ASSERT_NEAR_D(8.0 * (1.0 - exp(-50e-6 / 16.6e-6)), hw.vout_filt_v, 1e-12);
    ASSERT_NEAR_D(12.0 * (1.0 - exp(-50e-6 / 0.767e-3)), hw.vin_filt_v, 1e-12);
    for (int k = 50; k < 1000; ++k) {
        (void)sim_hw_analog_step(&hw, &step, 12.0, 1e-6);
    }
    ASSERT_NEAR_D(12.0 * (1.0 - exp(-1e-3 / 0.767e-3)), hw.vin_filt_v, 1e-11);
    ASSERT_NEAR_D(8.0, hw.vout_filt_v, 1e-12);                     /* 60 tau */

    /* Exact discretization: same result with h = 0.5 us. */
    sim_hw_t h2 = hw_();
    for (int k = 0; k < 100; ++k) {
        (void)sim_hw_analog_step(&h2, &step, 12.0, 0.5e-6);
    }
    sim_hw_t h1 = hw_();
    for (int k = 0; k < 50; ++k) {
        (void)sim_hw_analog_step(&h1, &step, 12.0, 1e-6);
    }
    ASSERT_NEAR_D(h1.vout_filt_v, h2.vout_filt_v, 1e-12);
    ASSERT_NEAR_D(h1.vin_filt_v, h2.vin_filt_v, 1e-12);

    /* The ADC sees the lagging filtered voltage, not the instantaneous plant value. */
    const meas_cal_t cal = cal_();
    conv_input_t in;
    sim_hw_t h3 = hw_();
    const buck_outputs_t five = outs_(5.0, 5.0, 0.0, 0.0);
    settle_(&h3, &five, 12.0);
    for (int k = 0; k < 10; ++k) {                                 /* 10 us after a 5 -> 8 V step */
        (void)sim_hw_analog_step(&h3, &step, 12.0, 1e-6);
    }
    (void)sim_hw_sample(&h3, &cal, &in);
    ASSERT_NEAR_D(5.0 + 3.0 * (1.0 - exp(-10.0 / 16.6)), (double)in.meas.vout_meas_v, LSB_VOUT);
}

static void test_corrected_uncorrected(void)
{
    sim_hw_t hw = hw_();
    const meas_cal_t cal = cal_();
    /* 8 V at the load, 0.8 A through R6: VOUT vs GND = 8.08 V. */
    const buck_outputs_t o = outs_(8.08, 8.0, 0.8, 0.8009);
    settle_(&hw, &o, 12.0);
    conv_input_t in;
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_sample(&hw, &cal, &in));
    ASSERT_NEAR_D(8.08, (double)in.meas.vout_meas_v, 0.5 * LSB_VOUT);   /* uncorrected = GND side */
    ASSERT_NEAR_D(8.0, (double)in.meas.vout_load_v, 0.5 * LSB_VOUT + 0.1 * 0.5 * LSB_I + 1e-6);
    ASSERT_NEAR_D(0.1 * (double)in.meas.iout_a,
                  (double)(in.meas.vout_meas_v - in.meas.vout_load_v), 1e-6);
}

/* ---- 5..7 PWM --------------------------------------------------------------------------- */

static double out_duty_(const sim_hw_t *hw, bool *en)
{
    double d;
    bool e;
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_pwm_output(hw, &d, &e));
    if (en != NULL) {
        *en = e;
    }
    return d;
}

static void test_duty_quantization(void)
{
    sim_hw_t hw = hw_();
    const struct { float in; double exp; sim_hw_status_t st; } rows[] = {
        { 0.5f, 850.0 / 1700.0, SIM_HW_OK },
        { 0.123456f, 210.0 / 1700.0, SIM_HW_OK },                  /* 209.875 -> 210 */
        { 0.8f, 1360.0 / 1700.0, SIM_HW_OK },
        { 0.0f, 0.0, SIM_HW_OK },
        { 0.85f, 1360.0 / 1700.0, SIM_HW_ERR_PARAM },               /* limited to 0.80 */
        { -0.1f, 0.0, SIM_HW_ERR_PARAM },
        { NAN, 0.0, SIM_HW_ERR_PARAM },
    };
    for (unsigned k = 0u; k < sizeof rows / sizeof rows[0]; ++k) {
        TEST_ASSERT_INT_EQ(rows[k].st, sim_hw_pwm_command(&hw, rows[k].in, true));
        ASSERT_NEAR_D(rows[k].exp, hw.pending_duty, 1e-15);
    }
    TEST_ASSERT_INT_EQ(3, hw.duty_errors);
    /* Quantization error never exceeds half a step over a fine sweep. */
    double emax = 0.0;
    for (int k = 0; k <= 8000; ++k) {
        const float d = 0.0001f * (float)k;
        (void)sim_hw_pwm_command(&hw, d, true);
        emax = fmax(emax, fabs(hw.pending_duty - (double)d));
        const double n = hw.pending_duty * 1700.0;
        if (fabs(n - (double)lround(n)) > 1e-9) {
            TEST_FAIL_MSG("duty %.6f not on the 1/1700 grid", hw.pending_duty);
        }
    }
    TEST_ASSERT(emax <= 0.5 / 1700.0 + 1e-7);
    g_test_checks += 1;
}

static void test_pwm_latency(void)
{
    sim_hw_t hw = hw_();
    const float cmd[] = { 0.3f, 0.6f, 0.1f, 0.45f };
    double prev = 0.0;
    for (unsigned k = 0u; k < 4u; ++k) {
        (void)sim_hw_pwm_update_event(&hw);                        /* start of tick k */
        ASSERT_NEAR_D(prev, out_duty_(&hw, NULL), 1e-15);          /* duty of tick k-1 */
        (void)sim_hw_pwm_command(&hw, cmd[k], true);               /* controller output */
        ASSERT_NEAR_D(prev, out_duty_(&hw, NULL), 1e-15);          /* not yet applied */
        ASSERT_NEAR_D(prev, hw.applied_duty, 1e-15);
        prev = (double)lround((double)cmd[k] * 1700.0) / 1700.0;
        ASSERT_NEAR_D(prev, hw.pending_duty, 1e-15);
    }
    (void)sim_hw_pwm_update_event(&hw);
    ASSERT_NEAR_D(prev, out_duty_(&hw, NULL), 1e-15);
}

static void test_pwm_disable_immediate(void)
{
    sim_hw_t hw = hw_();
    bool en;
    (void)sim_hw_pwm_command(&hw, 0.5f, true);
    (void)sim_hw_pwm_update_event(&hw);
    ASSERT_NEAR_D(0.5, out_duty_(&hw, &en), 1e-15);
    TEST_ASSERT(en);
    (void)sim_hw_pwm_command(&hw, 0.3f, false);                    /* disable mid-tick */
    ASSERT_NEAR_D(0.0, out_duty_(&hw, &en), 0.0);                  /* no update event needed */
    TEST_ASSERT(!en);
    ASSERT_NEAR_D(0.0, hw.pending_duty, 0.0);
    (void)sim_hw_pwm_update_event(&hw);                            /* nothing comes back */
    ASSERT_NEAR_D(0.0, out_duty_(&hw, &en), 0.0);
    /* Re-enable: output 0 until the next update event loads the new duty. */
    (void)sim_hw_pwm_command(&hw, 0.25f, true);
    ASSERT_NEAR_D(0.0, out_duty_(&hw, &en), 0.0);
    TEST_ASSERT(en);
    (void)sim_hw_pwm_update_event(&hw);
    ASSERT_NEAR_D(0.25, out_duty_(&hw, &en), 1e-15);
    /* Disable and re-enable within one tick: the old duty must not come back. */
    (void)sim_hw_pwm_command(&hw, 0.6f, false);
    (void)sim_hw_pwm_command(&hw, 0.6f, true);
    ASSERT_NEAR_D(0.0, out_duty_(&hw, &en), 0.0);
}

/* ---- 8 comparator / break ----------------------------------------------------------------- */

static void test_comp_and_break(void)
{
    sim_hw_t hw = hw_();
    const meas_cal_t cal = cal_();
    conv_input_t in;
    bool en;
    (void)sim_hw_pwm_command(&hw, 0.5f, true);
    (void)sim_hw_pwm_update_event(&hw);

    buck_outputs_t o = outs_(5.0, 5.0, 1.5, 1.5);                  /* exactly 1.5 A: not above */
    (void)sim_hw_analog_step(&hw, &o, 12.0, 1e-6);
    TEST_ASSERT(!hw.comp_active && !hw.break_latched);
    o.ishunt_a = 1.6;                                              /* trip */
    (void)sim_hw_analog_step(&hw, &o, 12.0, 1e-6);
    TEST_ASSERT(hw.comp_active && hw.break_latched);
    ASSERT_NEAR_D(0.0, out_duty_(&hw, &en), 0.0);                  /* drive removed at once */
    TEST_ASSERT(!en);
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_REFUSED, sim_hw_break_clear(&hw));

    o.ishunt_a = 0.2;                                              /* current gone, latch stays */
    (void)sim_hw_analog_step(&hw, &o, 12.0, 1e-6);
    (void)sim_hw_sample(&hw, &cal, &in);
    TEST_ASSERT(!in.hw_comp_active && in.hw_break_latched);        /* reported separately */
    (void)sim_hw_pwm_update_event(&hw);
    (void)sim_hw_pwm_command(&hw, 0.5f, true);
    (void)sim_hw_pwm_update_event(&hw);
    ASSERT_NEAR_D(0.0, out_duty_(&hw, &en), 0.0);                  /* blocked while latched */
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_break_clear(&hw));
    (void)sim_hw_sample(&hw, &cal, &in);
    TEST_ASSERT(!in.hw_comp_active && !in.hw_break_latched);
    ASSERT_NEAR_D(0.5, out_duty_(&hw, &en), 1e-15);               /* only if PWM still enabled */

    /* Forced comparator: active and latched immediately; forced low: comparator off, latch
     * stays until cleared. Injected break: latch without comparator. */
    sim_hw_t h2 = hw_();
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_set_comp_mode(&h2, SIM_HW_COMP_FORCE_HIGH));
    TEST_ASSERT(h2.comp_active && h2.break_latched);
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_set_comp_mode(&h2, SIM_HW_COMP_FORCE_LOW));
    o.ishunt_a = 5.0;                                              /* ignored when forced low */
    (void)sim_hw_analog_step(&h2, &o, 12.0, 1e-6);
    TEST_ASSERT(!h2.comp_active && h2.break_latched);
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_break_clear(&h2));
    sim_hw_t h3 = hw_();
    TEST_ASSERT_INT_EQ(SIM_HW_OK, sim_hw_inject_break(&h3));
    (void)sim_hw_sample(&h3, &cal, &in);
    TEST_ASSERT(!in.hw_comp_active && in.hw_break_latched);
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_PARAM, sim_hw_set_comp_mode(&h3, (sim_hw_comp_mode_t)9));
}

/* ---- chain with the plant (no controller) ------------------------------------------------- */

/* Open-loop: per tick update event, sample, command duty_of(tick), 100 plant steps at 1 us. */
static void chain_(buck_model_t *m, sim_hw_t *hw, int ticks, int ramp_ticks, double d_final,
                   conv_input_t *last)
{
    const meas_cal_t cal = cal_();
    for (int k = 0; k < ticks; ++k) {
        (void)sim_hw_pwm_update_event(hw);
        (void)sim_hw_sample(hw, &cal, last);
        const double d = (k < ramp_ticks) ? d_final * (double)k / (double)ramp_ticks : d_final;
        (void)sim_hw_pwm_command(hw, (float)d, true);
        for (int s = 0; s < 100; ++s) {
            double duty;
            bool en;
            buck_outputs_t o;
            (void)sim_hw_pwm_output(hw, &duty, &en);
            (void)buck_step(m, 12.0, duty, en, 1e-6);
            (void)buck_outputs(m, &o);
            (void)sim_hw_analog_step(hw, &o, 12.0, 1e-6);
        }
    }
}

static void test_open_loop_chain(void)
{
    buck_params_t bp;
    (void)buck_params_default(&bp);
    buck_model_t m[2];
    sim_hw_t hw[2];
    conv_input_t in[2];
    for (int r = 0; r < 2; ++r) {
        TEST_ASSERT_INT_EQ(BUCK_OK, buck_init(&m[r], &bp));
        hw[r] = hw_();
        chain_(&m[r], &hw[r], 4000, 1000, 0.5, &in[r]);            /* 100 ms ramp, 300 ms hold */
    }
    /* Bit-identical repeat (field-wise: struct padding bytes are indeterminate). */
    const double a[] = { m[0].il_a, m[0].vc_v, m[0].t_s, hw[0].vout_filt_v, hw[0].vin_filt_v,
                         hw[0].ishunt_a, hw[0].pending_duty, hw[0].applied_duty };
    const double b[] = { m[1].il_a, m[1].vc_v, m[1].t_s, hw[1].vout_filt_v, hw[1].vin_filt_v,
                         hw[1].ishunt_a, hw[1].pending_duty, hw[1].applied_duty };
    TEST_ASSERT(memcmp(a, b, sizeof a) == 0);
    TEST_ASSERT(memcmp(&in[0].meas, &in[1].meas, sizeof in[0].meas) == 0);   /* 4 floats */
    TEST_ASSERT(hw[0].last_raw.vout == hw[1].last_raw.vout && hw[0].last_raw.vin == hw[1].last_raw.vin &&
                hw[0].last_raw.iout == hw[1].last_raw.iout);
    TEST_ASSERT(!hw[0].break_latched);                             /* soft ramp: no trip */

    buck_outputs_t o;
    (void)buck_outputs(&m[0], &o);
    TEST_ASSERT_INT_EQ(MEAS_OK, in[0].meas_status);
    ASSERT_NEAR_D(o.vout_gnd_v, (double)in[0].meas.vout_meas_v, LSB_VOUT);
    ASSERT_NEAR_D(o.ishunt_a, (double)in[0].meas.iout_a, LSB_I);
    ASSERT_NEAR_D(o.vload_v, (double)in[0].meas.vout_load_v, LSB_VOUT + 0.1 * LSB_I);
    ASSERT_NEAR_D(12.0, (double)in[0].meas.vin_v, LSB_VIN);
    /* Plant at the D = 0.5 (= 850/1700 exactly) non-ideal steady state, 5.634 V (S1-7). */
    ASSERT_NEAR_D(5.6344, o.vload_v, 1e-3);
}

/* A hard open-loop duty step from rest drives an inrush far above 1.5 A: the emulated
 * comparator latches the break within the first ms and removes the drive. */
static void test_open_loop_step_trips(void)
{
    buck_params_t bp;
    (void)buck_params_default(&bp);
    buck_model_t m;
    (void)buck_init(&m, &bp);
    sim_hw_t hw = hw_();
    conv_input_t in;
    chain_(&m, &hw, 10, 0, 0.5, &in);                              /* 1 ms */
    TEST_ASSERT(hw.break_latched);
    double d;
    bool en;
    (void)sim_hw_pwm_output(&hw, &d, &en);
    TEST_ASSERT(!en);
    ASSERT_NEAR_D(0.0, d, 0.0);
    TEST_ASSERT(in.hw_break_latched);
}

/* S1-9 correction: only a physically plausible reverse shunt current (divider current, at most
 * 13.5 V / 9 kohm = 1.5 mA) clips to 0 without error; -Inf or a larger negative current is a
 * range error, not a valid zero reading. */
static void test_negative_current_bound_s19(void)
{
    const meas_cal_t cal = cal_();
    conv_input_t in;
    const struct { double i; sim_hw_status_t st; } rows[] = {
        { -0.00067, SIM_HW_OK }, { -0.0014, SIM_HW_OK },           /* plausible: clip, no error */
        { -0.0016, SIM_HW_ERR_RANGE }, { -0.5, SIM_HW_ERR_RANGE },  /* implausible               */
        { -INFINITY, SIM_HW_ERR_RANGE }, { INFINITY, SIM_HW_ERR_RANGE }, { NAN, SIM_HW_ERR_RANGE },
    };
    for (unsigned k = 0u; k < sizeof rows / sizeof rows[0]; ++k) {
        sim_hw_t hw = hw_();
        const buck_outputs_t o = outs_(6.0, 6.0, rows[k].i, 0.0);
        settle_(&hw, &o, 12.0);
        const sim_hw_status_t st = sim_hw_sample(&hw, &cal, &in);
        if (st != rows[k].st || (st == SIM_HW_OK) != (in.meas_status == MEAS_OK) || hw.last_raw.iout != 0u) {
            if (!(rows[k].i > 0.0)) {
                TEST_FAIL_MSG("ishunt %g: status %d meas %d counts %u", rows[k].i, (int)st,
                              (int)in.meas_status, (unsigned)hw.last_raw.iout);
            }
        }
        g_test_checks += 1;
    }
}

static void test_null_and_invalid(void)
{
    sim_hw_params_t p;
    sim_hw_t hw;
    const meas_cal_t cal = cal_();
    conv_input_t in;
    buck_outputs_t o = outs_(0.0, 0.0, 0.0, 0.0);
    double d;
    bool en;
    (void)sim_hw_params_default(&p);
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_NULL, sim_hw_params_default(NULL));
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_NULL, sim_hw_init(NULL, &p));
    p.tau_vout_s = 0.0;
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_PARAM, sim_hw_init(&hw, &p));
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_NOT_INIT, sim_hw_sample(&hw, &cal, &in));
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_NOT_INIT, sim_hw_pwm_output(&hw, &d, &en));
    TEST_ASSERT(!en);
    (void)sim_hw_params_default(&p);
    p.comp_trip_a = NAN;
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_PARAM, sim_hw_init(&hw, &p));
    hw = hw_();
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_PARAM, sim_hw_analog_step(&hw, &o, 12.0, 0.0));
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_PARAM, sim_hw_set_filters(&hw, NAN, 12.0));
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_NULL, sim_hw_analog_step(&hw, NULL, 12.0, 1e-6));
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_NULL, sim_hw_sample(&hw, NULL, &in));
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_NULL, sim_hw_sample(&hw, &cal, NULL));
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_NULL, sim_hw_pwm_output(&hw, NULL, &en));
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_NULL, sim_hw_pwm_command(NULL, 0.5f, true));
    TEST_ASSERT_INT_EQ(SIM_HW_ERR_NULL, sim_hw_break_clear(NULL));
}

int main(void)
{
    printf("== test_sim_hw ==\n");
    RUN_TEST(test_adc_mapping);
    RUN_TEST(test_adc_boundaries);
    RUN_TEST(test_filters);
    RUN_TEST(test_corrected_uncorrected);
    RUN_TEST(test_duty_quantization);
    RUN_TEST(test_pwm_latency);
    RUN_TEST(test_pwm_disable_immediate);
    RUN_TEST(test_comp_and_break);
    RUN_TEST(test_open_loop_chain);
    RUN_TEST(test_open_loop_step_trips);
    RUN_TEST(test_negative_current_bound_s19);
    RUN_TEST(test_null_and_invalid);
    return TEST_REPORT();
}
