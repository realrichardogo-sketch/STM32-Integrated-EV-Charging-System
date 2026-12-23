/*
 * test_s22.c - host tests for the pure S2-2 logic: s22_logic.c and ol_ctrl.c (with the frozen
 * Stage 1 meas/fault/ramp modules linked unchanged).
 *
 * Inputs are SIMULATED measurements written by the test; nothing here exercises hardware,
 * peripheral routing, comparator latency or the TIM1 break. Those need the bench procedure.
 *
 * Coverage:
 *   duty -> CCR1 mapping, M4 zero-duty rule, 0.80 limit       test_duty_to_ccr
 *   VREF+ from VREFINT, window, DAC code, count normalization  test_vref_dac_normalize
 *   feed-forward duty bounds                                   test_ff_duty
 *   START rules (setpoint, VIN window incl. 10.28 V)           test_start_rules
 *   ramp 0 -> 5 V in 1250 ticks, duty = vref/vin, RUN          test_ramp_and_duty
 *   duty bound at low VIN / 8 V                                test_duty_bound_8v
 *   hardware break -> FAULT on the same sample, CLEAR rules    test_hw_break_and_clear
 *   software OV (2 samples) and OC (3 samples)                 test_sw_ov_oc
 *   STOP, no-output fault in RUN                               test_stop_and_no_output
 *   ADC-path scaling at VREF+ = 3.25 V (Nucleo default)        test_adc_path_scaling
 *   BENCH D50 VIN interlock threshold                          test_vin_present
 *   BENCH D50 entry conditions (each refusal reason)           test_test_entry_check
 *   mailbox freshness limit                                    test_cmd_fresh
 */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "config.h"
#include "meas.h"
#include "ol_ctrl.h"
#include "s22_config.h"
#include "s22_logic.h"
#include "test_util.h"

static conv_input_t in_(float vout_meas, float vin, float iout)
{
    meas_cal_t cal;
    (void)meas_cal_init(&cal);
    conv_input_t in;
    memset(&in, 0, sizeof in);
    in.meas_status = meas_from_physical(&cal, vout_meas, vin, iout, &in.meas);
    return in;
}

static conv_output_t step_(ol_ctrl_t *c, const conv_input_t *in, conv_cmd_type_t t, float v)
{
    conv_cmd_t cmd = { t, v };
    conv_output_t out;
    memset(&out, 0, sizeof out);
    (void)ol_ctrl_step(c, in, (t == CONV_CMD_NONE) ? NULL : &cmd, &out);
    return out;
}

/* ---- s22_logic ------------------------------------------------------------------------------ */

static void test_duty_to_ccr(void)
{
    TEST_ASSERT_INT_EQ(1701, s22_duty_to_ccr(0.0f));
    TEST_ASSERT_INT_EQ(1701, s22_duty_to_ccr(-0.1f));
    TEST_ASSERT_INT_EQ(1701, s22_duty_to_ccr(NAN));
    TEST_ASSERT_INT_EQ(1701, s22_duty_to_ccr(0.0002f));   /* rounds to 0 counts -> OFF (M4) */
    TEST_ASSERT_INT_EQ(1699, s22_duty_to_ccr(1.0f / 1700.0f));
    TEST_ASSERT_INT_EQ(1530, s22_duty_to_ccr(0.10f));     /* same as S2-1 D10 */
    TEST_ASSERT_INT_EQ(850, s22_duty_to_ccr(0.50f));      /* same as S2-1 D50 */
    TEST_ASSERT_INT_EQ(340, s22_duty_to_ccr(0.80f));      /* same as S2-1 D80 */
    TEST_ASSERT_INT_EQ(340, s22_duty_to_ccr(0.95f));      /* limited to P2_CFG_DUTY_MAX */
    TEST_ASSERT_INT_EQ(1701, s22_duty_to_ccr(INFINITY));  /* non-finite -> OFF */
    for (int i = 0; i <= 1000; ++i) {
        const uint32_t ccr = s22_duty_to_ccr((float)i / 1000.0f);
        TEST_ASSERT((ccr == P2_CCR_OFF) || ((ccr >= 340u) && (ccr < P2_TIM1_ARR)));
    }
}

static void test_vref_dac_normalize(void)
{
    /* VREFINT_CAL 1654 at 3.0 V; reading 1526.8 -> 3.25 V (Nucleo TL1431 default). */
    TEST_ASSERT_FLOAT_NEAR(3.25f, s22_vrefp_from_vrefint(1654u, 1526.769f), 1e-4f);
    TEST_ASSERT_FLOAT_NEAR(0.0f, s22_vrefp_from_vrefint(0xFFFFu, 1500.0f), 0.0f);
    TEST_ASSERT_FLOAT_NEAR(0.0f, s22_vrefp_from_vrefint(1654u, 0.0f), 0.0f);
    TEST_ASSERT(s22_vrefp_valid(3.25f));
    TEST_ASSERT(s22_vrefp_valid(3.30f));
    TEST_ASSERT(!s22_vrefp_valid(2.50f));      /* SB14 ON variant: VIN would clip at 10.7 V */
    TEST_ASSERT(!s22_vrefp_valid(NAN));

    TEST_ASSERT_FLOAT_NEAR(2.40f, S22_OC_TRIP_PIN_V, 1e-6f);
    TEST_ASSERT_INT_EQ(2978, s22_dac_code(2.40f, 3.30f));   /* Rev B design value */
    TEST_ASSERT_INT_EQ(3024, s22_dac_code(2.40f, 3.25f));   /* at the Nucleo default VREF+ */
    TEST_ASSERT_INT_EQ(4095, s22_dac_code(3.40f, 3.25f));
    TEST_ASSERT_INT_EQ(4095, s22_dac_code(2.40f, 0.0f));

    TEST_ASSERT_INT_EQ(2000, s22_normalize_counts(2000u, 3.30f));
    TEST_ASSERT_INT_EQ(1970, s22_normalize_counts(2000u, 3.25f));
    TEST_ASSERT_INT_EQ(4096, s22_normalize_counts(4095u, 3.25f));   /* saturated -> range error */
    TEST_ASSERT_INT_EQ(4096, s22_normalize_counts(100u, NAN));
}

static void test_ff_duty(void)
{
    TEST_ASSERT_FLOAT_NEAR(5.0f / 12.0f, s22_ff_duty(5.0f, 12.0f), 1e-6f);
    TEST_ASSERT_FLOAT_NEAR(P2_CFG_DUTY_MAX, s22_ff_duty(8.0f, 9.0f), 0.0f);
    TEST_ASSERT_FLOAT_NEAR(0.0f, s22_ff_duty(8.0f, 0.5f), 0.0f);
    TEST_ASSERT_FLOAT_NEAR(0.0f, s22_ff_duty(0.0f, 12.0f), 0.0f);
    TEST_ASSERT_FLOAT_NEAR(0.0f, s22_ff_duty(NAN, 12.0f), 0.0f);
    TEST_ASSERT_FLOAT_NEAR(0.0f, s22_ff_duty(5.0f, INFINITY), 0.0f);
}

/* ---- ol_ctrl -------------------------------------------------------------------------------- */

static void test_start_rules(void)
{
    ol_ctrl_t c;
    TEST_ASSERT_INT_EQ(CONV_OK, ol_ctrl_init(&c));
    conv_input_t in = in_(0.0f, 12.24f, 0.0f);

    conv_output_t o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, o.state);
    TEST_ASSERT(!o.pwm_enable);

    o = step_(&c, &in, CONV_CMD_START, 0.0f);                 /* no setpoint yet */
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_PARAM, o.cmd_result);
    o = step_(&c, &in, CONV_CMD_SET_VREF, 9.0f);              /* outside 2..8 V */
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_PARAM, o.cmd_result);
    o = step_(&c, &in, CONV_CMD_SET_VREF, 5.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    TEST_ASSERT(!o.pwm_enable);                               /* SET never starts */

    /* Measured PCB input behind the temporary current-limiting network: 10.28 V < 10.5 V. */
    conv_input_t low = in_(0.0f, 10.28f, 0.0f);
    o = step_(&c, &low, CONV_CMD_START, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_VIN, o.cmd_result);
    TEST_ASSERT(!o.pwm_enable);
    conv_input_t high = in_(0.0f, 13.6f, 0.0f);
    o = step_(&c, &high, CONV_CMD_START, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_VIN, o.cmd_result);

    o = step_(&c, &in, CONV_CMD_START, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_SOFT_START, o.state);
    TEST_ASSERT(o.pwm_enable);
    TEST_ASSERT_FLOAT_NEAR(0.004f, o.vref_v, 1e-6f);           /* first ramp step, from 0 V */
    TEST_ASSERT_FLOAT_NEAR(0.004f / 12.24f, o.duty, 1e-6f);

    o = step_(&c, &in, CONV_CMD_START, 0.0f);                 /* START while running */
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_STATE, o.cmd_result);
}

static void test_ramp_and_duty(void)
{
    ol_ctrl_t c;
    (void)ol_ctrl_init(&c);
    conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    (void)step_(&c, &in, CONV_CMD_SET_VREF, 5.0f);
    conv_output_t o = step_(&c, &in, CONV_CMD_START, 0.0f);
    int ticks = 1;
    while ((o.state == CONV_STATE_SOFT_START) && (ticks < 5000)) {
        in = in_(o.vref_v, 12.0f, o.vref_v / 10.0f);         /* output follows the reference */
        o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
        ++ticks;
        TEST_ASSERT(o.duty <= P2_CFG_DUTY_MAX);
    }
    TEST_ASSERT_INT_EQ(1250, ticks);                          /* 125 ms at 40 V/s */
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, o.state);
    TEST_ASSERT_FLOAT_NEAR(5.0f, o.vref_v, 0.0f);
    TEST_ASSERT_FLOAT_NEAR(5.0f / 12.0f, o.duty, 1e-6f);
    TEST_ASSERT_INT_EQ(0, o.fault_latched);
    TEST_ASSERT_INT_EQ(992, s22_duty_to_ccr(o.duty));         /* 1700 - round(1700 * 5/12) */
}

static void test_duty_bound_8v(void)
{
    ol_ctrl_t c;
    (void)ol_ctrl_init(&c);
    conv_input_t in = in_(0.0f, 10.5f, 0.0f);
    (void)step_(&c, &in, CONV_CMD_SET_VREF, 8.0f);
    conv_output_t o = step_(&c, &in, CONV_CMD_START, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    for (int i = 0; i < 2100; ++i) {
        in = in_(o.vref_v, 10.5f, o.vref_v / 10.0f);
        o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
    }
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, o.state);
    TEST_ASSERT_FLOAT_NEAR(8.0f / 10.5f, o.duty, 1e-6f);      /* 0.762 */
    /* A short input dip (below the 10 ms VIN_UV persistence) is bounded by the 0.80 limit. */
    in = in_(8.0f, 9.0f, 0.8f);
    o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, o.state);
    TEST_ASSERT_FLOAT_NEAR(P2_CFG_DUTY_MAX, o.duty, 0.0f);
}

static void test_hw_break_and_clear(void)
{
    ol_ctrl_t c;
    (void)ol_ctrl_init(&c);
    conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    (void)step_(&c, &in, CONV_CMD_SET_VREF, 2.0f);
    conv_output_t o = step_(&c, &in, CONV_CMD_START, 0.0f);
    TEST_ASSERT(o.pwm_enable);

    /* COMP1 trips: hardware has already cleared MOE; software must follow on the same sample. */
    in = in_(0.0f, 12.0f, 0.0f);
    in.hw_comp_active = true;
    in.hw_break_latched = true;
    o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, o.state);
    TEST_ASSERT(!o.pwm_enable);
    TEST_ASSERT_FLOAT_NEAR(0.0f, o.duty, 0.0f);
    TEST_ASSERT_INT_EQ(FAULT_HW_OC, o.fault_primary);

    o = step_(&c, &in, CONV_CMD_STOP, 0.0f);                  /* STOP never clears a fault */
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_STATE, o.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, o.state);
    o = step_(&c, &in, CONV_CMD_START, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_STATE, o.cmd_result);

    /* COMP1 low, BIF still set (driver could not clear it): CLEAR refused. */
    in.hw_comp_active = false;
    o = step_(&c, &in, CONV_CMD_CLEAR, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_UNSAFE, o.cmd_result);
    TEST_ASSERT((o.clear_blockers & FAULT_CLR_BREAK) != 0u);

    /* Current at 0.15 A: CLEAR refused (D7). */
    in = in_(0.0f, 12.0f, 0.15f);
    o = step_(&c, &in, CONV_CMD_CLEAR, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_UNSAFE, o.cmd_result);

    /* BIF cleared by the driver, current 0: CLEAR -> OFF, no automatic restart. */
    in = in_(0.0f, 12.0f, 0.0f);
    o = step_(&c, &in, CONV_CMD_CLEAR, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, o.state);
    TEST_ASSERT(!o.pwm_enable);
    for (int i = 0; i < 100; ++i) {
        o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
        TEST_ASSERT(!o.pwm_enable);
    }
}

static void test_sw_ov_oc(void)
{
    ol_ctrl_t c;
    (void)ol_ctrl_init(&c);
    conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    (void)step_(&c, &in, CONV_CMD_SET_VREF, 8.0f);
    (void)step_(&c, &in, CONV_CMD_START, 0.0f);

    in = in_(9.5f, 12.0f, 0.0f);                              /* > 9.0 V absolute OV */
    conv_output_t o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
    TEST_ASSERT(o.pwm_enable);                                /* 1st sample: not yet */
    o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, o.state);            /* 2nd sample: latched */
    TEST_ASSERT(!o.pwm_enable);
    TEST_ASSERT((o.fault_latched & FAULT_BIT(FAULT_OUT_OV)) != 0u);

    (void)ol_ctrl_init(&c);
    in = in_(0.0f, 12.0f, 0.0f);
    (void)step_(&c, &in, CONV_CMD_SET_VREF, 5.0f);
    (void)step_(&c, &in, CONV_CMD_START, 0.0f);
    in = in_(0.1f, 12.0f, 1.1f);                              /* > 1.0 A */
    o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
    o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
    TEST_ASSERT(o.pwm_enable);
    o = step_(&c, &in, CONV_CMD_NONE, 0.0f);                  /* 3rd consecutive sample (D1) */
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, o.state);
    TEST_ASSERT((o.fault_latched & FAULT_BIT(FAULT_OUT_OC)) != 0u);
}

static void test_stop_and_no_output(void)
{
    ol_ctrl_t c;
    (void)ol_ctrl_init(&c);
    conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    (void)step_(&c, &in, CONV_CMD_SET_VREF, 2.0f);
    conv_output_t o = step_(&c, &in, CONV_CMD_START, 0.0f);
    while (o.state == CONV_STATE_SOFT_START) {
        in = in_(o.vref_v, 12.0f, 0.0f);
        o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
    }
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, o.state);
    o = step_(&c, &in, CONV_CMD_STOP, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, o.state);
    TEST_ASSERT(!o.pwm_enable);

    /* RUN with no output (power stage absent): NO_OUTPUT after 1000 samples (100 ms). */
    (void)ol_ctrl_init(&c);
    in = in_(0.0f, 12.0f, 0.0f);
    (void)step_(&c, &in, CONV_CMD_SET_VREF, 2.0f);
    o = step_(&c, &in, CONV_CMD_START, 0.0f);
    while (o.state == CONV_STATE_SOFT_START) {
        in = in_(o.vref_v, 12.0f, 0.0f);
        o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
    }
    in = in_(0.0f, 12.0f, 0.0f);
    int n = 0;
    while ((o.state == CONV_STATE_RUN) && (n < 2000)) {
        o = step_(&c, &in, CONV_CMD_NONE, 0.0f);
        ++n;
    }
    TEST_ASSERT_INT_EQ(1000, n);
    TEST_ASSERT_INT_EQ(FAULT_NO_OUTPUT, o.fault_primary);
}

static void test_adc_path_scaling(void)
{
    /* Raw counts at VREF+ = 3.25 V for 12.00 V in, 5.00 V out, 0.50 A, normalized, then Stage 1
     * meas_from_adc(): the physical values must come back within one count of each channel. */
    const float vrefp = 3.25f;
    const float vin_pin = 12.0f * P2_HW_VIN_DIVIDER_RATIO;
    const float vout_pin = 5.0f * P2_HW_VOUT_DIVIDER_RATIO;
    const float i_pin = 0.5f * P2_HW_ISENSE_GAIN_V_PER_A;
    adc_raw_t raw = {
        .vout = (uint16_t)(vout_pin / vrefp * 4095.0f + 0.5f),
        .vin = (uint16_t)(vin_pin / vrefp * 4095.0f + 0.5f),
        .iout = (uint16_t)(i_pin / vrefp * 4095.0f + 0.5f),
    };
    adc_raw_t n = {
        .vout = s22_normalize_counts(raw.vout, vrefp),
        .vin = s22_normalize_counts(raw.vin, vrefp),
        .iout = s22_normalize_counts(raw.iout, vrefp),
    };
    meas_cal_t cal;
    (void)meas_cal_init(&cal);
    meas_t m;
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_from_adc(&cal, &n, &m));
    TEST_ASSERT_FLOAT_NEAR(12.0f, m.vin_v, 0.008f);
    TEST_ASSERT_FLOAT_NEAR(5.0f, m.vout_meas_v, 0.008f);
    TEST_ASSERT_FLOAT_NEAR(0.5f, m.iout_a, 0.0012f);

    /* Without normalization (Stage 1 assumes 3.3 V) the readings would be 1.5 % high. */
    meas_t m_raw;
    (void)meas_from_adc(&cal, &raw, &m_raw);
    TEST_ASSERT(m_raw.vin_v > 12.15f);

    /* Saturated channel -> range error -> FAULT_MEAS (fail-safe). */
    raw.vin = 4095u;
    n.vin = s22_normalize_counts(raw.vin, vrefp);
    TEST_ASSERT_INT_EQ(MEAS_ERR_RANGE, meas_from_adc(&cal, &n, &m));
}

static void test_vin_present(void)
{
    /* 1.0 V at VIN = 0.2326 V at PA1 = 293.1 counts at VREF+ 3.25 V. */
    TEST_ASSERT(!s22_vin_present(0u, 3.25f));
    TEST_ASSERT(!s22_vin_present(293u, 3.25f));
    TEST_ASSERT(s22_vin_present(294u, 3.25f));
    TEST_ASSERT(s22_vin_present(2400u, 3.25f));      /* 12 V input */
    /* Fail-safe cases count as present. */
    TEST_ASSERT(s22_vin_present(4095u, 3.25f));
    TEST_ASSERT(s22_vin_present(0u, 0.0f));
    TEST_ASSERT(s22_vin_present(0u, NAN));
}

static s22_test_in_t test_ok_in_(void)
{
    s22_test_in_t ti;
    memset(&ti, 0, sizeof ti);
    ti.state = (uint32_t)CONV_STATE_OFF;
    ti.meas_ok = true;
    ti.iout_a = 0.0f;
    ti.raw_vin = 0u;
    ti.vrefp_v = 3.25f;
    /* An unpowered input reports VIN_UV as present in OFF; it must not block the bench mode. */
    ti.fault_present = FAULT_BIT(FAULT_VIN_UV);
    return ti;
}

static void test_test_entry_check(void)
{
    s22_test_in_t ti = test_ok_in_();
    TEST_ASSERT_INT_EQ(0, (int)s22_test_entry_check(&ti));

    ti = test_ok_in_(); ti.state = (uint32_t)CONV_STATE_FAULT;
    TEST_ASSERT_INT_EQ((int)S22_TEST_REF_STATE, (int)s22_test_entry_check(&ti));
    ti = test_ok_in_(); ti.state = (uint32_t)CONV_STATE_RUN;
    TEST_ASSERT_INT_EQ((int)S22_TEST_REF_STATE, (int)s22_test_entry_check(&ti));
    ti = test_ok_in_(); ti.fault_latched = FAULT_BIT(FAULT_HW_OC);
    TEST_ASSERT_INT_EQ((int)S22_TEST_REF_LATCHED, (int)s22_test_entry_check(&ti));
    ti = test_ok_in_(); ti.comp1_high = true;
    TEST_ASSERT_INT_EQ((int)S22_TEST_REF_COMP, (int)s22_test_entry_check(&ti));
    ti = test_ok_in_(); ti.bif = true;
    TEST_ASSERT_INT_EQ((int)S22_TEST_REF_BIF, (int)s22_test_entry_check(&ti));
    ti = test_ok_in_(); ti.meas_ok = false;
    TEST_ASSERT_INT_EQ((int)S22_TEST_REF_MEAS, (int)s22_test_entry_check(&ti));
    ti = test_ok_in_(); ti.iout_a = 0.1f;                  /* not below the 0.1 A clear limit */
    TEST_ASSERT_INT_EQ((int)S22_TEST_REF_PRESENT, (int)s22_test_entry_check(&ti));
    ti = test_ok_in_(); ti.fault_present |= FAULT_BIT(FAULT_OUT_OV);
    TEST_ASSERT_INT_EQ((int)S22_TEST_REF_PRESENT, (int)s22_test_entry_check(&ti));
    ti = test_ok_in_(); ti.raw_vin = 2400u;                /* powered input -> interlock */
    TEST_ASSERT_INT_EQ((int)S22_TEST_REF_VIN, (int)s22_test_entry_check(&ti));
    ti = test_ok_in_(); ti.comp1_high = true; ti.bif = true; ti.raw_vin = 2400u;
    TEST_ASSERT_INT_EQ((int)(S22_TEST_REF_COMP | S22_TEST_REF_BIF | S22_TEST_REF_VIN),
                       (int)s22_test_entry_check(&ti));
    TEST_ASSERT(s22_test_entry_check(NULL) != 0u);
}

static void test_cmd_fresh(void)
{
    const uint32_t lim = 5u * 170000u;                      /* 5 ms at 170 MHz */
    TEST_ASSERT(s22_cmd_fresh(0u, lim));
    TEST_ASSERT(s22_cmd_fresh(lim - 1u, lim));
    TEST_ASSERT(!s22_cmd_fresh(lim, lim));
    TEST_ASSERT(!s22_cmd_fresh(0xFFFFFFFFu, lim));     /* wrapped age = very old */
}

int main(void)
{
    RUN_TEST(test_duty_to_ccr);
    RUN_TEST(test_vref_dac_normalize);
    RUN_TEST(test_ff_duty);
    RUN_TEST(test_start_rules);
    RUN_TEST(test_ramp_and_duty);
    RUN_TEST(test_duty_bound_8v);
    RUN_TEST(test_hw_break_and_clear);
    RUN_TEST(test_sw_ov_oc);
    RUN_TEST(test_stop_and_no_output);
    RUN_TEST(test_adc_path_scaling);
    RUN_TEST(test_vin_present);
    RUN_TEST(test_test_entry_check);
    RUN_TEST(test_cmd_fresh);
    return TEST_REPORT();
}
