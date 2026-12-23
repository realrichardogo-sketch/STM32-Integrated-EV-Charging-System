/*
 * test_converter.c - integration tests for the converter state machine (src/converter.c).
 *
 * The measurements are SIMULATED inputs written by the test (no plant model exists yet). These
 * tests show the state machine, command handling, fault shutdown and module wiring; they do NOT
 * demonstrate closed-loop voltage regulation.
 *
 * Coverage map (S1-6 authorization section 7):
 *   1 OFF: duty 0, PWM off              test_off_outputs_zero
 *   2 START rejected with bad VIN       test_start_rejections
 *   3 VIN = 0 in OFF: no UV latch       test_vin0_idle_no_latch
 *   4/5 START -> SOFT_START, from 0 V   test_start_enters_soft_start
 *   6/7 8 V after 2000 ticks, -> RUN    test_ramp_8v_2000_ticks
 *   8 STOP in SOFT_START and RUN        test_stop
 *   9 SET_VREF through the ramp         test_set_vref
 *  10 fault -> PWM off, FAULT           test_fault_shutdown
 *  11 invalid measurement -> immediate  test_invalid_measurement
 *  12 CLEAR refused while unsafe        test_clear_rejected
 *  13 CLEAR -> OFF, no restart          test_clear_success_no_restart
 *  14 repeated START is fresh           test_restart_is_fresh
 *  extra                                test_vin_fault_while_running, test_null_and_uninit
 *  15 PI / ramp / meas / fault regression: the other CTest executables.
 */
#include <stdint.h>
#include <string.h>

#include "config.h"
#include "converter.h"
#include "test_util.h"

#define STEP_V   (0.004f)   /* 40 V/s x 100 us, Rev B */

/* ---- helpers ---------------------------------------------------------------------------- */

static conv_input_t in_(float vload, float vin, float iout)
{
    conv_input_t in;
    memset(&in, 0, sizeof in);
    in.meas_status = MEAS_OK;
    in.meas.vout_load_v = vload;
    in.meas.vout_meas_v = vload + iout * 0.1f;
    in.meas.vin_v = vin;
    in.meas.iout_a = iout;
    return in;
}

static const conv_cmd_t k_start = { CONV_CMD_START, 0.0f };
static const conv_cmd_t k_stop = { CONV_CMD_STOP, 0.0f };
static const conv_cmd_t k_clear = { CONV_CMD_CLEAR, 0.0f };

static conv_cmd_t set_(float v)
{
    const conv_cmd_t c = { CONV_CMD_SET_VREF, v };
    return c;
}

static conv_output_t step_(converter_t *c, const conv_input_t *in, const conv_cmd_t *cmd)
{
    conv_output_t o;
    memset(&o, 0x5A, sizeof o);
    TEST_ASSERT_INT_EQ(CONV_OK, converter_step(c, in, cmd, &o));
    return o;
}

/* OFF and FAULT must always produce duty 0 and PWM disabled. */
static void expect_safe_(const conv_output_t *o, conv_state_t st)
{
    TEST_ASSERT_INT_EQ(st, o->state);
    TEST_ASSERT_FLOAT_BITEQ(0.0f, o->duty);
    TEST_ASSERT(!o->pwm_enable);
}

static void init_(converter_t *c)
{
    TEST_ASSERT_INT_EQ(CONV_OK, converter_init(c));
}

/* Initialized converter with setpoint v and a valid 12 V supply, started (first tick done). */
static conv_output_t started_(converter_t *c, float v, const conv_input_t *in)
{
    init_(c);
    const conv_cmd_t s = set_(v);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, step_(c, in, &s).cmd_result);
    const conv_output_t o = step_(c, in, &k_start);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    return o;
}

/* Drive an active converter until RUN with ideal tracking (vload = previous reference). */
static int run_to_target_(converter_t *c, float vin, int max_ticks)
{
    float vload = c->ramp.value_v;
    for (int k = 1; k <= max_ticks; ++k) {
        const conv_input_t in = in_(vload, vin, 0.3f);
        const conv_output_t o = step_(c, &in, NULL);
        vload = o.vref_v;
        if (o.state == CONV_STATE_RUN) {
            return k;
        }
    }
    return -1;
}

/* ---- tests -------------------------------------------------------------------------------- */

static void test_off_outputs_zero(void)
{
    converter_t c;
    init_(&c);
    const conv_input_t ins[] = { in_(0.0f, 12.0f, 0.0f), in_(5.0f, 12.0f, 0.5f),
                                 in_(0.0f, 0.0f, 0.0f), in_(8.0f, 13.5f, 0.0f) };
    const conv_cmd_t s5 = set_(5.0f);
    const conv_cmd_t *cmds[] = { NULL, &k_stop, &k_clear, &s5 };
    for (int k = 0; k < 4000; ++k) {
        const conv_output_t o = step_(&c, &ins[k % 4], cmds[(k / 4) % 4]);
        expect_safe_(&o, CONV_STATE_OFF);
        TEST_ASSERT_FLOAT_BITEQ(0.0f, o.vref_v);
    }
    /* Command results in OFF. */
    const conv_input_t ok = in_(0.0f, 12.0f, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, step_(&c, &ok, &k_stop).cmd_result);    /* no-op */
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_STATE, step_(&c, &ok, &k_clear).cmd_result);
    TEST_ASSERT_INT_EQ(CONV_CMD_NO_COMMAND, step_(&c, &ok, NULL).cmd_result);
    const conv_cmd_t none = { CONV_CMD_NONE, 0.0f };
    TEST_ASSERT_INT_EQ(CONV_CMD_NO_COMMAND, step_(&c, &ok, &none).cmd_result);
    const conv_cmd_t bogus = { (conv_cmd_type_t)77, 0.0f };
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_PARAM, step_(&c, &ok, &bogus).cmd_result);
}

static void test_start_rejections(void)
{
    converter_t c;
    init_(&c);
    const conv_input_t ok = in_(0.0f, 12.0f, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_PARAM, step_(&c, &ok, &k_start).cmd_result);   /* no setpoint */

    const float bad_vin[] = { 0.0f, 9.9f, 10.0f, 10.49f, 13.51f, 20.0f };
    for (unsigned k = 0u; k < sizeof bad_vin / sizeof bad_vin[0]; ++k) {
        init_(&c);
        const conv_cmd_t s = set_(5.0f);
        const conv_input_t in = in_(0.0f, bad_vin[k], 0.0f);
        (void)step_(&c, &in, &s);
        const conv_output_t o = step_(&c, &in, &k_start);
        TEST_ASSERT_INT_EQ(CONV_CMD_REJ_VIN, o.cmd_result);
        expect_safe_(&o, CONV_STATE_OFF);
    }
    const float edge_vin[] = { 10.5f, 13.5f };                     /* inclusive start window */
    for (unsigned k = 0u; k < 2u; ++k) {
        const conv_input_t in = in_(0.0f, edge_vin[k], 0.0f);
        const conv_output_t o = started_(&c, 5.0f, &in);
        TEST_ASSERT_INT_EQ(CONV_STATE_SOFT_START, o.state);
    }
    /* Present fault condition (COMP1 high, not latched): START refused. */
    init_(&c);
    const conv_cmd_t s = set_(5.0f);
    conv_input_t comp = ok;
    comp.hw_comp_active = true;
    (void)step_(&c, &comp, &s);
    conv_output_t o = step_(&c, &comp, &k_start);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_FAULT, o.cmd_result);
    expect_safe_(&o, CONV_STATE_OFF);
    /* Fault on the same sample as START: the fault wins. */
    conv_input_t brk = ok;
    brk.hw_break_latched = true;
    o = step_(&c, &brk, &k_start);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_STATE, o.cmd_result);
    expect_safe_(&o, CONV_STATE_FAULT);
}

static void test_vin0_idle_no_latch(void)
{
    converter_t c;
    init_(&c);
    const conv_input_t nosupply = in_(0.0f, 0.0f, 0.0f);
    for (int k = 0; k < 20000; ++k) {                              /* 2 s idle, 200 x persistence */
        const conv_output_t o = step_(&c, &nosupply, NULL);
        expect_safe_(&o, CONV_STATE_OFF);
        TEST_ASSERT_INT_EQ(0, o.fault_latched);
    }
    const conv_input_t ok = in_(0.0f, 12.0f, 0.0f);                /* supply appears: START works */
    const conv_cmd_t s = set_(5.0f);
    (void)step_(&c, &ok, &s);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, step_(&c, &ok, &k_start).cmd_result);
}

static void test_start_enters_soft_start(void)
{
    converter_t c;
    /* 0.5 A: vout_load 0 V, uncorrected vout_meas 0.05 V. The PI must use the LOAD voltage. */
    const conv_input_t in = in_(0.0f, 12.0f, 0.5f);
    const conv_output_t o = started_(&c, 5.0f, &in);
    TEST_ASSERT_INT_EQ(CONV_STATE_SOFT_START, o.state);
    TEST_ASSERT(o.pwm_enable);
    TEST_ASSERT_FLOAT_NEAR(STEP_V, o.vref_v, 1.0e-7f);            /* one step from 0 V */
    TEST_ASSERT_FLOAT_BITEQ(0.0f, c.ramp.origin_v);
    TEST_ASSERT_FLOAT_NEAR(5.0f, c.ramp.target_v, 0.0f);
    /* First PI step from integrator 0: e = 0.004 V, Kp = 0.01, Ki*Ts = 0.0021:
     * duty = 0.01*0.004 + 0.0021*0.004 = 4.84e-5 (hand-computed). */
    TEST_ASSERT_FLOAT_NEAR(4.84e-5f, o.duty, 1.0e-9f);   /* with vout_meas it would be 0 */
}

static void test_ramp_8v_2000_ticks(void)
{
    converter_t c;
    const conv_input_t in0 = in_(0.0f, 12.0f, 0.3f);
    conv_output_t o = started_(&c, 8.0f, &in0);                    /* tick 1 */
    float vload = o.vref_v;
    for (int k = 2; k <= 2000; ++k) {
        const conv_input_t in = in_(vload, 12.0f, 0.3f);
        o = step_(&c, &in, NULL);
        vload = o.vref_v;
        TEST_ASSERT(o.pwm_enable);
        TEST_ASSERT(o.duty >= 0.0f && o.duty <= 0.80f);
        if (k == 1000) { TEST_ASSERT_FLOAT_NEAR(4.0f, o.vref_v, 2.0e-6f); }
        if (k == 1999) {
            TEST_ASSERT_FLOAT_NEAR(7.996f, o.vref_v, 2.0e-6f);
            TEST_ASSERT_INT_EQ(CONV_STATE_SOFT_START, o.state);
        }
    }
    TEST_ASSERT_FLOAT_BITEQ(8.0f, o.vref_v);                       /* exactly 8 V at tick 2000 */
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, o.state);
    TEST_ASSERT(o.pwm_enable);
    const conv_input_t in = in_(8.0f, 12.0f, 0.3f);
    o = step_(&c, &in, NULL);
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, o.state);
    TEST_ASSERT_FLOAT_BITEQ(8.0f, o.vref_v);

    /* With no output response at all, the duty saturates at the 0.80 limit, never above. */
    const conv_input_t dead = in_(0.0f, 12.0f, 0.0f);
    (void)started_(&c, 8.0f, &dead);
    for (int k = 0; k < 900; ++k) {
        o = step_(&c, &dead, NULL);
        TEST_ASSERT(o.duty <= 0.80f);
    }
    TEST_ASSERT_FLOAT_BITEQ(0.80f, o.duty);
}

static void test_stop(void)
{
    converter_t c;
    const conv_input_t in = in_(1.0f, 12.0f, 0.1f);
    (void)started_(&c, 5.0f, &in);
    conv_output_t o = step_(&c, &in, NULL);
    TEST_ASSERT_INT_EQ(CONV_STATE_SOFT_START, o.state);
    o = step_(&c, &in, &k_stop);                                   /* STOP in SOFT_START */
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    expect_safe_(&o, CONV_STATE_OFF);

    (void)started_(&c, 5.0f, &in);
    TEST_ASSERT(run_to_target_(&c, 12.0f, 2000) > 0);
    o = step_(&c, &in, &k_stop);                                   /* STOP in RUN */
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    expect_safe_(&o, CONV_STATE_OFF);
    for (int k = 0; k < 100; ++k) {
        o = step_(&c, &in, NULL);
        expect_safe_(&o, CONV_STATE_OFF);
    }
}

static void test_set_vref(void)
{
    converter_t c;
    const conv_input_t in = in_(0.0f, 12.0f, 0.3f);
    (void)started_(&c, 5.0f, &in);
    TEST_ASSERT_INT_EQ(1249, run_to_target_(&c, 12.0f, 2000));     /* 1250 ticks incl. START */

    /* RUN: 5 -> 6 V slew-limited, 250 ticks, state stays RUN. */
    conv_input_t run_in = in_(5.0f, 12.0f, 0.3f);
    const conv_cmd_t s6 = set_(6.0f);
    conv_output_t o = step_(&c, &run_in, &s6);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    TEST_ASSERT_FLOAT_NEAR(5.004f, o.vref_v, 2.0e-6f);             /* one step, no jump */
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, o.state);
    for (int k = 2; k <= 250; ++k) {
        run_in = in_(o.vref_v, 12.0f, 0.3f);
        o = step_(&c, &run_in, NULL);
        TEST_ASSERT_INT_EQ(CONV_STATE_RUN, o.state);
    }
    TEST_ASSERT_FLOAT_BITEQ(6.0f, o.vref_v);

    /* Invalid setpoints rejected; target and setpoint unchanged. */
    const float bad[] = { 1.999f, 8.001f, 0.0f, NAN, INFINITY };
    for (unsigned k = 0u; k < 5u; ++k) {
        const conv_cmd_t sb = set_(bad[k]);
        o = step_(&c, &run_in, &sb);
        TEST_ASSERT_INT_EQ(CONV_CMD_REJ_PARAM, o.cmd_result);
        TEST_ASSERT_FLOAT_BITEQ(6.0f, c.ramp.target_v);
        TEST_ASSERT_FLOAT_BITEQ(6.0f, c.vset_v);
    }

    /* SOFT_START: retarget continues from the present reference. */
    const conv_input_t z = in_(0.0f, 12.0f, 0.3f);
    (void)started_(&c, 8.0f, &z);
    for (int k = 0; k < 499; ++k) {
        o = step_(&c, &z, NULL);
    }
    TEST_ASSERT_FLOAT_NEAR(2.0f, o.vref_v, 2.0e-6f);
    const conv_cmd_t s3 = set_(3.0f);
    o = step_(&c, &z, &s3);
    TEST_ASSERT_FLOAT_NEAR(2.004f, o.vref_v, 2.0e-6f);
    TEST_ASSERT_INT_EQ(249, run_to_target_(&c, 12.0f, 2000));      /* 2.004 -> 3.0 V */

    /* OFF: stored for the next START only, no output. */
    init_(&c);
    const conv_cmd_t s2 = set_(2.0f);
    o = step_(&c, &z, &s2);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    expect_safe_(&o, CONV_STATE_OFF);
    o = step_(&c, &z, &k_start);
    TEST_ASSERT_FLOAT_BITEQ(2.0f, c.ramp.target_v);
    TEST_ASSERT_INT_EQ(499, run_to_target_(&c, 12.0f, 2000));      /* 0 -> 2 V: 500 ticks */
}

/* Each fault class shuts down on the tick it latches; the tick before still runs. */
static void test_fault_shutdown(void)
{
    typedef struct { const char *name; conv_input_t in; int ticks; fault_code_t code; } row_t;
    row_t rows[6];
    rows[0].name = "abs OV";     rows[0].in = in_(9.4f, 12.0f, 0.3f);   rows[0].ticks = 2;
                                 rows[0].code = FAULT_OUT_OV;          /* meas 9.43 V > 9.0 */
    rows[1].name = "OC";         rows[1].in = in_(5.0f, 12.0f, 1.2f);   rows[1].ticks = 3;
                                 rows[1].code = FAULT_OUT_OC;
    rows[2].name = "HW break";   rows[2].in = in_(5.0f, 12.0f, 0.3f);   rows[2].ticks = 1;
                                 rows[2].in.hw_break_latched = true;  rows[2].code = FAULT_HW_OC;
    rows[3].name = "tracking OV"; rows[3].in = in_(6.5f, 12.0f, 0.0f);  rows[3].ticks = 20;
                                 rows[3].code = FAULT_TRACK_OV;        /* vref 5 + 1 = 6 < 6.5 */
    rows[4].name = "no output";  rows[4].in = in_(2.0f, 12.0f, 0.2f);   rows[4].ticks = 1000;
                                 rows[4].code = FAULT_NO_OUTPUT;       /* 2.0 < 0.5 x 5 V */
    rows[5].name = "VIN UV";     rows[5].in = in_(5.0f, 9.5f, 0.3f);    rows[5].ticks = 100;
                                 rows[5].code = FAULT_VIN_UV;
    for (unsigned r = 0u; r < 6u; ++r) {
        converter_t c;
        const conv_input_t start_in = in_(0.0f, 12.0f, 0.3f);
        (void)started_(&c, 5.0f, &start_in);
        (void)run_to_target_(&c, 12.0f, 2000);                     /* RUN at 5 V */
        conv_output_t o;
        for (int k = 1; k < rows[r].ticks; ++k) {
            o = step_(&c, &rows[r].in, NULL);
            if (o.state != CONV_STATE_RUN || !o.pwm_enable) {
                TEST_FAIL_MSG("%s: shut down early at tick %d", rows[r].name, k);
                break;
            }
        }
        o = step_(&c, &rows[r].in, NULL);
        expect_safe_(&o, CONV_STATE_FAULT);
        TEST_ASSERT_INT_EQ(rows[r].code, o.fault_primary);
        TEST_ASSERT(o.fault_latched & FAULT_BIT(rows[r].code));
        const conv_input_t safe = in_(0.0f, 12.0f, 0.0f);
        for (int k = 0; k < 50; ++k) {                             /* stays in FAULT */
            o = step_(&c, &safe, (k == 10) ? &k_start : ((k == 20) ? &k_stop : NULL));
            expect_safe_(&o, CONV_STATE_FAULT);
            if (k == 10 || k == 20) { TEST_ASSERT_INT_EQ(CONV_CMD_REJ_STATE, o.cmd_result); }
        }
    }
    /* Fault during SOFT_START. */
    converter_t c;
    const conv_input_t z = in_(0.0f, 12.0f, 0.3f);
    (void)started_(&c, 5.0f, &z);
    conv_input_t brk = z;
    brk.hw_break_latched = true;
    const conv_output_t o = step_(&c, &brk, NULL);
    expect_safe_(&o, CONV_STATE_FAULT);
}

static void test_invalid_measurement(void)
{
    const meas_status_t bad[] = { MEAS_ERR_NULL, MEAS_ERR_PARAM, MEAS_ERR_RANGE };
    for (unsigned k = 0u; k < 3u; ++k) {
        converter_t c;
        const conv_input_t z = in_(0.0f, 12.0f, 0.3f);
        (void)started_(&c, 5.0f, &z);
        (void)run_to_target_(&c, 12.0f, 2000);
        conv_input_t in = in_(5.0f, 12.0f, 0.3f);
        in.meas_status = bad[k];
        const conv_output_t o = step_(&c, &in, NULL);              /* same tick */
        expect_safe_(&o, CONV_STATE_FAULT);
        TEST_ASSERT_INT_EQ(FAULT_MEAS, o.fault_primary);
    }
    /* In OFF as well (a latched fault always means FAULT). */
    converter_t c;
    init_(&c);
    conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    in.meas.iout_a = NAN;
    const conv_output_t o = step_(&c, &in, NULL);
    expect_safe_(&o, CONV_STATE_FAULT);
}

static converter_t faulted_oc_(void)
{
    converter_t c;
    const conv_input_t z = in_(0.0f, 12.0f, 0.3f);
    (void)started_(&c, 5.0f, &z);
    const conv_input_t oc = in_(5.0f, 12.0f, 1.2f);
    for (int k = 0; k < 3; ++k) {
        (void)step_(&c, &oc, NULL);
    }
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, c.state);
    return c;
}

static void test_clear_rejected(void)
{
    typedef struct { const char *name; conv_input_t in; uint32_t blk; } row_t;
    row_t rows[6];
    for (unsigned k = 0u; k < 6u; ++k) {
        rows[k].in = in_(0.0f, 12.0f, 0.0f);
    }
    rows[0].name = "current 0.1 A";   rows[0].in.meas.iout_a = 0.1f;   rows[0].blk = FAULT_CLR_CURRENT;
    rows[1].name = "comparator high"; rows[1].in.hw_comp_active = true;
                                      rows[1].blk = FAULT_CLR_CONDITION | FAULT_CLR_COMP;
    rows[2].name = "break latched";   rows[2].in.hw_break_latched = true;
                                      rows[2].blk = FAULT_CLR_CONDITION | FAULT_CLR_BREAK;
    rows[3].name = "output OV";       rows[3].in.meas.vout_meas_v = 9.5f; rows[3].blk = FAULT_CLR_CONDITION;
    rows[4].name = "meas error";      rows[4].in.meas_status = MEAS_ERR_RANGE;
                                      rows[4].blk = FAULT_CLR_CONDITION | FAULT_CLR_MEAS | FAULT_CLR_CURRENT;
    rows[5].name = "no supply";       rows[5].in.meas.vin_v = 0.0f;   rows[5].blk = FAULT_CLR_CONDITION;
    for (unsigned k = 0u; k < 6u; ++k) {
        converter_t c = faulted_oc_();
        const conv_output_t o = step_(&c, &rows[k].in, &k_clear);
        if (o.cmd_result != CONV_CMD_REJ_UNSAFE || o.state != CONV_STATE_FAULT || o.pwm_enable ||
            (o.clear_blockers & rows[k].blk) != rows[k].blk) {
            TEST_FAIL_MSG("%s: result %d state %d blockers %#x", rows[k].name, (int)o.cmd_result,
                          (int)o.state, (unsigned)o.clear_blockers);
        }
        g_test_checks += 1;
    }
}

static void test_clear_success_no_restart(void)
{
    converter_t c = faulted_oc_();
    const conv_input_t safe = in_(0.0f, 12.0f, 0.0f);
    conv_output_t o = step_(&c, &safe, &k_clear);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    expect_safe_(&o, CONV_STATE_OFF);
    TEST_ASSERT_INT_EQ(0, o.fault_latched);
    for (int k = 0; k < 5000; ++k) {                               /* never restarts by itself */
        o = step_(&c, &safe, NULL);
        expect_safe_(&o, CONV_STATE_OFF);
    }
    o = step_(&c, &safe, &k_start);                                /* explicit START needed */
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_SOFT_START, o.state);

    /* HW break: clear only after the hardware layer has cleared the flag. */
    init_(&c);
    conv_input_t hw = safe;
    hw.hw_break_latched = true;
    hw.hw_comp_active = true;
    (void)step_(&c, &hw, NULL);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_UNSAFE, step_(&c, &hw, &k_clear).cmd_result);
    hw.hw_comp_active = false;
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_UNSAFE, step_(&c, &hw, &k_clear).cmd_result);
    hw.hw_break_latched = false;
    o = step_(&c, &hw, &k_clear);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, o.cmd_result);
    expect_safe_(&o, CONV_STATE_OFF);
}

static void test_restart_is_fresh(void)
{
    converter_t c;
    const conv_input_t z = in_(0.0f, 12.0f, 0.0f);
    const conv_output_t first = started_(&c, 8.0f, &z);
    float vref = first.vref_v;
    for (int k = 0; k < 3000; ++k) {                               /* output lags by 0.5 V */
        const float lag = (vref > 0.5f) ? (vref - 0.5f) : 0.0f;
        const conv_input_t low = in_(lag, 12.0f, 0.3f);
        const conv_output_t o = step_(&c, &low, NULL);
        TEST_ASSERT(o.pwm_enable);
        vref = o.vref_v;
    }
    TEST_ASSERT(pi_get_integrator(&c.pi) > 0.1f);
    TEST_ASSERT(c.ramp.value_v > 7.9f);
    (void)step_(&c, &z, &k_stop);
    const conv_output_t again = step_(&c, &z, &k_start);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, again.cmd_result);
    TEST_ASSERT_FLOAT_BITEQ(first.vref_v, again.vref_v);           /* ramp from 0 V again */
    TEST_ASSERT_FLOAT_BITEQ(first.duty, again.duty);               /* PI integrator from 0 */
    TEST_ASSERT_INT_EQ(1999, run_to_target_(&c, 12.0f, 3000));     /* full 2000-tick ramp */
}

static void test_vin_fault_while_running(void)
{
    converter_t c;
    const conv_input_t z = in_(0.0f, 12.0f, 0.3f);
    (void)started_(&c, 5.0f, &z);
    const conv_input_t ov = in_(0.0f, 14.0f, 0.3f);                /* input OV in SOFT_START */
    conv_output_t o;
    for (int k = 0; k < 99; ++k) {
        o = step_(&c, &ov, NULL);
        TEST_ASSERT(o.pwm_enable);
    }
    o = step_(&c, &ov, NULL);
    expect_safe_(&o, CONV_STATE_FAULT);
    TEST_ASSERT_INT_EQ(FAULT_VIN_OV, o.fault_primary);
}

static void test_null_and_uninit(void)
{
    converter_t c;
    conv_output_t o;
    const conv_input_t ok = in_(0.0f, 12.0f, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_ERR_NULL, converter_init(NULL));
    TEST_ASSERT_INT_EQ(CONV_ERR_NULL, converter_step(NULL, &ok, NULL, &o));
    expect_safe_(&o, CONV_STATE_FAULT);

    memset(&c, 0, sizeof c);                                       /* never initialized */
    memset(&o, 0x5A, sizeof o);
    TEST_ASSERT_INT_EQ(CONV_ERR_NOT_INIT, converter_step(&c, &ok, &k_start, &o));
    expect_safe_(&o, CONV_STATE_OFF);

    /* NULL input while running: immediate FAULT (FAULT_INPUT). */
    (void)started_(&c, 5.0f, &ok);
    TEST_ASSERT_INT_EQ(CONV_ERR_NULL, converter_step(&c, NULL, NULL, &o));
    expect_safe_(&o, CONV_STATE_FAULT);
    TEST_ASSERT_INT_EQ(FAULT_INPUT, o.fault_primary);

    /* NULL output while running: converter goes to FAULT as well. */
    (void)started_(&c, 5.0f, &ok);
    TEST_ASSERT_INT_EQ(CONV_ERR_NULL, converter_step(&c, &ok, NULL, NULL));
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, c.state);
}

int main(void)
{
    printf("== test_converter ==\n");
    RUN_TEST(test_off_outputs_zero);
    RUN_TEST(test_start_rejections);
    RUN_TEST(test_vin0_idle_no_latch);
    RUN_TEST(test_start_enters_soft_start);
    RUN_TEST(test_ramp_8v_2000_ticks);
    RUN_TEST(test_stop);
    RUN_TEST(test_set_vref);
    RUN_TEST(test_fault_shutdown);
    RUN_TEST(test_invalid_measurement);
    RUN_TEST(test_clear_rejected);
    RUN_TEST(test_clear_success_no_restart);
    RUN_TEST(test_restart_is_fresh);
    RUN_TEST(test_vin_fault_while_running);
    RUN_TEST(test_null_and_uninit);
    return TEST_REPORT();
}
