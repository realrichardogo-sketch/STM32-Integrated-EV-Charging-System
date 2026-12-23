/*
 * test_cl.c - host tests for the S2 closed-loop tick (cl_ctrl.c) with the frozen Stage 1
 * converter, PI, ramp, fault and meas modules linked unchanged.
 *
 * Inputs are SIMULATED measurements written by the test. The "driver" answers (MOE set or not)
 * are also simulated. Nothing here exercises hardware, ADC timing, comparator latency or the
 * TIM1 break itself; those need the bench procedure.
 *
 * Coverage:
 *   OFF after init, no output without START                    test_off_after_init
 *   START rules, zero-reference soft start, CCR1 via the driver test_zero_ref_soft_start
 *   ideal-plant soft start to RUN, duty mapping, no-output FAULT test_run_mapping_and_no_output
 *   STOP -> OFF, output off, no restart without START          test_stop
 *   break flag -> FAULT and output off on the same tick         test_break_priority
 *   COMP1 high with MOE lost before BIF is seen                 test_comp_then_break
 *   invalid measurement -> FAULT_MEAS, output off               test_invalid_measurement
 *   CLEAR blocked while BIF set, CLEAR -> OFF, no auto-restart   test_clear_no_restart
 *   failed enable -> output off, internal STOP, command deferred test_failed_enable
 *   uninitialized object / NULL arguments -> output off         test_errors_off
 */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "board.h"
#include "cl_ctrl.h"
#include "config.h"
#include "meas.h"
#include "s22_logic.h"
#include "test_util.h"

static conv_input_t in_(float vout_meas, float vin, float iout)
{
    meas_cal_t cal;
    (void)meas_cal_init(&cal);
    conv_input_t in;
    memset(&in, 0, sizeof in);
    in.meas_status = meas_from_physical(&cal, vout_meas, vin, iout, &in.meas);
    in.hw_comp_active = false;
    in.hw_break_latched = false;
    return in;
}

static const conv_cmd_t k_start = { CONV_CMD_START, 0.0f };
static const conv_cmd_t k_stop = { CONV_CMD_STOP, 0.0f };
static const conv_cmd_t k_clear = { CONV_CMD_CLEAR, 0.0f };
static const conv_cmd_t k_set5 = { CONV_CMD_SET_VREF, 5.0f };

/* One tick as the ISR does it, with a simulated driver: ENABLE -> MOE = moe_ok, UPDATE -> MOE
 * still set unless moe_ok is false. Returns true if the output is on after the tick. */
static bool tick_(cl_ctrl_t *c, const conv_input_t *in, const conv_cmd_t *cmd, bool moe_ok,
                  conv_output_t *out, cl_decision_t *d)
{
    (void)cl_ctrl_step(c, in, cmd, out, d);
    if (d->action == CL_ACT_OFF) {
        return false;
    }
    return !cl_ctrl_output_result(c, d, moe_ok);
}

/* OFF -> SOFT_START with setpoint 5 V at VIN 12 V; MOE confirmed. */
static void start_(cl_ctrl_t *c)
{
    conv_output_t out;
    cl_decision_t d;
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_OK, cl_ctrl_init(c));
    (void)tick_(c, &in, &k_set5, true, &out, &d);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, out.cmd_result);
    TEST_ASSERT(tick_(c, &in, &k_start, true, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, out.cmd_result);
    TEST_ASSERT_INT_EQ(CL_ACT_ENABLE, d.action);
    TEST_ASSERT_INT_EQ(CONV_STATE_SOFT_START, out.state);
}

static void test_off_after_init(void)
{
    cl_ctrl_t c;
    TEST_ASSERT_INT_EQ(CONV_OK, cl_ctrl_init(&c));
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, c.conv.state);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    conv_output_t out;
    cl_decision_t d;
    for (int i = 0; i < 100; ++i) {
        TEST_ASSERT(!tick_(&c, &in, NULL, true, &out, &d));
    }
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    TEST_ASSERT_INT_EQ(P2_CCR_OFF, d.ccr);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, out.state);
    TEST_ASSERT(!out.pwm_enable);
    TEST_ASSERT(!c.pwm_on);
}

static void test_zero_ref_soft_start(void)
{
    cl_ctrl_t c;
    conv_output_t out;
    cl_decision_t d;
    TEST_ASSERT_INT_EQ(CONV_OK, cl_ctrl_init(&c));
    conv_input_t in = in_(0.0f, 12.0f, 0.0f);

    /* START needs a setpoint and VIN 10.5..13.5 V; refusals leave the output off. */
    TEST_ASSERT(!tick_(&c, &in, &k_start, true, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_PARAM, out.cmd_result);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    (void)tick_(&c, &in, &k_set5, true, &out, &d);
    conv_input_t low = in_(0.0f, 10.28f, 0.0f);
    TEST_ASSERT(!tick_(&c, &low, &k_start, true, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_VIN, out.cmd_result);

    /* Accepted START: ramp from 0 V (one 4 mV step on the first tick), enable edge. */
    TEST_ASSERT(tick_(&c, &in, &k_start, true, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, out.cmd_result);
    TEST_ASSERT_INT_EQ(CL_ACT_ENABLE, d.action);
    TEST_ASSERT_FLOAT_NEAR(P2_CFG_RAMP_RATE_V_PER_S * P2_CFG_CONTROL_PERIOD_S, out.vref_v, 1e-6f);
    TEST_ASSERT(out.duty >= 0.0f && out.duty < 0.01f);
    TEST_ASSERT_INT_EQ(s22_duty_to_ccr(out.duty), d.ccr);
    TEST_ASSERT_INT_EQ(P2_CCR_OFF, d.ccr);   /* duty rounds to 0 counts: no pulse yet */

    /* Following ticks: UPDATE only (MOE written once), reference rises 4 mV per tick. */
    float prev = out.vref_v;
    for (int i = 0; i < 20; ++i) {
        TEST_ASSERT(tick_(&c, &in, NULL, true, &out, &d));
        TEST_ASSERT_INT_EQ(CL_ACT_UPDATE, d.action);
        TEST_ASSERT_FLOAT_NEAR(prev + 0.004f, out.vref_v, 1e-5f);
        TEST_ASSERT_INT_EQ(s22_duty_to_ccr(out.duty), d.ccr);
        prev = out.vref_v;
    }
}

static void test_run_mapping_and_no_output(void)
{
    cl_ctrl_t c;
    conv_output_t out;
    cl_decision_t d;
    start_(&c);
    /* Ideal plant: output follows the reference. 5 V at 40 V/s = 1250 ticks. */
    float vout = 0.0f;
    int ticks = 0;
    do {
        const conv_input_t in = in_(vout, 12.0f, 0.0f);
        TEST_ASSERT(tick_(&c, &in, NULL, true, &out, &d));
        vout = out.vref_v;
        ++ticks;
    } while ((out.state == CONV_STATE_SOFT_START) && (ticks < 2000));
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, out.state);
    TEST_ASSERT(ticks >= 1248 && ticks <= 1252);
    TEST_ASSERT(out.duty >= 0.0f && out.duty <= P2_CFG_DUTY_MAX);
    TEST_ASSERT_INT_EQ(s22_duty_to_ccr(out.duty), d.ccr);
    TEST_ASSERT_INT_EQ(CL_ACT_UPDATE, d.action);

    /* Output collapses (bare board: nothing connected): duty saturates at 0.80 = CCR1 340, then
     * the no-output fault (RUN, 100 ms) latches and the output goes off. */
    const conv_input_t dead = in_(0.0f, 12.0f, 0.0f);
    int n = 0;
    bool saw_max = false;
    while ((out.state == CONV_STATE_RUN) && (n < 3000)) {
        (void)tick_(&c, &dead, NULL, true, &out, &d);
        if ((d.action == CL_ACT_UPDATE) && (d.ccr == s22_duty_to_ccr(P2_CFG_DUTY_MAX))) {
            saw_max = true;
        }
        ++n;
    }
    TEST_ASSERT(saw_max);
    TEST_ASSERT_INT_EQ(340, s22_duty_to_ccr(P2_CFG_DUTY_MAX));
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, out.state);
    TEST_ASSERT_INT_EQ(FAULT_NO_OUTPUT, out.fault_primary);
    TEST_ASSERT(n >= 999 && n <= 1001);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    TEST_ASSERT_INT_EQ(P2_CCR_OFF, d.ccr);
}

static void test_stop(void)
{
    cl_ctrl_t c;
    conv_output_t out;
    cl_decision_t d;
    start_(&c);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    for (int i = 0; i < 10; ++i) {
        (void)tick_(&c, &in, NULL, true, &out, &d);
    }
    TEST_ASSERT(!tick_(&c, &in, &k_stop, true, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, out.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, out.state);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    TEST_ASSERT_INT_EQ(P2_CCR_OFF, d.ccr);
    TEST_ASSERT(!c.pwm_on);
    for (int i = 0; i < 1000; ++i) {
        TEST_ASSERT(!tick_(&c, &in, NULL, true, &out, &d));
    }
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, out.state);
    /* A fresh START restarts from 0 V with a new enable edge. */
    TEST_ASSERT(tick_(&c, &in, &k_start, true, &out, &d));
    TEST_ASSERT_INT_EQ(CL_ACT_ENABLE, d.action);
    TEST_ASSERT_FLOAT_NEAR(0.004f, out.vref_v, 1e-6f);
}

static void test_break_priority(void)
{
    cl_ctrl_t c;
    conv_output_t out;
    cl_decision_t d;
    start_(&c);
    conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    for (int i = 0; i < 10; ++i) {
        (void)tick_(&c, &in, NULL, true, &out, &d);
    }
    /* Break flag seen together with a command: the fault wins on the same sample. */
    in.hw_comp_active = true;
    in.hw_break_latched = true;
    TEST_ASSERT(!tick_(&c, &in, &k_set5, false, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, out.state);
    TEST_ASSERT_INT_EQ(FAULT_HW_OC, out.fault_primary);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    TEST_ASSERT_INT_EQ(P2_CCR_OFF, d.ccr);
    /* START and STOP do not leave FAULT. */
    TEST_ASSERT(!tick_(&c, &in, &k_start, true, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_STATE, out.cmd_result);
    TEST_ASSERT(!tick_(&c, &in, &k_stop, true, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_STATE, out.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, out.state);
}

static void test_comp_then_break(void)
{
    cl_ctrl_t c;
    conv_output_t out;
    cl_decision_t d;
    start_(&c);
    conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    (void)tick_(&c, &in, NULL, true, &out, &d);
    /* COMP1 high on this sample, BIF not yet visible, but the hardware already cleared MOE:
     * the tick still asks for UPDATE, the MOE check turns the output off and schedules STOP. */
    in.hw_comp_active = true;
    (void)cl_ctrl_step(&c, &in, NULL, &out, &d);
    TEST_ASSERT_INT_EQ(CL_ACT_UPDATE, d.action);
    TEST_ASSERT(cl_ctrl_output_result(&c, &d, false));
    TEST_ASSERT(!c.pwm_on);
    TEST_ASSERT(c.stop_pending);
    TEST_ASSERT_INT_EQ(1, c.output_losses);
    /* Next sample shows BIF: the pending internal STOP is passed, but the fault is evaluated
     * first, so FAULT wins and the STOP is rejected. */
    in.hw_break_latched = true;
    TEST_ASSERT(!tick_(&c, &in, NULL, true, &out, &d));
    TEST_ASSERT(d.internal_stop);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_STATE, out.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, out.state);
    TEST_ASSERT_INT_EQ(FAULT_HW_OC, out.fault_primary);
    TEST_ASSERT(!c.stop_pending);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
}

static void test_invalid_measurement(void)
{
    cl_ctrl_t c;
    conv_output_t out;
    cl_decision_t d;
    start_(&c);
    conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    (void)tick_(&c, &in, NULL, true, &out, &d);
    in.meas_status = MEAS_ERR_RANGE;      /* e.g. a saturated ADC count (s22_normalize_counts) */
    TEST_ASSERT(!tick_(&c, &in, NULL, true, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, out.state);
    TEST_ASSERT_INT_EQ(FAULT_MEAS, out.fault_primary);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
}

static void test_clear_no_restart(void)
{
    cl_ctrl_t c;
    conv_output_t out;
    cl_decision_t d;
    start_(&c);
    conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    in.hw_break_latched = true;
    in.hw_comp_active = true;
    (void)tick_(&c, &in, NULL, false, &out, &d);
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, out.state);

    /* COMP1 low but BIF still set (the driver clears it only on CLEAR, while COMP1 is low):
     * no restart, and CLEAR is refused while BIF reads 1. */
    in.hw_comp_active = false;
    for (int i = 0; i < 100; ++i) {
        TEST_ASSERT(!tick_(&c, &in, NULL, true, &out, &d));
    }
    TEST_ASSERT(!tick_(&c, &in, &k_clear, true, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_UNSAFE, out.cmd_result);
    TEST_ASSERT((out.clear_blockers & FAULT_CLR_BREAK) != 0u);

    /* BIF cleared by the driver: CLEAR -> OFF, output stays off, no automatic restart. */
    in.hw_break_latched = false;
    TEST_ASSERT(!tick_(&c, &in, &k_clear, true, &out, &d));
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, out.cmd_result);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, out.state);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    for (int i = 0; i < 20000; ++i) {     /* 2 s */
        TEST_ASSERT(!tick_(&c, &in, NULL, true, &out, &d));
    }
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, out.state);
    /* Only a fresh START enables again (setpoint kept, ramp from 0 V). */
    TEST_ASSERT(tick_(&c, &in, &k_start, true, &out, &d));
    TEST_ASSERT_INT_EQ(CL_ACT_ENABLE, d.action);
    TEST_ASSERT_FLOAT_NEAR(0.004f, out.vref_v, 1e-6f);
}

static void test_failed_enable(void)
{
    cl_ctrl_t c;
    conv_output_t out;
    cl_decision_t d;
    TEST_ASSERT_INT_EQ(CONV_OK, cl_ctrl_init(&c));
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    (void)tick_(&c, &in, &k_set5, true, &out, &d);
    /* The driver refuses MOE (or it does not read back): output off, STOP scheduled. */
    TEST_ASSERT(!tick_(&c, &in, &k_start, false, &out, &d));
    TEST_ASSERT_INT_EQ(CL_ACT_ENABLE, d.action);
    TEST_ASSERT(!c.pwm_on);
    TEST_ASSERT(c.stop_pending);
    TEST_ASSERT(!cl_ctrl_takes_cmd(&c));
    /* Next tick: the internal STOP takes the command slot; the mailbox command is not consumed. */
    TEST_ASSERT(!tick_(&c, &in, &k_set5, true, &out, &d));
    TEST_ASSERT(d.internal_stop);
    TEST_ASSERT(!d.mailbox_cmd_used);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, out.state);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    TEST_ASSERT(cl_ctrl_takes_cmd(&c));
    /* The deferred command is consumed on the following tick. */
    (void)tick_(&c, &in, &k_set5, true, &out, &d);
    TEST_ASSERT(d.mailbox_cmd_used);
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, out.cmd_result);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    /* Stays off until a new START. */
    for (int i = 0; i < 100; ++i) {
        TEST_ASSERT(!tick_(&c, &in, NULL, true, &out, &d));
    }
}

static void test_errors_off(void)
{
    cl_ctrl_t c;
    memset(&c, 0, sizeof c);             /* never initialized */
    conv_output_t out;
    cl_decision_t d;
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    TEST_ASSERT_INT_EQ(CONV_ERR_NOT_INIT, cl_ctrl_step(&c, &in, &k_start, &out, &d));
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    TEST_ASSERT(!out.pwm_enable);

    start_(&c);
    TEST_ASSERT_INT_EQ(CONV_ERR_NULL, cl_ctrl_step(&c, &in, NULL, NULL, &d));
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    TEST_ASSERT(!c.pwm_on);
    /* NULL input: the converter latches FAULT_INPUT; output off. */
    TEST_ASSERT_INT_EQ(CONV_ERR_NULL, cl_ctrl_step(&c, NULL, NULL, &out, &d));
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, d.action);
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, out.state);
    TEST_ASSERT_INT_EQ(CONV_ERR_NULL, cl_ctrl_step(&c, &in, NULL, &out, NULL));
    TEST_ASSERT(cl_ctrl_output_result(NULL, &d, true));
}

int main(void)
{
    RUN_TEST(test_off_after_init);
    RUN_TEST(test_zero_ref_soft_start);
    RUN_TEST(test_run_mapping_and_no_output);
    RUN_TEST(test_stop);
    RUN_TEST(test_break_priority);
    RUN_TEST(test_comp_then_break);
    RUN_TEST(test_invalid_measurement);
    RUN_TEST(test_clear_no_restart);
    RUN_TEST(test_failed_enable);
    RUN_TEST(test_errors_off);
    return TEST_REPORT();
}
