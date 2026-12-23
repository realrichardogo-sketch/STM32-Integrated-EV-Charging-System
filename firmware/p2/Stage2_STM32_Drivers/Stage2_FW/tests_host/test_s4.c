/*
 * test_s4.c - host tests for the Stage 4 supervisor (s4_ctrl.c) and interface helpers
 *             (s4_iface.c), linked with the production cl_ctrl.c, s22_logic.c and the frozen
 *             Stage 1 converter / PI / ramp / fault / meas modules, unchanged.
 *
 * Inputs are SIMULATED (measurements written by the test, or the frozen Stage 1 averaged plant
 * buck_model.c). The "driver" (MOE set / refused / lost) is simulated. Nothing here exercises
 * hardware, ADC timing, comparator latency, the TIM1 break or PA8 electrically.
 *
 * Compiled with P2_S4_PROFILE=2 and no other profile define: s4_profile.h then yields the default
 * INTEGRATION configuration (test_integration_default_power_disabled).
 */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "board.h"
#include "buck_model.h"
#include "config.h"
#include "fault.h"
#include "meas.h"
#include "s22_logic.h"
#include "s4_config.h"
#include "s4_ctrl.h"
#include "s4_iface.h"
#include "s4_profile.h"
#include "test_util.h"

#define CAPS_POWER (S4_CAP_ADC_MONITOR | S4_CAP_OPEN_LOOP | S4_CAP_CLOSED_LOOP)
#define CAPS_BENCH (CAPS_POWER | S4_CAP_BENCH_PWM)
#define NO_RESULT  (0xFFFFu)

static s4_config_t cfg_(uint32_t profile, uint32_t caps, uint32_t olmax)
{
    const s4_config_t c = { profile, caps, olmax, S4_OL_RUN_TICKS_DEFAULT,
                            S4_BENCH_RUN_TICKS_DEFAULT };
    return c;
}

static conv_input_t in_hw_(float vout, float vin, float iout, bool comp, bool bif)
{
    meas_cal_t cal;
    (void)meas_cal_init(&cal);
    conv_input_t in;
    memset(&in, 0, sizeof in);
    in.meas_status = meas_from_physical(&cal, vout, vin, iout, &in.meas);
    in.hw_comp_active = comp;
    in.hw_break_latched = bif;
    return in;
}

static conv_input_t in_(float vout, float vin, float iout)
{
    return in_hw_(vout, vin, iout, false, false);
}

/* Raw VIN counts as the ADC would report them at VREF+ = 3.25 V. */
static s4_aux_t aux_(float vin)
{
    float n = vin * P2_HW_VIN_DIVIDER_RATIO / 3.25f * 4095.0f + 0.5f;
    if (n > 4095.0f) {
        n = 4095.0f;
    }
    if (n < 0.0f) {
        n = 0.0f;
    }
    const s4_aux_t a = { (uint16_t)n, 3.25f };
    return a;
}

/* Simulated ISR + driver. hw_allow = false: the driver refuses MOE / MOE is cleared (break). */
typedef struct {
    s4_ctrl_t c;
    s4_out_t  o;
    bool      moe;
    bool      hw_allow;
    uint32_t  enables;
} rig_t;

static void rig_init_(rig_t *r, const s4_config_t *cfg)
{
    memset(r, 0, sizeof *r);
    r->hw_allow = true;
    TEST_ASSERT_INT_EQ(CONV_OK, s4_ctrl_init(&r->c, cfg));
}

static bool tick_(rig_t *r, const conv_input_t *in, const s4_aux_t *aux, const s4_cmd_t *cmd,
                  bool stop)
{
    (void)s4_step(&r->c, in, aux, cmd, stop, &r->o);
    switch (r->o.action) {
    case CL_ACT_ENABLE:
        r->moe = r->hw_allow;
        r->enables = r->enables + 1u;
        break;
    case CL_ACT_UPDATE:
        r->moe = r->moe && r->hw_allow;
        break;
    case CL_ACT_OFF:
    default:
        r->moe = false;
        break;
    }
    if (s4_output_result(&r->c, &r->o, r->moe)) {
        r->moe = false;
    }
    return r->moe;
}

static uint32_t cmd_(rig_t *r, const conv_input_t *in, const s4_aux_t *aux, uint32_t type,
                     uint32_t arg)
{
    const s4_cmd_t k = { type, arg };
    for (int i = 0; i < 3; ++i) {
        (void)tick_(r, in, aux, &k, false);
        if (r->o.cmd_done) {
            return r->o.cmd_result;
        }
    }
    return NO_RESULT;
}

static void run_(rig_t *r, const conv_input_t *in, const s4_aux_t *aux, uint32_t n)
{
    for (uint32_t i = 0u; i < n; ++i) {
        (void)tick_(r, in, aux, NULL, false);
    }
}

/* MODE OPEN_LOOP, SET_DUTY, START at VIN 12 V. */
static void ol_start_(rig_t *r, uint32_t duty)
{
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(r, &in, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(r, &in, &a, S4_CMD_SET_DUTY, duty));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(CL_ACT_ENABLE, r->o.action);
}

/* MODE CLOSED_LOOP, SET_VREF, START at VIN 12 V. */
static void cl_start_(rig_t *r, uint32_t mv)
{
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(r, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(r, &in, &a, S4_CMD_SET_VREF, mv));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(CL_ACT_ENABLE, r->o.action);
    TEST_ASSERT_INT_EQ(CONV_STATE_SOFT_START, r->o.conv.state);
}

/* Frozen Stage 1 averaged plant (Rev B defaults, 10 ohm). */
typedef struct {
    buck_model_t m;
    double       vin;
} plant_t;

static void plant_init_(plant_t *p, double vin)
{
    buck_params_t bp;
    TEST_ASSERT_INT_EQ(BUCK_OK, buck_params_default(&bp));
    TEST_ASSERT_INT_EQ(BUCK_OK, buck_init(&p->m, &bp));
    p->vin = vin;
}

static conv_input_t plant_in_(const plant_t *p)
{
    buck_outputs_t bo;
    (void)buck_outputs(&p->m, &bo);
    const double is = (bo.ishunt_a > 0.0) ? bo.ishunt_a : 0.0;   /* OPAMP output >= 0 V */
    return in_((float)bo.vout_gnd_v, (float)p->vin, (float)is);
}

static float plant_vload_(const plant_t *p)
{
    buck_outputs_t bo;
    (void)buck_outputs(&p->m, &bo);
    return (float)bo.vload_v;
}

/* 100 us of the plant with the PWM state decided on this tick (CCR1 quantization as TIM1). */
static void plant_step_(plant_t *p, bool on, uint32_t ccr)
{
    double d = 0.0;
    if (on && (ccr <= P2_TIM1_ARR)) {
        d = (double)(P2_TIM1_ARR - ccr) / (double)P2_TIM1_ARR;
    }
    for (int i = 0; i < 100; ++i) {
        (void)buck_step(&p->m, p->vin, d, on, 1.0e-6);
    }
}

static bool plant_tick_(rig_t *r, plant_t *p, const s4_cmd_t *cmd)
{
    const conv_input_t in = plant_in_(p);
    const s4_aux_t a = aux_((float)p->vin);
    const bool on = tick_(r, &in, &a, cmd, false);
    plant_step_(p, on, r->o.ccr);
    return on;
}

/* ---- 1. cold boot -------------------------------------------------------------------------- */
static void test_cold_boot_off(void)
{
    rig_t r;
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    rig_init_(&r, &cfg);
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.c.mode_sel);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    for (int i = 0; i < 5000; ++i) {
        TEST_ASSERT(!tick_(&r, &in, &a, NULL, false));
    }
    TEST_ASSERT_INT_EQ(0u, r.enables);
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
    TEST_ASSERT_INT_EQ(S4_RUN_IDLE, r.o.run);
    TEST_ASSERT_INT_EQ(P2_CCR_OFF, r.o.ccr);
    TEST_ASSERT_INT_EQ(0u, r.o.duty_x1e4);
    TEST_ASSERT_INT_EQ(0u, r.o.fault_latched);
}

/* ---- 2. initialization failure blocks START ------------------------------------------------- */
static void test_init_failure_blocks(void)
{
    s4_ctrl_t c;
    s4_out_t o;
    const s4_config_t bad = cfg_(S4_PROFILE_INTEGRATION, CAPS_BENCH, 4500u);  /* bench cap */
    TEST_ASSERT_INT_EQ(CONV_ERR_INIT, s4_ctrl_init(&c, &bad));
    TEST_ASSERT(c.init_marker != S4_CTRL_INIT_MARKER);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    const s4_cmd_t start = { S4_CMD_START, 0u };
    for (int i = 0; i < 100; ++i) {
        TEST_ASSERT(s4_step(&c, &in, &a, &start, false, &o) != CONV_OK);
        TEST_ASSERT_INT_EQ(CL_ACT_OFF, o.action);
        TEST_ASSERT_INT_EQ(P2_CCR_OFF, o.ccr);
        TEST_ASSERT_INT_EQ(S4_RES_NOT_EXECUTED, o.cmd_result);
    }
    /* NULL arguments: output off, never a crash. */
    TEST_ASSERT_INT_EQ(CONV_ERR_NULL, s4_step(NULL, &in, &a, NULL, false, &o));
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, o.action);
    TEST_ASSERT_INT_EQ(CONV_ERR_NULL, s4_step(&c, &in, &a, NULL, false, NULL));
    TEST_ASSERT(s4_output_result(NULL, &o, true));
    TEST_ASSERT_INT_EQ(CONV_ERR_NULL, s4_ctrl_init(NULL, &bad));
    /* Initialized object called without input: FAULT_INPUT latched (frozen converter rule). */
    rig_t r;
    const s4_config_t good = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    rig_init_(&r, &good);
    TEST_ASSERT(s4_step(&r.c, NULL, &a, NULL, false, &r.o) != CONV_OK);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, r.o.action);
    TEST_ASSERT(r.o.fault_latched & FAULT_BIT(FAULT_INPUT));
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, r.o.mode);
}

/* ---- 3. invalid commands ------------------------------------------------------------------- */
static void test_invalid_commands(void)
{
    rig_t r;
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    rig_init_(&r, &cfg);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    TEST_ASSERT_INT_EQ(S4_RES_UNKNOWN, cmd_(&r, &in, &a, S4_CMD_NONE, 0u));
    TEST_ASSERT_INT_EQ(S4_RES_UNKNOWN, cmd_(&r, &in, &a, S4_CMD_COUNT, 0u));
    TEST_ASSERT_INT_EQ(S4_RES_UNKNOWN, cmd_(&r, &in, &a, 0xDEADu, 7u));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_FAULT));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in, &a, S4_CMD_MODE, 99u));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_STATE, cmd_(&r, &in, &a, S4_CMD_CLEAR, 0u));   /* no fault */
    TEST_ASSERT_INT_EQ(0u, r.enables);
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
}

/* ---- 4. invalid mode transitions ----------------------------------------------------------- */
static void test_invalid_mode_transitions(void)
{
    rig_t r;
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    rig_init_(&r, &cfg);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_START, 0u));        /* OFF  */
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 1000u));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_SET_VREF, 5000u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_ADC_MONITOR));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_ADC_MONITOR));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_ADC_MONITOR));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_SET_VREF, 5000u));  /* OL */
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OFF)); /* = stop */
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 1000u)); /* CL  */
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_BENCH_PWM));
    /* While running: no mode change except OFF. */
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_STOP, 0u));
    ol_start_(&r, 1000u);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_ADC_MONITOR));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_STATE, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT(r.moe);
    /* Capability not built in. */
    rig_t q;
    const s4_config_t mon = cfg_(S4_PROFILE_INTEGRATION, S4_CAP_ADC_MONITOR, 4500u);
    rig_init_(&q, &mon);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_CAPABILITY, cmd_(&q, &in, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_CAPABILITY, cmd_(&q, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_CAPABILITY, cmd_(&q, &in, &a, S4_CMD_MODE, S4_MODE_BENCH_PWM));
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, q.o.mode);
}

/* ---- 5. START without prerequisites -------------------------------------------------------- */
static void test_start_prerequisites(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &cfg);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in, &a, S4_CMD_START, 0u));   /* no duty */
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OFF));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in, &a, S4_CMD_START, 0u));   /* no target */
    /* COMP1 high (present HW_OC, not latched): START refused with the present mask. */
    const conv_input_t comp = in_hw_(0.0f, 12.0f, 0.0f, true, false);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &comp, &a, S4_CMD_SET_VREF, 5000u));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_FAULT, cmd_(&r, &comp, &a, S4_CMD_START, 0u));
    TEST_ASSERT(r.o.cmd_detail & FAULT_BIT(FAULT_HW_OC));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OFF));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &comp, &a, S4_CMD_SET_DUTY, 500u));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_FAULT, cmd_(&r, &comp, &a, S4_CMD_START, 0u));
    /* Output current present (> 1.0 A on this sample, OC not yet latched). */
    const conv_input_t oc = in_(0.0f, 12.0f, 1.2f);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_FAULT, cmd_(&r, &oc, &a, S4_CMD_START, 0u));
    TEST_ASSERT(r.o.cmd_detail & FAULT_BIT(FAULT_OUT_OC));
    TEST_ASSERT_INT_EQ(0u, r.enables);
}

/* ---- 6. STOP precedence -------------------------------------------------------------------- */
static void test_stop_precedence(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &cfg);
    ol_start_(&r, 2000u);
    run_(&r, &in, &a, 50u);
    TEST_ASSERT(r.moe);
    const s4_cmd_t setd = { S4_CMD_SET_DUTY, 4000u };
    TEST_ASSERT(!tick_(&r, &in, &a, &setd, true));          /* stop + command, same tick */
    TEST_ASSERT(r.o.stop_done);
    TEST_ASSERT(r.o.cmd_done);
    TEST_ASSERT_INT_EQ(S4_RES_PREEMPTED, r.o.cmd_result);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, r.o.action);
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
    TEST_ASSERT_INT_EQ(S4_STOP_CMD, r.o.stop_reason);
    TEST_ASSERT_INT_EQ(1u, r.c.preempted);
    /* STOP and START on the same tick: no restart then or later. */
    const uint32_t en = r.enables;
    const s4_cmd_t start = { S4_CMD_START, 0u };
    TEST_ASSERT(!tick_(&r, &in, &a, &start, true));
    TEST_ASSERT_INT_EQ(S4_RES_PREEMPTED, r.o.cmd_result);
    run_(&r, &in, &a, 1000u);
    TEST_ASSERT_INT_EQ(en, r.enables);
    /* Closed loop: STOP from SOFT_START -> OFF, converter OFF, no restart. */
    cl_start_(&r, 5000u);
    run_(&r, &in, &a, 100u);
    TEST_ASSERT(r.moe);
    TEST_ASSERT(!tick_(&r, &in, &a, &start, true));
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, r.o.conv.state);
    TEST_ASSERT_INT_EQ(S4_STOP_CMD, r.o.stop_reason);
    const uint32_t en2 = r.enables;
    run_(&r, &in, &a, 1000u);
    TEST_ASSERT_INT_EQ(en2, r.enables);
    /* STOP as a mailbox command when idle: accepted, no effect. */
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_STOP, 0u));
}

/* ---- 7/8/9. CLEAR never enables, latched fault blocks START, new START needed ---------------- */
static void test_clear_and_restart_rules(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const conv_input_t ov = in_(9.2f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &cfg);
    cl_start_(&r, 5000u);
    run_(&r, &in, &a, 20u);
    TEST_ASSERT(r.moe);
    run_(&r, &ov, &a, 2u);                                  /* OUT_OV: 2 samples */
    TEST_ASSERT(!r.moe);
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, r.o.mode);
    TEST_ASSERT_INT_EQ(FAULT_OUT_OV, r.o.fault_primary);
    TEST_ASSERT_INT_EQ(S4_STOP_FAULT, r.o.stop_reason);
    /* Latched: START / MODE refused. */
    TEST_ASSERT_INT_EQ(S4_RES_REJ_FAULT, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT(r.o.cmd_detail & FAULT_BIT(FAULT_OUT_OV));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_FAULT, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
    /* CLEAR while the condition is present: blocked, detail = blockers. */
    TEST_ASSERT_INT_EQ(S4_RES_REJ_UNSAFE, cmd_(&r, &ov, &a, S4_CMD_CLEAR, 0u));
    TEST_ASSERT(r.o.cmd_detail & FAULT_CLR_CONDITION);
    /* CLEAR after the condition is gone: OFF, never on. */
    const uint32_t en = r.enables;
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_CLEAR, 0u));
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, r.o.conv.state);
    run_(&r, &in, &a, 2000u);
    TEST_ASSERT_INT_EQ(en, r.enables);
    TEST_ASSERT(!r.moe);
    /* A new START is required, and it needs MODE and the target again. */
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_SET_VREF, 2000u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT(r.moe);
}

/* ---- 10/11. duty validation and CCR boundaries -------------------------------------------- */
static void test_duty_validation_and_ccr(void)
{
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    const s4_config_t cfg = cfg_(S4_PROFILE_INTEGRATION, CAPS_POWER, 4500u);
    rig_init_(&r, &cfg);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 0u));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 99u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 100u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 4500u));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 4501u));
    TEST_ASSERT_INT_EQ(4500u, r.o.cmd_detail);              /* detail = ceiling of this image */
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 0xFFFFFFFFu));
    /* 8 V release: ceiling may be raised up to 0.80, never above. */
    s4_config_t hi = cfg_(S4_PROFILE_INTEGRATION, CAPS_POWER | S4_CAP_VSET_8V, 7000u);
    TEST_ASSERT(s4_config_valid(&hi));
    hi.ol_duty_max_x1e4 = 8001u;
    TEST_ASSERT(!s4_config_valid(&hi));
    s4_config_t no8 = cfg_(S4_PROFILE_INTEGRATION, CAPS_POWER, 4501u);
    TEST_ASSERT(!s4_config_valid(&no8));
    no8.ol_duty_max_x1e4 = 99u;
    TEST_ASSERT(!s4_config_valid(&no8));
    /* Duty -> CCR1 through the production helper (PWM mode 2, CCR1 = ARR - round(ARR x D)). */
    TEST_ASSERT_INT_EQ(P2_CCR_OFF, s22_duty_to_ccr(0.0f));
    TEST_ASSERT_INT_EQ(P2_CCR_OFF, s22_duty_to_ccr(0.0002f));   /* 0.34 counts -> no pulse */
    TEST_ASSERT_INT_EQ(1699u, s22_duty_to_ccr(0.0003f));        /* 0.51 counts -> 1 count  */
    TEST_ASSERT_INT_EQ(935u, s22_duty_to_ccr(0.45f));
    TEST_ASSERT_INT_EQ(340u, s22_duty_to_ccr(0.80f));
    TEST_ASSERT_INT_EQ(340u, s22_duty_to_ccr(0.95f));           /* limited to 0.80          */
    TEST_ASSERT_INT_EQ(P2_CCR_OFF, s22_duty_to_ccr(NAN));
    /* Open-loop decisions: CCR1 never below the 0.45 ceiling's 935 and never jumps. */
    rig_t q;
    rig_init_(&q, &cfg);
    ol_start_(&q, 4500u);
    uint32_t prev = P2_CCR_OFF;
    uint32_t min_ccr = P2_CCR_OFF;
    for (int i = 0; i < 3000; ++i) {
        (void)tick_(&q, &in, &a, NULL, false);
        TEST_ASSERT(q.o.ccr >= 935u);
        if (prev <= P2_TIM1_ARR) {
            TEST_ASSERT(prev >= q.o.ccr);
            TEST_ASSERT((prev - q.o.ccr) <= 1u);              /* <= 1 count per tick */
        }
        prev = q.o.ccr;
        if (q.o.ccr < min_ccr) {
            min_ccr = q.o.ccr;
        }
    }
    TEST_ASSERT_INT_EQ(935u, min_ccr);
    TEST_ASSERT_INT_EQ(4500u, q.o.duty_x1e4);
    TEST_ASSERT_INT_EQ(S4_RUN_STEADY, q.o.run);
}

/* ---- 12. voltage targets -------------------------------------------------------------------- */
static void test_vset_validation(void)
{
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    const s4_config_t cfg = cfg_(S4_PROFILE_INTEGRATION, CAPS_POWER, 4500u);
    rig_init_(&r, &cfg);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
    const uint32_t bad[] = { 0u, 1999u, 2001u, 3300u, 4999u, 5001u, 7999u, 8001u, 9000u,
                             0xFFFFFFFFu };
    for (size_t i = 0u; i < sizeof bad / sizeof bad[0]; ++i) {
        TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in, &a, S4_CMD_SET_VREF, bad[i]));
    }
    TEST_ASSERT_INT_EQ(S4_RES_REJ_CAPABILITY, cmd_(&r, &in, &a, S4_CMD_SET_VREF, 8000u));
    TEST_ASSERT_INT_EQ(0u, r.o.vset_req_mv);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_SET_VREF, 2000u));
    TEST_ASSERT_INT_EQ(2000u, r.o.vset_req_mv);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_SET_VREF, 5000u));
    TEST_ASSERT_INT_EQ(5000u, r.o.vset_req_mv);
    rig_t q;
    const s4_config_t c8 = cfg_(S4_PROFILE_INTEGRATION, CAPS_POWER | S4_CAP_VSET_8V, 4500u);
    rig_init_(&q, &c8);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&q, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&q, &in, &a, S4_CMD_SET_VREF, 8000u));
}

/* ---- 13/14. VIN limits at START (10.5 V and 13.5 V kept) ------------------------------------- */
static void test_vin_start_limits(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const s4_aux_t a = aux_(12.0f);
    const float rej[] = { 10.28f, 10.49f, 13.51f, 14.0f };
    const float ok[] = { 10.5f, 13.5f };
    for (size_t i = 0u; i < 4u; ++i) {
        const conv_input_t in = in_(0.0f, rej[i], 0.0f);
        rig_t r;
        rig_init_(&r, &cfg);
        TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
        TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 1000u));
        TEST_ASSERT_INT_EQ(S4_RES_REJ_VIN, cmd_(&r, &in, &a, S4_CMD_START, 0u));
        TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OFF));
        TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
        TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_SET_VREF, 2000u));
        TEST_ASSERT_INT_EQ(S4_RES_REJ_VIN, cmd_(&r, &in, &a, S4_CMD_START, 0u));
        TEST_ASSERT_INT_EQ(0u, r.enables);
    }
    for (size_t i = 0u; i < 2u; ++i) {
        const conv_input_t in = in_(0.0f, ok[i], 0.0f);
        rig_t r;
        rig_init_(&r, &cfg);
        TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
        TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 1000u));
        TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    }
    /* The thresholds used are the frozen Stage 1 values. */
    TEST_ASSERT_FLOAT_NEAR(10.5f, P2_CFG_VIN_START_MIN_V, 0.0f);
    TEST_ASSERT_FLOAT_NEAR(13.5f, P2_CFG_VIN_START_MAX_V, 0.0f);
}

/* ---- 15/16. OVP / OCP latch (open loop and closed loop) -------------------------------------- */
static void test_ovp_ocp_latch(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    /* OVP in open loop: 9.1 V for 1 sample: not yet; 2nd sample: latched. */
    rig_t r;
    rig_init_(&r, &cfg);
    ol_start_(&r, 1000u);
    run_(&r, &in, &a, 10u);
    const conv_input_t ov = in_(9.1f, 12.0f, 0.0f);
    TEST_ASSERT(tick_(&r, &ov, &a, NULL, false));
    TEST_ASSERT(!tick_(&r, &ov, &a, NULL, false));
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, r.o.mode);
    TEST_ASSERT_INT_EQ(FAULT_OUT_OV, r.o.fault_primary);
    TEST_ASSERT_INT_EQ(S4_STOP_FAULT, r.o.stop_reason);
    run_(&r, &in, &a, 500u);
    TEST_ASSERT(!r.moe);
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, r.o.mode);             /* latched until CLEAR */
    /* OCP in closed loop: 1.05 A for 3 samples. */
    rig_t q;
    rig_init_(&q, &cfg);
    cl_start_(&q, 2000u);
    const conv_input_t oc = in_(1.0f, 12.0f, 1.05f);
    TEST_ASSERT(tick_(&q, &oc, &a, NULL, false));
    TEST_ASSERT(tick_(&q, &oc, &a, NULL, false));
    TEST_ASSERT(!tick_(&q, &oc, &a, NULL, false));
    TEST_ASSERT_INT_EQ(FAULT_OUT_OC, q.o.fault_primary);
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, q.o.mode);
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, q.o.conv.state);
    /* OCP in open loop (converter instance, always armed). */
    rig_t p;
    rig_init_(&p, &cfg);
    ol_start_(&p, 1000u);
    (void)tick_(&p, &oc, &a, NULL, false);
    (void)tick_(&p, &oc, &a, NULL, false);
    TEST_ASSERT(!tick_(&p, &oc, &a, NULL, false));
    TEST_ASSERT_INT_EQ(FAULT_OUT_OC, p.o.fault_primary);
}

/* Open-loop specific protections (olf): tracking OV vs the ideal output, VIN UV while running;
 * CLEAR of an olf-only fault. */
static void test_open_loop_protections(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &cfg);
    ol_start_(&r, 100u);                                    /* ideal 0.12 V at 12 V */
    run_(&r, &in, &a, 60u);
    TEST_ASSERT_INT_EQ(S4_RUN_STEADY, r.o.run);
    const conv_input_t hi = in_(1.5f, 12.0f, 0.0f);         /* > 0.12 + 1.0 V */
    for (int i = 0; i < 19; ++i) {
        TEST_ASSERT(tick_(&r, &hi, &a, NULL, false));
    }
    TEST_ASSERT(!tick_(&r, &hi, &a, NULL, false));          /* 20th sample: 2 ms */
    TEST_ASSERT_INT_EQ(FAULT_TRACK_OV, r.o.fault_primary);
    TEST_ASSERT_INT_EQ(CONV_STATE_OFF, r.o.conv.state);     /* converter itself not faulted */
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, r.o.mode);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_FAULT, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_CLEAR, 0u));
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
    TEST_ASSERT_INT_EQ(0u, r.o.fault_latched);
    /* VIN UV while running: latches after 100 samples (10 ms); CLEAR blocked while present. */
    ol_start_(&r, 1000u);
    const conv_input_t uv = in_(0.0f, 9.9f, 0.0f);
    const s4_aux_t auv = aux_(9.9f);
    for (int i = 0; i < 99; ++i) {
        TEST_ASSERT(tick_(&r, &uv, &auv, NULL, false));
    }
    TEST_ASSERT(!tick_(&r, &uv, &auv, NULL, false));
    TEST_ASSERT_INT_EQ(FAULT_VIN_UV, r.o.fault_primary);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_UNSAFE, cmd_(&r, &uv, &auv, S4_CMD_CLEAR, 0u));
    TEST_ASSERT(r.o.cmd_detail & FAULT_CLR_CONDITION);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_CLEAR, 0u));
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
    /* No-output is not armed in open loop: a very low output at low duty does not fault. */
    ol_start_(&r, 300u);
    run_(&r, &in, &a, 30000u);                              /* 3 s at 0 V output */
    TEST_ASSERT_INT_EQ(0u, r.o.fault_latched);
    TEST_ASSERT(r.moe);
}

/* ---- 17. simulated hardware break prevents restart ------------------------------------------ */
static void test_break_prevents_restart(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const conv_input_t brk = in_hw_(0.0f, 12.0f, 0.0f, true, true);
    const conv_input_t bif = in_hw_(0.0f, 12.0f, 0.0f, false, true);
    const s4_aux_t a = aux_(12.0f);
    /* Closed loop: MOE cleared by hardware, then BIF seen. */
    rig_t r;
    rig_init_(&r, &cfg);
    cl_start_(&r, 5000u);
    run_(&r, &in, &a, 50u);
    r.hw_allow = false;                                     /* break cleared MOE */
    TEST_ASSERT(!tick_(&r, &in, &a, NULL, false));
    TEST_ASSERT(!tick_(&r, &brk, &a, NULL, false));
    TEST_ASSERT_INT_EQ(FAULT_HW_OC, r.o.fault_primary);
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, r.o.mode);
    r.hw_allow = true;
    TEST_ASSERT_INT_EQ(S4_RES_REJ_FAULT, cmd_(&r, &bif, &a, S4_CMD_START, 0u));
    const s4_cmd_t clr = { S4_CMD_CLEAR, 0u };
    TEST_ASSERT(s4_clear_reaches_converter(&r.c, &clr, false));   /* ISR may clear BIF (M5) */
    TEST_ASSERT(!s4_clear_reaches_converter(&r.c, &clr, true));   /* not with a stop        */
    TEST_ASSERT_INT_EQ(S4_RES_REJ_UNSAFE, cmd_(&r, &brk, &a, S4_CMD_CLEAR, 0u));
    TEST_ASSERT(r.o.cmd_detail & (FAULT_CLR_BREAK | FAULT_CLR_COMP));
    const uint32_t en = r.enables;
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_CLEAR, 0u));
    run_(&r, &in, &a, 2000u);
    TEST_ASSERT_INT_EQ(en, r.enables);
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
    /* Open loop: MOE refused on ENABLE -> output lost, run ended, mode OFF. */
    rig_t q;
    rig_init_(&q, &cfg);
    q.hw_allow = false;
    const conv_input_t in12 = in_(0.0f, 12.0f, 0.0f);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&q, &in12, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&q, &in12, &a, S4_CMD_SET_DUTY, 1000u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&q, &in12, &a, S4_CMD_START, 0u));
    TEST_ASSERT(!q.moe);
    TEST_ASSERT_INT_EQ(S4_STOP_OUTPUT_LOST, q.o.stop_reason);
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, q.o.mode);
    TEST_ASSERT_INT_EQ(1u, q.c.output_losses);
    q.hw_allow = true;
    run_(&q, &in12, &a, 1000u);
    TEST_ASSERT_INT_EQ(1u, q.enables);
    /* Open loop running, MOE lost (break) -> off; BIF next sample -> FAULT. */
    ol_start_(&q, 1000u);
    run_(&q, &in12, &a, 10u);
    q.hw_allow = false;
    TEST_ASSERT(!tick_(&q, &in12, &a, NULL, false));
    TEST_ASSERT(!tick_(&q, &brk, &a, NULL, false));
    TEST_ASSERT_INT_EQ(FAULT_HW_OC, q.o.fault_primary);
}

/* ---- 18. invalid ADC data ------------------------------------------------------------------- */
static void test_adc_invalid(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const s4_aux_t a = aux_(12.0f);
    meas_cal_t cal;
    (void)meas_cal_init(&cal);
    /* Saturated VOUT channel: s22_normalize_counts -> 4096 -> MEAS_ERR_RANGE (fail-safe). */
    const adc_raw_t sat = { s22_normalize_counts(4095u, 3.25f), s22_normalize_counts(2900u, 3.25f),
                            s22_normalize_counts(10u, 3.25f) };
    TEST_ASSERT_INT_EQ(4096u, sat.vout);
    conv_input_t bad;
    memset(&bad, 0, sizeof bad);
    bad.meas_status = meas_from_adc(&cal, &sat, &bad.meas);
    TEST_ASSERT_INT_EQ(MEAS_ERR_RANGE, bad.meas_status);
    rig_t r;
    rig_init_(&r, &cfg);
    ol_start_(&r, 1000u);
    TEST_ASSERT(!tick_(&r, &bad, &a, NULL, false));
    TEST_ASSERT_INT_EQ(FAULT_MEAS, r.o.fault_primary);
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, r.o.mode);
    /* Invalid in OFF: FAULT, START impossible; CLEAR blocked while invalid. */
    rig_t q;
    rig_init_(&q, &cfg);
    (void)tick_(&q, &bad, &a, NULL, false);
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, q.o.mode);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_FAULT, cmd_(&q, &bad, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_UNSAFE, cmd_(&q, &bad, &a, S4_CMD_CLEAR, 0u));
    TEST_ASSERT(q.o.cmd_detail & FAULT_CLR_MEAS);
    TEST_ASSERT_INT_EQ(0u, q.enables);
    /* Non-finite measurement (NaN) is treated the same way. */
    conv_input_t nan_in = in_(0.0f, 12.0f, 0.0f);
    nan_in.meas.vout_load_v = NAN;
    rig_t p;
    rig_init_(&p, &cfg);
    cl_start_(&p, 2000u);
    TEST_ASSERT(!tick_(&p, &nan_in, &a, NULL, false));
    TEST_ASSERT_INT_EQ(FAULT_MEAS, p.o.fault_primary);
}

/* ---- 19. stale commands --------------------------------------------------------------------- */
static void test_stale_commands(void)
{
    /* Debugger mailbox: one execution per sequence step. */
    TEST_ASSERT_INT_EQ(S4_MBOX_IDLE, s4_mbox_state(0u, 0u));
    TEST_ASSERT_INT_EQ(S4_MBOX_NEW, s4_mbox_state(1u, 0u));
    TEST_ASSERT_INT_EQ(S4_MBOX_IDLE, s4_mbox_state(1u, 1u));         /* no re-execution   */
    TEST_ASSERT_INT_EQ(S4_MBOX_SEQ_ERROR, s4_mbox_state(3u, 1u));
    TEST_ASSERT_INT_EQ(S4_MBOX_SEQ_ERROR, s4_mbox_state(0u, 1u));
    TEST_ASSERT_INT_EQ(S4_MBOX_NEW, s4_mbox_state(0u, 0xFFFFFFFFu));  /* wrap-around      */
    /* ISR request age rule (S2-2, reused): 5 ms or older is stale. */
    const uint32_t lim = 5u * (P2_SYSCLK_HZ / 1000u);
    TEST_ASSERT(s22_cmd_fresh(0u, lim));
    TEST_ASSERT(s22_cmd_fresh(lim - 1u, lim));
    TEST_ASSERT(!s22_cmd_fresh(lim, lim));
    /* Supervisor: after a run ends nothing restarts by itself, and a START replayed later is
     * refused because the mode returned to OFF. */
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    s4_config_t shortcfg = cfg;
    shortcfg.ol_max_run_ticks = 100u;
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &shortcfg);
    ol_start_(&r, 1000u);
    run_(&r, &in, &a, 200u);
    TEST_ASSERT(!r.moe);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(1u, r.enables);
}

/* ---- 20. bench-only capabilities isolated --------------------------------------------------- */
static void test_bench_isolated(void)
{
    s4_config_t bad = cfg_(S4_PROFILE_INTEGRATION, CAPS_POWER | S4_CAP_BENCH_PWM, 4500u);
    TEST_ASSERT(!s4_config_valid(&bad));
    bad.caps = S4_CAP_ADC_MONITOR | S4_CAP_BENCH_PWM;
    TEST_ASSERT(!s4_config_valid(&bad));
    s4_config_t badp = cfg_(3u, S4_CAP_ADC_MONITOR, 4500u);
    TEST_ASSERT(!s4_config_valid(&badp));
    badp = cfg_(S4_PROFILE_BENCH, S4_CAP_OPEN_LOOP, 4500u);          /* monitoring always built */
    TEST_ASSERT(!s4_config_valid(&badp));
    badp = cfg_(S4_PROFILE_BENCH, S4_CAP_ADC_MONITOR | S4_CAP_VSET_8V, 4500u);
    TEST_ASSERT(!s4_config_valid(&badp));
    badp = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    badp.ol_max_run_ticks = 0u;
    TEST_ASSERT(!s4_config_valid(&badp));
    badp.ol_max_run_ticks = S4_RUN_TICKS_LIMIT + 1u;
    TEST_ASSERT(!s4_config_valid(&badp));
    TEST_ASSERT(!s4_config_valid(NULL));

    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const conv_input_t in0 = in_(0.0f, 0.0f, 0.0f);         /* bare board: PA1 = 0 V */
    const s4_aux_t a0 = aux_(0.0f);
    const s4_aux_t a12 = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &cfg);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in0, &a0, S4_CMD_MODE, S4_MODE_BENCH_PWM));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in0, &a0, S4_CMD_SET_DUTY, 2000u));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_PARAM, cmd_(&r, &in0, &a0, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in0, &a0, S4_CMD_SET_DUTY, 5000u));
    /* Entry refused while the VIN channel reads >= 1 V (a powered board may be connected). */
    TEST_ASSERT_INT_EQ(S4_RES_REJ_INTERLOCK, cmd_(&r, &in0, &a12, S4_CMD_START, 0u));
    TEST_ASSERT(r.o.cmd_detail & S22_TEST_REF_VIN);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in0, &a0, S4_CMD_START, 0u));
    TEST_ASSERT(r.moe);
    TEST_ASSERT_INT_EQ(S22_TEST_CCR_D50, r.o.ccr);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_STATE, cmd_(&r, &in0, &a0, S4_CMD_SET_DUTY, 1000u));
    run_(&r, &in0, &a0, 100u);
    TEST_ASSERT(r.moe);
    TEST_ASSERT_INT_EQ(0u, r.o.fault_latched);              /* VIN UV is not latched here */
    /* VIN appears: the bench PWM is left on the same tick. */
    TEST_ASSERT(!tick_(&r, &in0, &a12, NULL, false));
    TEST_ASSERT_INT_EQ(S4_STOP_VIN_INTERLOCK, r.o.stop_reason);
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
    TEST_ASSERT_INT_EQ(1u, r.c.vin_interlock_exits);
    /* D10 / D80 compare values equal S2-1 board.h. */
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in0, &a0, S4_CMD_MODE, S4_MODE_BENCH_PWM));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in0, &a0, S4_CMD_SET_DUTY, 1000u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in0, &a0, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(P2_CCR_D10, r.o.ccr);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in0, &a0, S4_CMD_STOP, 0u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in0, &a0, S4_CMD_MODE, S4_MODE_BENCH_PWM));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in0, &a0, S4_CMD_SET_DUTY, 8000u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in0, &a0, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(P2_CCR_D80, r.o.ccr);
    /* Bench PWM obeys the software faults (OUT_OC on the simulated current input). */
    const conv_input_t oc = in_(0.0f, 0.0f, 1.2f);
    run_(&r, &oc, &a0, 3u);
    TEST_ASSERT(!r.moe);
    TEST_ASSERT_INT_EQ(FAULT_OUT_OC, r.o.fault_primary);
    /* Bench run-time limit. */
    s4_config_t sc = cfg;
    sc.bench_max_run_ticks = 50u;
    rig_t q;
    rig_init_(&q, &sc);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&q, &in0, &a0, S4_CMD_MODE, S4_MODE_BENCH_PWM));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&q, &in0, &a0, S4_CMD_SET_DUTY, 5000u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&q, &in0, &a0, S4_CMD_START, 0u));
    run_(&q, &in0, &a0, 60u);
    TEST_ASSERT(!q.moe);
    TEST_ASSERT_INT_EQ(S4_STOP_TIMEOUT, q.o.stop_reason);
    TEST_ASSERT_INT_EQ(1u, q.c.bench_timeouts);
}

/* ---- 21. default integration build is power-disabled ---------------------------------------- */
static void test_integration_default_power_disabled(void)
{
    const s4_config_t k = S4_BUILD_CONFIG_INIT;   /* P2_S4_PROFILE=2, no other define */
    TEST_ASSERT_INT_EQ(S4_PROFILE_INTEGRATION, k.profile);
    TEST_ASSERT_INT_EQ(S4_CAP_ADC_MONITOR, k.caps);
    TEST_ASSERT_INT_EQ(4500u, k.ol_duty_max_x1e4);
    TEST_ASSERT(s4_config_valid(&k));
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &k);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_CAPABILITY, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_OPEN_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_CAPABILITY, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_CAPABILITY, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_BENCH_PWM));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_ADC_MONITOR));
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_START, 0u));
    run_(&r, &in, &a, 1000u);
    TEST_ASSERT_INT_EQ(0u, r.enables);
    TEST_ASSERT(strstr(P2_S4_PROFILE_NAME, "INTEGRATION") != NULL);
    TEST_ASSERT_INT_EQ(0, P2_S4_ENABLE_BENCH_PWM);
}

/* ---- 22. open-loop timeout ------------------------------------------------------------------ */
static void test_ol_timeout(void)
{
    s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    cfg.ol_max_run_ticks = 500u;
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &cfg);
    ol_start_(&r, 1000u);                                   /* START tick = run tick 1 */
    for (uint32_t i = 2u; i <= 500u; ++i) {
        TEST_ASSERT(tick_(&r, &in, &a, NULL, false));
    }
    TEST_ASSERT_INT_EQ(500u, r.o.run_ticks);
    TEST_ASSERT(!tick_(&r, &in, &a, NULL, false));          /* tick 501: limit exceeded */
    TEST_ASSERT_INT_EQ(S4_STOP_TIMEOUT, r.o.stop_reason);
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
    TEST_ASSERT_INT_EQ(1u, r.c.ol_timeouts);
    run_(&r, &in, &a, 1000u);
    TEST_ASSERT_INT_EQ(1u, r.enables);
    /* Default limit: 60 s. */
    TEST_ASSERT_INT_EQ(600000u, S4_OL_RUN_TICKS_DEFAULT);
}

/* ---- 23. soft start / slew -------------------------------------------------------------------- */
static void test_soft_start(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    /* Open loop: duty from 0 in steps of 2 x 1e-4 per tick, both directions. */
    rig_t r;
    rig_init_(&r, &cfg);
    ol_start_(&r, 4000u);
    TEST_ASSERT_INT_EQ(2u, r.o.duty_x1e4);                  /* first tick: 0.02 % */
    uint32_t prev = r.o.duty_x1e4;
    for (int i = 0; i < 1999; ++i) {
        (void)tick_(&r, &in, &a, NULL, false);
        TEST_ASSERT_INT_EQ(prev + 2u, r.o.duty_x1e4);
        prev = r.o.duty_x1e4;
    }
    TEST_ASSERT_INT_EQ(4000u, r.o.duty_x1e4);
    TEST_ASSERT_INT_EQ(S4_RUN_STEADY, r.o.run);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 1000u));
    TEST_ASSERT_INT_EQ(3998u, r.o.duty_x1e4);
    TEST_ASSERT_INT_EQ(S4_RUN_RAMP, r.o.run);
    run_(&r, &in, &a, 1499u);
    TEST_ASSERT_INT_EQ(1000u, r.o.duty_x1e4);
    /* Closed loop: reference from 0 V at 4 mV per tick (40 V/s), PI integrator from 0. */
    rig_t q;
    rig_init_(&q, &cfg);
    cl_start_(&q, 2000u);
    TEST_ASSERT_FLOAT_NEAR(0.004f, q.o.vref_v, 1.0e-6f);
    for (int i = 1; i < 500; ++i) {
        const conv_input_t ramp_in = in_(q.o.vref_v, 12.0f, 0.0f);   /* ideal tracking */
        (void)tick_(&q, &ramp_in, &a, NULL, false);
    }
    TEST_ASSERT_FLOAT_NEAR(2.0f, q.o.vref_v, 1.0e-5f);
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, q.o.conv.state);
    TEST_ASSERT_INT_EQ(S4_RUN_STEADY, q.o.run);
}

/* ---- 24. closed-loop target transitions on the frozen Stage 1 plant ------------------------- */
static void test_cl_target_transitions(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_INTEGRATION, CAPS_POWER, 4500u);
    rig_t r;
    rig_init_(&r, &cfg);
    plant_t p;
    plant_init_(&p, 12.0);
    const s4_cmd_t mode = { S4_CMD_MODE, S4_MODE_CLOSED_LOOP };
    const s4_cmd_t set5 = { S4_CMD_SET_VREF, 5000u };
    const s4_cmd_t set2 = { S4_CMD_SET_VREF, 2000u };
    const s4_cmd_t start = { S4_CMD_START, 0u };
    (void)plant_tick_(&r, &p, &mode);
    (void)plant_tick_(&r, &p, &set5);
    (void)plant_tick_(&r, &p, &start);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, r.o.cmd_result);
    float vref_prev = r.o.vref_v;
    float max_step = 0.0f;
    for (int i = 0; i < 4000; ++i) {                        /* 125 ms ramp + settling */
        (void)plant_tick_(&r, &p, NULL);
        const float st = fabsf(r.o.vref_v - vref_prev);
        max_step = (st > max_step) ? st : max_step;
        vref_prev = r.o.vref_v;
    }
    TEST_ASSERT_INT_EQ(CONV_STATE_RUN, r.o.conv.state);
    TEST_ASSERT_INT_EQ(0u, r.o.fault_latched);
    TEST_ASSERT_FLOAT_NEAR(5.0f, plant_vload_(&p), 0.1f);   /* +-2 % */
    /* 5 V -> 2 V while running: slew-limited (D5), regulated, no fault. */
    (void)plant_tick_(&r, &p, &set2);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, r.o.cmd_result);
    max_step = fmaxf(max_step, fabsf(r.o.vref_v - vref_prev));
    vref_prev = r.o.vref_v;
    for (int i = 0; i < 6000; ++i) {
        (void)plant_tick_(&r, &p, NULL);
        const float st = fabsf(r.o.vref_v - vref_prev);
        max_step = (st > max_step) ? st : max_step;
        vref_prev = r.o.vref_v;
    }
    TEST_ASSERT_INT_EQ(0u, r.o.fault_latched);
    TEST_ASSERT_FLOAT_NEAR(2.0f, plant_vload_(&p), 0.04f);
    /* 2 V -> 5 V. */
    (void)plant_tick_(&r, &p, &set5);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, r.o.cmd_result);
    max_step = fmaxf(max_step, fabsf(r.o.vref_v - vref_prev));
    vref_prev = r.o.vref_v;
    for (int i = 0; i < 6000; ++i) {
        (void)plant_tick_(&r, &p, NULL);
        const float st = fabsf(r.o.vref_v - vref_prev);
        max_step = (st > max_step) ? st : max_step;
        vref_prev = r.o.vref_v;
    }
    TEST_ASSERT_INT_EQ(0u, r.o.fault_latched);
    TEST_ASSERT_FLOAT_NEAR(5.0f, plant_vload_(&p), 0.1f);
    TEST_ASSERT(max_step <= 0.004f + 1.0e-5f);              /* 40 V/s at 10 kHz */
    TEST_ASSERT(r.o.duty_x1e4 <= S4_DUTY_LIMIT_X1E4);
    /* STOP: output off, the plant decays, no restart. */
    const uint32_t en = r.enables;
    const s4_cmd_t stop = { S4_CMD_STOP, 0u };
    (void)plant_tick_(&r, &p, &stop);
    for (int i = 0; i < 3000; ++i) {
        (void)plant_tick_(&r, &p, NULL);
    }
    TEST_ASSERT_INT_EQ(en, r.enables);
    TEST_ASSERT(plant_vload_(&p) < 1.0f);
}

/* Open loop on the frozen plant: low duty does not trip tracking OV, output follows the duty. */
static void test_ol_on_plant(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_INTEGRATION, CAPS_POWER, 4500u);
    rig_t r;
    rig_init_(&r, &cfg);
    plant_t p;
    plant_init_(&p, 12.0);
    const s4_cmd_t mode = { S4_CMD_MODE, S4_MODE_OPEN_LOOP };
    const s4_cmd_t d20 = { S4_CMD_SET_DUTY, 2000u };
    const s4_cmd_t d40 = { S4_CMD_SET_DUTY, 4000u };
    const s4_cmd_t start = { S4_CMD_START, 0u };
    (void)plant_tick_(&r, &p, &mode);
    (void)plant_tick_(&r, &p, &d20);
    (void)plant_tick_(&r, &p, &start);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, r.o.cmd_result);
    for (int i = 0; i < 5000; ++i) {
        TEST_ASSERT(plant_tick_(&r, &p, NULL));
    }
    const float v20 = plant_vload_(&p);
    TEST_ASSERT(v20 > 1.5f);
    TEST_ASSERT(v20 < 2.4f);                                /* below the ideal 2.4 V      */
    (void)plant_tick_(&r, &p, &d40);
    for (int i = 0; i < 5000; ++i) {
        TEST_ASSERT(plant_tick_(&r, &p, NULL));
    }
    const float v40 = plant_vload_(&p);
    TEST_ASSERT(v40 > v20 + 1.5f);
    TEST_ASSERT(v40 < 4.8f);
    TEST_ASSERT_INT_EQ(0u, r.o.fault_latched);
}

/* ---- 26. scaling boundaries ------------------------------------------------------------------ */
static void test_scaling(void)
{
    TEST_ASSERT_INT_EQ(0, s4_milli(0.0f));
    TEST_ASSERT_INT_EQ(1, s4_milli(0.0005f));
    TEST_ASSERT_INT_EQ(-1, s4_milli(-0.0005f));
    TEST_ASSERT_INT_EQ(12240, s4_milli(12.24f));
    TEST_ASSERT_INT_EQ(1000000000, s4_milli(5.0e7f));
    TEST_ASSERT_INT_EQ(-1000000000, s4_milli(-5.0e7f));
    TEST_ASSERT_INT_EQ(INT32_MIN, s4_milli(NAN));
    TEST_ASSERT_INT_EQ(INT32_MIN, s4_milli(INFINITY));
    /* ADC counts at VREF+ 3.25 V normalized to the Stage 1 3.3 V scale. */
    TEST_ASSERT_INT_EQ(0u, s22_normalize_counts(0u, 3.25f));
    TEST_ASSERT_INT_EQ(4032u, s22_normalize_counts(4094u, 3.25f));   /* 4031.97 */
    TEST_ASSERT_INT_EQ(4096u, s22_normalize_counts(4095u, 3.25f));   /* saturated: invalid */
    TEST_ASSERT_INT_EQ(4096u, s22_normalize_counts(100u, NAN));
    meas_cal_t cal;
    (void)meas_cal_init(&cal);
    meas_t m;
    /* 12.24 V at the input: 12.24 x 0.2326 / 3.25 x 4095 = 3587 counts at 3.25 V. */
    const adc_raw_t raw = { s22_normalize_counts(0u, 3.25f), s22_normalize_counts(3587u, 3.25f),
                            s22_normalize_counts(0u, 3.25f) };
    TEST_ASSERT_INT_EQ(MEAS_OK, meas_from_adc(&cal, &raw, &m));
    TEST_ASSERT_FLOAT_NEAR(12.24f, m.vin_v, 0.01f);
    /* Current: 1.5 A trip = 2.40 V at PB1 = DAC code 3024 at 3.25 V (S2-2 r3 record). */
    TEST_ASSERT_INT_EQ(3024u, s22_dac_code(2.40f, 3.25f));
    /* Status formatting from one tick. */
    s4_tel_t t;
    memset(&t, 0, sizeof t);
    t.count = 77u;
    t.vin_v = 12.0f;
    t.vout_meas_v = 5.0123f;
    t.vout_load_v = 4.9623f;
    t.iout_a = 0.5f;
    t.vref_v = NAN;
    t.run_ticks = 12345u;
    t.mode = S4_MODE_FAULT;
    s4_status_t st;
    memset(&st, 0, sizeof st);
    s4_status_from_tel(&st, &t);
    TEST_ASSERT_INT_EQ(12000, st.vin_mv);
    TEST_ASSERT_INT_EQ(5012, st.vout_meas_mv);
    TEST_ASSERT_INT_EQ(4962, st.vout_load_mv);
    TEST_ASSERT_INT_EQ(500, st.iout_ma);
    TEST_ASSERT_INT_EQ(INT32_MIN, st.vref_mv);
    TEST_ASSERT_INT_EQ(1234u, st.run_ms);
    TEST_ASSERT_INT_EQ(77u, st.isr_count);
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, st.mode);
    TEST_ASSERT_INT_EQ(0u, st.magic);                       /* identity untouched */
    /* ADC_MONITOR statistics. */
    s4_mon_t mon;
    s4_mon_reset(&mon);
    for (uint32_t i = 0u; i < S4_MON_WINDOW - 1u; ++i) {
        TEST_ASSERT(!s4_mon_add(&mon, (uint16_t)(100u + (i % 3u)), 4095u, 0u));
    }
    TEST_ASSERT(s4_mon_add(&mon, 100u, 4095u, 0u));
    TEST_ASSERT_INT_EQ(S4_MON_WINDOW, mon.n);
    TEST_ASSERT_INT_EQ(100u, mon.min[0]);
    TEST_ASSERT_INT_EQ(102u, mon.max[0]);
    TEST_ASSERT_INT_EQ(4095u * S4_MON_WINDOW, mon.sum[1]);
    TEST_ASSERT_INT_EQ(0u, mon.max[2]);
}

/* ---- 27. acknowledgement and rejection reasons ---------------------------------------------- */
static void test_result_codes(void)
{
    /* Results 0..6 are the Stage 1 conv_cmd_result_t values. */
    TEST_ASSERT_INT_EQ(CONV_CMD_ACCEPTED, S4_RES_ACCEPTED);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_STATE, S4_RES_REJ_STATE);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_PARAM, S4_RES_REJ_PARAM);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_VIN, S4_RES_REJ_VIN);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_FAULT, S4_RES_REJ_FAULT);
    TEST_ASSERT_INT_EQ(CONV_CMD_REJ_UNSAFE, S4_RES_REJ_UNSAFE);
    /* Every command gets exactly one final result; a command deferred by an internal STOP is
     * not lost (closed loop, failed enable). */
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &cfg);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_CLOSED_LOOP));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_SET_VREF, 5000u));
    r.hw_allow = false;                                     /* enable refused */
    const s4_cmd_t start = { S4_CMD_START, 0u };
    (void)tick_(&r, &in, &a, &start, false);
    TEST_ASSERT(r.o.cmd_done);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, r.o.cmd_result);
    TEST_ASSERT(!r.moe);
    r.hw_allow = true;
    const s4_cmd_t s2 = { S4_CMD_SET_VREF, 2000u };
    (void)tick_(&r, &in, &a, &s2, false);                   /* internal STOP takes this tick */
    TEST_ASSERT(!r.o.cmd_done);
    TEST_ASSERT(r.o.cl.internal_stop);
    TEST_ASSERT_INT_EQ(S4_STOP_OUTPUT_LOST, r.o.stop_reason);
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
    (void)tick_(&r, &in, &a, &s2, false);                   /* the request, one tick later */
    TEST_ASSERT(r.o.cmd_done);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, r.o.cmd_result);    /* the run ended: mode OFF */
    run_(&r, &in, &a, 1000u);
    TEST_ASSERT(!r.moe);
}

/* ---- 28. simultaneous STOP and fault -------------------------------------------------------- */
static void test_stop_and_fault_same_tick(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_BENCH, CAPS_BENCH, 4500u);
    const conv_input_t in = in_(0.0f, 12.0f, 0.0f);
    const conv_input_t ov = in_(9.5f, 12.0f, 0.0f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &cfg);
    cl_start_(&r, 5000u);
    run_(&r, &in, &a, 10u);
    (void)tick_(&r, &ov, &a, NULL, false);                  /* OV sample 1 */
    TEST_ASSERT(!tick_(&r, &ov, &a, NULL, true));           /* OV sample 2 + STOP */
    TEST_ASSERT(r.o.stop_done);
    TEST_ASSERT_INT_EQ(CL_ACT_OFF, r.o.action);
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, r.o.mode);            /* the fault wins */
    TEST_ASSERT_INT_EQ(CONV_STATE_FAULT, r.o.conv.state);
    TEST_ASSERT_INT_EQ(FAULT_OUT_OV, r.o.fault_primary);
    /* A stop in FAULT keeps the fault latched (STOP never clears a fault). */
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_STOP, 0u));
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, r.o.mode);
    TEST_ASSERT(r.o.fault_latched & FAULT_BIT(FAULT_OUT_OV));
    /* Open loop: hardware break + STOP on the same tick. */
    rig_t q;
    rig_init_(&q, &cfg);
    ol_start_(&q, 1000u);
    const conv_input_t brk = in_hw_(0.0f, 12.0f, 0.0f, true, true);
    TEST_ASSERT(!tick_(&q, &brk, &a, NULL, true));
    TEST_ASSERT_INT_EQ(S4_MODE_FAULT, q.o.mode);
    TEST_ASSERT_INT_EQ(FAULT_HW_OC, q.o.fault_primary);
}

/* ADC_MONITOR keeps the output off; selecting it from OFF and back. */
static void test_adc_monitor_mode(void)
{
    const s4_config_t cfg = cfg_(S4_PROFILE_INTEGRATION, S4_CAP_ADC_MONITOR, 4500u);
    const conv_input_t in = in_(1.0f, 12.0f, 0.05f);
    const s4_aux_t a = aux_(12.0f);
    rig_t r;
    rig_init_(&r, &cfg);
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_MODE, S4_MODE_ADC_MONITOR));
    run_(&r, &in, &a, 5000u);
    TEST_ASSERT_INT_EQ(S4_MODE_ADC_MONITOR, r.o.mode);
    TEST_ASSERT_INT_EQ(0u, r.enables);
    TEST_ASSERT_INT_EQ(S4_RES_REJ_MODE, cmd_(&r, &in, &a, S4_CMD_SET_DUTY, 1000u));
    TEST_ASSERT_INT_EQ(S4_RES_ACCEPTED, cmd_(&r, &in, &a, S4_CMD_STOP, 0u));
    TEST_ASSERT_INT_EQ(S4_MODE_OFF, r.o.mode);
}

int main(void)
{
    RUN_TEST(test_cold_boot_off);
    RUN_TEST(test_init_failure_blocks);
    RUN_TEST(test_invalid_commands);
    RUN_TEST(test_invalid_mode_transitions);
    RUN_TEST(test_start_prerequisites);
    RUN_TEST(test_stop_precedence);
    RUN_TEST(test_clear_and_restart_rules);
    RUN_TEST(test_duty_validation_and_ccr);
    RUN_TEST(test_vset_validation);
    RUN_TEST(test_vin_start_limits);
    RUN_TEST(test_ovp_ocp_latch);
    RUN_TEST(test_open_loop_protections);
    RUN_TEST(test_break_prevents_restart);
    RUN_TEST(test_adc_invalid);
    RUN_TEST(test_stale_commands);
    RUN_TEST(test_bench_isolated);
    RUN_TEST(test_integration_default_power_disabled);
    RUN_TEST(test_ol_timeout);
    RUN_TEST(test_soft_start);
    RUN_TEST(test_cl_target_transitions);
    RUN_TEST(test_ol_on_plant);
    RUN_TEST(test_scaling);
    RUN_TEST(test_result_codes);
    RUN_TEST(test_stop_and_fault_same_tick);
    RUN_TEST(test_adc_monitor_mode);
    return TEST_REPORT();
}
