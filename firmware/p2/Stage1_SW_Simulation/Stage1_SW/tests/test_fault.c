/*
 * test_fault.c - unit tests for the fault module (src/fault.c).
 *
 * Coverage map (S1-5 authorization section 7):
 *   1 init / reset                     test_init_and_reset
 *   2/3/4/5 thresholds, N-1, N, reset  test_thresholds_table (one row per persistent fault)
 *   6 arming SOFT_START / RUN          test_arming_tracking_ov, test_arming_no_output
 *   7 immediate measurement error      test_measurement_error, test_invalid_input
 *   8 hardware break latching          test_hw_break
 *   9 simultaneous faults / priority   test_simultaneous_and_priority
 *  10 latched after condition gone     test_stays_latched
 *  11 CLEAR rejected while unsafe      test_clear_rejected
 *  12 CLEAR after safe recovery        test_clear_after_recovery
 *  13 no automatic restart             test_clear_changes_only_latch
 *  extra                               test_null_and_uninit, test_repeatable
 *  S1-6 VIN arming correction          test_vin_arming_s16
 *  14 PI / ramp / meas regression: the other CTest executables.
 *
 * Thresholds are written as literals from the Rev B fault table (9.0 V, 1.0 A, 13.5 V, 10.0 V,
 * vref + 1.0 V, 0.5 x vref; 2/20/3/100/100/1000 samples), not re-derived from the code. "Just
 * beyond" values are the adjacent float (nextafterf) to prove the comparisons are strict.
 */
#include <stdint.h>
#include <string.h>

#include "config.h"
#include "fault.h"
#include "test_util.h"

/* ---- helpers ---------------------------------------------------------------------------- */

static fault_input_t nominal_(void)   /* RUN at 5 V, 0.5 A, 12 V in: no condition */
{
    fault_input_t in;
    memset(&in, 0, sizeof in);
    in.meas_status = MEAS_OK;
    in.meas.vout_meas_v = 5.05f;
    in.meas.vout_load_v = 5.0f;
    in.meas.vin_v = 12.0f;
    in.meas.iout_a = 0.5f;
    in.vref_v = 5.0f;
    in.arm = FAULT_ARM_RUN;
    return in;
}

static fault_input_t safe_off_(void)  /* OFF, output discharged, no current: clear allowed */
{
    fault_input_t in = nominal_();
    in.meas.vout_meas_v = 0.0f;
    in.meas.vout_load_v = 0.0f;
    in.meas.iout_a = 0.0f;
    in.vref_v = 0.0f;
    in.arm = FAULT_ARM_OFF;
    return in;
}

static void init_(fault_t *f)
{
    TEST_ASSERT_INT_EQ(FAULT_OK, fault_init(f));
}

static void eval_n_(fault_t *f, const fault_input_t *in, int n)
{
    for (int k = 0; k < n; ++k) {
        TEST_ASSERT_INT_EQ(FAULT_OK, fault_evaluate(f, in));
    }
}

/* ---- 1 ---------------------------------------------------------------------------------- */

static void test_init_and_reset(void)
{
    fault_t f;
    memset(&f, 0xA5, sizeof f);
    init_(&f);
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(0, fault_present_mask(&f));
    TEST_ASSERT_INT_EQ(FAULT_NONE, fault_primary(&f));
    /* No sample yet: clearing is not allowed (no measurement proves zero current). */
    TEST_ASSERT_INT_EQ(FAULT_CLR_MEAS | FAULT_CLR_CURRENT, fault_clear_blockers(&f));

    fault_input_t in = nominal_();
    in.hw_break_latched = true;
    in.meas.iout_a = 1.2f;
    eval_n_(&f, &in, 5);
    TEST_ASSERT(fault_latched_mask(&f) != 0u);
    init_(&f);                                                     /* power-on reset */
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(0, fault_present_mask(&f));
    TEST_ASSERT_INT_EQ(0, f.cnt_out_oc);
}

/* ---- 2..5: table-driven thresholds ------------------------------------------------------- */

typedef enum { F_VOUT, F_TRACK, F_IOUT, F_VIN, F_VLOAD } field_t;

typedef struct {
    const char  *name;
    fault_code_t code;
    field_t      field;
    float        at;        /* exactly at the threshold: never a condition   */
    float        beyond;    /* adjacent float on the fault side              */
    int          n;         /* persistence from the Rev B fault table        */
    fault_arm_t  arm;
    float        vref;
} thr_row_t;

static void set_field_(fault_input_t *in, field_t fld, float v)
{
    switch (fld) {
    case F_VOUT:
    case F_TRACK: in->meas.vout_meas_v = v; in->meas.vout_load_v = 5.0f; break;
    case F_IOUT:  in->meas.iout_a = v; break;
    case F_VIN:   in->meas.vin_v = v; break;
    case F_VLOAD: in->meas.vout_load_v = v; in->meas.vout_meas_v = v; break;
    }
}

static void check_row_(const thr_row_t *r)
{
    fault_t f;
    const uint32_t bit = FAULT_BIT(r->code);
    fault_input_t base = nominal_();
    base.arm = r->arm;
    base.vref_v = r->vref;
    fault_input_t at = base;
    fault_input_t bad = base;
    set_field_(&at, r->field, r->at);
    set_field_(&bad, r->field, r->beyond);

    /* At the threshold: no condition, however long. */
    init_(&f);
    eval_n_(&f, &at, 3 * r->n);
    if (fault_present_mask(&f) != 0u || fault_latched_mask(&f) != 0u) {
        TEST_FAIL_MSG("%s: value at threshold flagged", r->name);
    }

    /* N-1 samples beyond: present only. N-th: latched (and nothing else). */
    init_(&f);
    eval_n_(&f, &bad, r->n - 1);
    if (fault_present_mask(&f) != bit || fault_latched_mask(&f) != 0u) {
        TEST_FAIL_MSG("%s: N-1 samples: present %#x latched %#x", r->name,
                      (unsigned)fault_present_mask(&f), (unsigned)fault_latched_mask(&f));
    }
    eval_n_(&f, &bad, 1);
    if (fault_latched_mask(&f) != bit || fault_primary(&f) != r->code) {
        TEST_FAIL_MSG("%s: N samples: latched %#x", r->name, (unsigned)fault_latched_mask(&f));
    }

    /* Counter reset: N-1 beyond, 1 normal, N-1 beyond -> no trip; one more -> trip. */
    init_(&f);
    eval_n_(&f, &bad, r->n - 1);
    eval_n_(&f, &base, 1);
    if (fault_present_mask(&f) != 0u) {
        TEST_FAIL_MSG("%s: condition still present after a normal sample", r->name);
    }
    eval_n_(&f, &bad, r->n - 1);
    if (fault_latched_mask(&f) != 0u) {
        TEST_FAIL_MSG("%s: counter not reset by a normal sample", r->name);
    }
    eval_n_(&f, &bad, 1);
    if (fault_latched_mask(&f) != bit) {
        TEST_FAIL_MSG("%s: no trip after N consecutive samples following reset", r->name);
    }
    g_test_checks += 6;
}

static void test_thresholds_table(void)
{
    const thr_row_t rows[] = {
        /* name        code             field    at     beyond (adjacent float)     n    arm                vref */
        { "OUT_OV",    FAULT_OUT_OV,    F_VOUT,  9.0f,  0.0f,                       2,    FAULT_ARM_OFF,        0.0f },
        { "TRACK_OV",  FAULT_TRACK_OV,  F_TRACK, 6.0f,  0.0f,                      20,    FAULT_ARM_SOFT_START, 5.0f },
        { "OUT_OC",    FAULT_OUT_OC,    F_IOUT,  1.0f,  0.0f,                       3,    FAULT_ARM_RUN,        5.0f },
        { "VIN_OV",    FAULT_VIN_OV,    F_VIN,  13.5f,  0.0f,                     100,    FAULT_ARM_RUN,        5.0f },
        { "VIN_UV",    FAULT_VIN_UV,    F_VIN,  10.0f,  0.0f,                     100,    FAULT_ARM_RUN,        5.0f },
        { "NO_OUTPUT", FAULT_NO_OUTPUT, F_VLOAD, 2.5f,  0.0f,                    1000,    FAULT_ARM_RUN,        5.0f },
    };
    thr_row_t r[sizeof rows / sizeof rows[0]];
    memcpy(r, rows, sizeof rows);
    r[0].beyond = nextafterf(9.0f, 100.0f);
    r[1].beyond = nextafterf(6.0f, 100.0f);
    r[2].beyond = nextafterf(1.0f, 100.0f);
    r[3].beyond = nextafterf(13.5f, 100.0f);
    r[4].beyond = nextafterf(10.0f, 0.0f);
    r[5].beyond = nextafterf(2.5f, 0.0f);
    for (unsigned k = 0u; k < sizeof r / sizeof r[0]; ++k) {
        check_row_(&r[k]);
    }
    /* The table persistence matches config.h (guards against silent config drift). */
    TEST_ASSERT_INT_EQ(2, P2_CFG_OV_ABS_SAMPLES);
    TEST_ASSERT_INT_EQ(20, P2_CFG_OV_TRACK_SAMPLES);
    TEST_ASSERT_INT_EQ(3, P2_CFG_OC_AVG_SAMPLES);
    TEST_ASSERT_INT_EQ(100, P2_CFG_VIN_FAULT_SAMPLES);
    TEST_ASSERT_INT_EQ(1000, P2_CFG_NO_OUTPUT_SAMPLES);
}

/* OV uses the UNCORRECTED reading (D3): a high corrected value alone does not trip. */
static void test_ov_uses_uncorrected(void)
{
    fault_t f;
    init_(&f);
    fault_input_t in = nominal_();
    in.arm = FAULT_ARM_OFF;
    in.meas.vout_meas_v = 9.05f;
    in.meas.vout_load_v = 8.97f;                                   /* below 9 V after R6 drop */
    eval_n_(&f, &in, 2);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_OUT_OV), fault_latched_mask(&f));

    init_(&f);
    in.meas.vout_meas_v = 8.9f;
    in.meas.vout_load_v = 9.5f;
    eval_n_(&f, &in, 100);
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
}

/* ---- 6: arming ---------------------------------------------------------------------------- */

static void test_arming_tracking_ov(void)
{
    fault_t f;
    fault_input_t in = nominal_();
    in.meas.vout_meas_v = 7.0f;                                    /* vref 5 + 1 = 6 V exceeded */

    init_(&f);
    in.arm = FAULT_ARM_OFF;
    eval_n_(&f, &in, 1000);
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(0, fault_present_mask(&f));                 /* disarmed: not a condition */

    const fault_arm_t armed[] = { FAULT_ARM_SOFT_START, FAULT_ARM_RUN };
    for (unsigned k = 0u; k < 2u; ++k) {
        init_(&f);
        in.arm = armed[k];
        eval_n_(&f, &in, 19);
        TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
        eval_n_(&f, &in, 1);
        TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_TRACK_OV), fault_latched_mask(&f));
    }

    /* Disarming resets the counter: 19 armed + 1 OFF + 19 armed -> no trip. */
    init_(&f);
    in.arm = FAULT_ARM_SOFT_START;
    eval_n_(&f, &in, 19);
    in.arm = FAULT_ARM_OFF;
    eval_n_(&f, &in, 1);
    TEST_ASSERT_INT_EQ(0, f.cnt_track_ov);
    in.arm = FAULT_ARM_RUN;
    eval_n_(&f, &in, 19);
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
    eval_n_(&f, &in, 1);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_TRACK_OV), fault_latched_mask(&f));
}

static void test_arming_no_output(void)
{
    fault_t f;
    fault_input_t in = nominal_();
    in.meas.vout_meas_v = 1.0f;
    in.meas.vout_load_v = 1.0f;                                    /* < 0.5 x 5 V */

    const fault_arm_t disarmed[] = { FAULT_ARM_OFF, FAULT_ARM_SOFT_START };
    for (unsigned k = 0u; k < 2u; ++k) {
        init_(&f);
        in.arm = disarmed[k];
        eval_n_(&f, &in, 3000);
        TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
        TEST_ASSERT_INT_EQ(0, f.cnt_no_output);
    }

    init_(&f);
    in.arm = FAULT_ARM_RUN;
    eval_n_(&f, &in, 999);
    in.arm = FAULT_ARM_SOFT_START;                                 /* disarm resets */
    eval_n_(&f, &in, 1);
    in.arm = FAULT_ARM_RUN;
    eval_n_(&f, &in, 999);
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
    eval_n_(&f, &in, 1);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_NO_OUTPUT), fault_latched_mask(&f));
}

/* S1-6 correction: VIN faults latch only in SOFT_START/RUN; in OFF they are reported (present,
 * blocks CLEAR) but never counted, so an idle converter without supply does not latch VIN_UV. */
static void test_vin_arming_s16(void)
{
    fault_t f;
    init_(&f);
    fault_input_t in = safe_off_();
    in.meas.vin_v = 0.0f;                                          /* supply disconnected */
    eval_n_(&f, &in, 10000);
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_VIN_UV), fault_present_mask(&f));
    TEST_ASSERT_INT_EQ(0, f.cnt_vin_uv);
    in.meas.vin_v = 20.0f;                                         /* same for input OV */
    eval_n_(&f, &in, 10000);
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_VIN_OV), fault_present_mask(&f));

    const fault_arm_t armed[] = { FAULT_ARM_SOFT_START, FAULT_ARM_RUN };
    const float vin[] = { 9.0f, 14.0f };
    const fault_code_t code[] = { FAULT_VIN_UV, FAULT_VIN_OV };
    for (unsigned a = 0u; a < 2u; ++a) {
        for (unsigned v = 0u; v < 2u; ++v) {
            init_(&f);
            fault_input_t r = nominal_();
            r.arm = armed[a];
            r.meas.vin_v = vin[v];
            eval_n_(&f, &r, 99);
            r.arm = FAULT_ARM_OFF;                                 /* disarm resets the counter */
            eval_n_(&f, &r, 1);
            r.arm = armed[a];
            eval_n_(&f, &r, 99);
            TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
            eval_n_(&f, &r, 1);
            TEST_ASSERT_INT_EQ(FAULT_BIT(code[v]), fault_latched_mask(&f));
        }
    }
    /* Other faults still latch in OFF (output safety and measurement validity unchanged). */
    init_(&f);
    in = safe_off_();
    in.meas.vin_v = 0.0f;
    in.meas.vout_meas_v = 9.5f;
    eval_n_(&f, &in, 2);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_OUT_OV), fault_latched_mask(&f));
}

/* ---- 7: measurement error, invalid input -------------------------------------------------- */

static void test_measurement_error(void)
{
    fault_t f;
    const meas_status_t bad[] = { MEAS_ERR_NULL, MEAS_ERR_PARAM, MEAS_ERR_RANGE, (meas_status_t)99 };
    for (unsigned k = 0u; k < sizeof bad / sizeof bad[0]; ++k) {
        init_(&f);
        fault_input_t in = nominal_();
        in.meas_status = bad[k];
        eval_n_(&f, &in, 1);                                       /* first sample */
        TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_MEAS), fault_latched_mask(&f));
        TEST_ASSERT_INT_EQ(FAULT_MEAS, fault_primary(&f));
    }
    /* Status OK but a non-finite value is also a measurement fault. */
    const float nf[] = { NAN, INFINITY, -INFINITY };
    for (unsigned k = 0u; k < 3u; ++k) {
        for (unsigned fld = 0u; fld < 4u; ++fld) {
            init_(&f);
            fault_input_t in = nominal_();
            float *p[] = { &in.meas.vout_meas_v, &in.meas.vout_load_v, &in.meas.vin_v, &in.meas.iout_a };
            *p[fld] = nf[k];
            eval_n_(&f, &in, 1);
            TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_MEAS), fault_latched_mask(&f));
        }
    }
    /* An invalid sample neither advances nor resets the measurement-based counters. */
    init_(&f);
    fault_input_t ov = nominal_();
    ov.arm = FAULT_ARM_OFF;
    ov.meas.vout_meas_v = 9.5f;
    fault_input_t err = ov;
    err.meas_status = MEAS_ERR_RANGE;
    eval_n_(&f, &ov, 1);
    eval_n_(&f, &err, 3);
    TEST_ASSERT_INT_EQ(1, f.cnt_out_ov);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_MEAS) | FAULT_BIT(FAULT_OUT_OV), fault_present_mask(&f));
    eval_n_(&f, &ov, 1);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_MEAS) | FAULT_BIT(FAULT_OUT_OV), fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_OUT_OV), fault_present_mask(&f));   /* MEAS gone */
}

static void test_invalid_input(void)
{
    fault_t f;
    const float bad_vref[] = { NAN, INFINITY, -0.001f, 8.001f };
    for (unsigned k = 0u; k < 4u; ++k) {
        init_(&f);
        fault_input_t in = nominal_();
        in.vref_v = bad_vref[k];
        eval_n_(&f, &in, 1);
        TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_INPUT), fault_latched_mask(&f));
    }
    init_(&f);
    fault_input_t in = nominal_();
    in.arm = (fault_arm_t)3;
    eval_n_(&f, &in, 1);
    TEST_ASSERT_INT_EQ(FAULT_INPUT, fault_primary(&f));

    init_(&f);
    TEST_ASSERT_INT_EQ(FAULT_ERR_NULL, fault_evaluate(&f, NULL));  /* fail-safe: latches */
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_INPUT), fault_latched_mask(&f));
    TEST_ASSERT(fault_clear_blockers(&f) & FAULT_CLR_MEAS);
}

/* ---- 8: hardware break -------------------------------------------------------------------- */

static void test_hw_break(void)
{
    fault_t f;
    init_(&f);
    fault_input_t in = nominal_();
    in.hw_comp_active = true;                                      /* comparator only */
    eval_n_(&f, &in, 1);
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_HW_OC), fault_present_mask(&f));

    in.hw_break_latched = true;                                    /* break event: immediate */
    eval_n_(&f, &in, 1);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_HW_OC), fault_latched_mask(&f));

    /* Break seen even on a sample with an invalid measurement. */
    init_(&f);
    in = nominal_();
    in.meas_status = MEAS_ERR_RANGE;
    in.hw_break_latched = true;
    eval_n_(&f, &in, 1);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_MEAS) | FAULT_BIT(FAULT_HW_OC), fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(FAULT_MEAS, fault_primary(&f));

    /* Break latch with comparator already low (the typical case after shutdown). */
    init_(&f);
    in = safe_off_();
    in.hw_break_latched = true;
    eval_n_(&f, &in, 1);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_HW_OC), fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(FAULT_CLR_CONDITION | FAULT_CLR_BREAK, fault_clear_blockers(&f));
}

/* ---- 9: simultaneous faults and priority -------------------------------------------------- */

static void test_simultaneous_and_priority(void)
{
    fault_t f;
    init_(&f);
    fault_input_t in = nominal_();
    in.vref_v = 8.0f;
    in.meas.vout_meas_v = 9.5f;                                    /* abs OV and tracking OV */
    in.meas.vout_load_v = 9.4f;
    in.meas.iout_a = 1.5f;                                         /* OC */
    in.meas.vin_v = 14.0f;                                         /* VIN OV */
    const uint32_t ov = FAULT_BIT(FAULT_OUT_OV), tr = FAULT_BIT(FAULT_TRACK_OV);
    const uint32_t oc = FAULT_BIT(FAULT_OUT_OC), vo = FAULT_BIT(FAULT_VIN_OV);

    eval_n_(&f, &in, 1);
    TEST_ASSERT_INT_EQ(ov | tr | oc | vo, fault_present_mask(&f));
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
    eval_n_(&f, &in, 1);                                           /* 2 */
    TEST_ASSERT_INT_EQ(ov, fault_latched_mask(&f));
    eval_n_(&f, &in, 1);                                           /* 3 */
    TEST_ASSERT_INT_EQ(ov | oc, fault_latched_mask(&f));
    eval_n_(&f, &in, 17);                                          /* 20 */
    TEST_ASSERT_INT_EQ(ov | oc | tr, fault_latched_mask(&f));
    eval_n_(&f, &in, 80);                                          /* 100 */
    TEST_ASSERT_INT_EQ(ov | oc | tr | vo, fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(FAULT_OUT_OV, fault_primary(&f));

    /* Priority is independent of latch order: VIN_UV first, OUT_OV later -> OUT_OV. */
    init_(&f);
    fault_input_t uv = nominal_();
    uv.meas.vin_v = 9.0f;
    eval_n_(&f, &uv, 100);
    TEST_ASSERT_INT_EQ(FAULT_VIN_UV, fault_primary(&f));
    uv.arm = FAULT_ARM_OFF;
    uv.meas.vout_meas_v = 9.5f;
    eval_n_(&f, &uv, 2);
    TEST_ASSERT_INT_EQ(FAULT_OUT_OV, fault_primary(&f));

    /* Full priority order, one bit at a time from a hand-built mask. */
    const fault_code_t order[] = { FAULT_INPUT, FAULT_MEAS, FAULT_HW_OC, FAULT_OUT_OV,
                                   FAULT_TRACK_OV, FAULT_OUT_OC, FAULT_VIN_OV, FAULT_VIN_UV,
                                   FAULT_NO_OUTPUT };
    init_(&f);
    for (unsigned k = 0u; k < 9u; ++k) {
        f.latched |= FAULT_BIT(order[k]);
    }
    for (unsigned k = 0u; k < 9u; ++k) {
        TEST_ASSERT_INT_EQ(order[k], fault_primary(&f));
        f.latched &= ~FAULT_BIT(order[k]);
    }
    TEST_ASSERT_INT_EQ(FAULT_NONE, fault_primary(&f));
}

/* ---- 10..13: latching and clearing -------------------------------------------------------- */

static void test_stays_latched(void)
{
    fault_t f;
    init_(&f);
    fault_input_t in = nominal_();
    in.meas.iout_a = 1.2f;
    eval_n_(&f, &in, 3);
    const fault_input_t ok = nominal_();
    eval_n_(&f, &ok, 5000);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_OUT_OC), fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(0, fault_present_mask(&f));
}

static void test_clear_rejected(void)
{
    typedef struct { const char *name; fault_input_t in; uint32_t blockers; } row_t;
    row_t rows[7];
    for (unsigned k = 0u; k < 7u; ++k) {
        rows[k].in = safe_off_();
    }
    rows[0].name = "condition present";  rows[0].in.meas.vout_meas_v = 9.5f;
                                         rows[0].blockers = FAULT_CLR_CONDITION;
    rows[1].name = "measurement error";  rows[1].in.meas_status = MEAS_ERR_RANGE;
                                         rows[1].blockers = FAULT_CLR_CONDITION | FAULT_CLR_MEAS | FAULT_CLR_CURRENT;
    rows[2].name = "current = 0.1 A";    rows[2].in.meas.iout_a = 0.1f;
                                         rows[2].blockers = FAULT_CLR_CURRENT;
    rows[3].name = "current 0.5 A";      rows[3].in.meas.iout_a = 0.5f;
                                         rows[3].blockers = FAULT_CLR_CURRENT;
    rows[4].name = "comparator active";  rows[4].in.hw_comp_active = true;
                                         rows[4].blockers = FAULT_CLR_CONDITION | FAULT_CLR_COMP;
    rows[5].name = "break latched";      rows[5].in.hw_break_latched = true;
                                         rows[5].blockers = FAULT_CLR_CONDITION | FAULT_CLR_BREAK;
    rows[6].name = "VIN UV present";     rows[6].in.meas.vin_v = 9.9f;
                                         rows[6].blockers = FAULT_CLR_CONDITION;
    for (unsigned k = 0u; k < 7u; ++k) {
        fault_t f;
        init_(&f);
        fault_input_t oc = nominal_();
        oc.meas.iout_a = 1.2f;
        eval_n_(&f, &oc, 3);                                       /* OC latched */
        (void)fault_evaluate(&f, &rows[k].in);
        const uint32_t latched = fault_latched_mask(&f);
        const uint32_t blk = fault_clear_blockers(&f);
        const fault_status_t st = fault_clear(&f);
        if (blk != rows[k].blockers || st != FAULT_ERR_ACTIVE || fault_latched_mask(&f) != latched) {
            TEST_FAIL_MSG("%s: blockers %#x (exp %#x) status %d", rows[k].name, (unsigned)blk,
                          (unsigned)rows[k].blockers, (int)st);
        }
        g_test_checks += 3;
    }
}

static void test_clear_after_recovery(void)
{
    fault_t f;
    init_(&f);
    fault_input_t oc = nominal_();
    oc.meas.iout_a = 1.2f;
    eval_n_(&f, &oc, 3);
    const fault_input_t safe = safe_off_();
    eval_n_(&f, &safe, 1);
    TEST_ASSERT_INT_EQ(0, fault_clear_blockers(&f));
    TEST_ASSERT_INT_EQ(FAULT_OK, fault_clear(&f));
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
    TEST_ASSERT_INT_EQ(FAULT_NONE, fault_primary(&f));
    TEST_ASSERT_INT_EQ(FAULT_OK, fault_clear(&f));                 /* nothing latched: no-op */

    /* Current just below 0.1 A is accepted (D7 'below'). */
    eval_n_(&f, &oc, 3);
    fault_input_t low = safe;
    low.meas.iout_a = nextafterf(0.1f, 0.0f);
    eval_n_(&f, &low, 1);
    TEST_ASSERT_INT_EQ(FAULT_OK, fault_clear(&f));

    /* Hardware break recovery sequence, as the hardware layer would report it. */
    init_(&f);
    fault_input_t hw = safe;
    hw.hw_comp_active = true;
    hw.hw_break_latched = true;
    eval_n_(&f, &hw, 1);
    TEST_ASSERT_INT_EQ(FAULT_CLR_CONDITION | FAULT_CLR_COMP | FAULT_CLR_BREAK, fault_clear_blockers(&f));
    hw.hw_comp_active = false;                                     /* current gone, flag still set */
    eval_n_(&f, &hw, 1);
    TEST_ASSERT_INT_EQ(FAULT_CLR_CONDITION | FAULT_CLR_BREAK, fault_clear_blockers(&f));
    TEST_ASSERT_INT_EQ(FAULT_ERR_ACTIVE, fault_clear(&f));
    hw.hw_break_latched = false;                                   /* hardware layer cleared it */
    eval_n_(&f, &hw, 1);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_HW_OC), fault_latched_mask(&f));   /* still latched */
    TEST_ASSERT_INT_EQ(FAULT_OK, fault_clear(&f));
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));

    /* After a measurement error, one valid safe sample is required. */
    init_(&f);
    fault_input_t err = safe;
    err.meas_status = MEAS_ERR_PARAM;
    eval_n_(&f, &err, 1);
    TEST_ASSERT_INT_EQ(FAULT_ERR_ACTIVE, fault_clear(&f));
    eval_n_(&f, &safe, 1);
    TEST_ASSERT_INT_EQ(FAULT_OK, fault_clear(&f));
}

/* 13: clearing changes nothing but the latched mask; the module has no output that could start
 * PWM, and a cleared module stays cleared under further safe OFF samples. */
static void test_clear_changes_only_latch(void)
{
    fault_t f;
    init_(&f);
    fault_input_t uv = nominal_();                                 /* VIN latches in RUN only */
    uv.meas.vin_v = 9.0f;
    eval_n_(&f, &uv, 100);
    TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_VIN_UV), fault_latched_mask(&f));
    fault_input_t safe = safe_off_();
    safe.meas.vin_v = 9.99f;                                       /* UV still present */
    eval_n_(&f, &safe, 1);
    TEST_ASSERT_INT_EQ(FAULT_ERR_ACTIVE, fault_clear(&f));
    safe = safe_off_();
    eval_n_(&f, &safe, 1);
    fault_t before = f;
    TEST_ASSERT_INT_EQ(FAULT_OK, fault_clear(&f));
    before.latched = 0u;
    TEST_ASSERT(memcmp(&before, &f, sizeof f) == 0);
    eval_n_(&f, &safe, 1000);
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&f));
}

/* ---- extra -------------------------------------------------------------------------------- */

static void test_null_and_uninit(void)
{
    fault_t f;
    memset(&f, 0, sizeof f);                                       /* never initialized */
    const fault_input_t in = nominal_();
    TEST_ASSERT_INT_EQ(FAULT_ERR_NULL, fault_init(NULL));
    TEST_ASSERT_INT_EQ(FAULT_ERR_NULL, fault_evaluate(NULL, &in));
    TEST_ASSERT_INT_EQ(FAULT_ERR_NULL, fault_clear(NULL));
    TEST_ASSERT_INT_EQ(FAULT_ERR_NOT_INIT, fault_evaluate(&f, &in));
    TEST_ASSERT_INT_EQ(FAULT_ERR_NOT_INIT, fault_clear(&f));
    const fault_t *objs[] = { NULL, &f };
    for (unsigned k = 0u; k < 2u; ++k) {
        TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_INPUT), fault_latched_mask(objs[k]));   /* reads faulted */
        TEST_ASSERT_INT_EQ(FAULT_BIT(FAULT_INPUT), fault_present_mask(objs[k]));
        TEST_ASSERT_INT_EQ(FAULT_INPUT, fault_primary(objs[k]));
        TEST_ASSERT_INT_EQ(FAULT_CLR_ALL, fault_clear_blockers(objs[k]));
    }
    fault_t zero;
    memset(&zero, 0, sizeof zero);
    TEST_ASSERT(memcmp(&zero, &f, sizeof f) == 0);                 /* unchanged */
}

static void test_repeatable(void)
{
    fault_t a;
    fault_t b;
    init_(&a);
    init_(&b);
    fault_input_t oc = nominal_();
    oc.meas.iout_a = 1.2f;
    eval_n_(&a, &oc, 3);
    const fault_t snap = a;
    eval_n_(&a, &oc, 10000);                                       /* saturated: no change */
    TEST_ASSERT(memcmp(&snap, &a, sizeof a) == 0);
    TEST_ASSERT_INT_EQ(3, a.cnt_out_oc);
    TEST_ASSERT_INT_EQ(0, fault_latched_mask(&b));                 /* instances independent */
    const fault_input_t ok = nominal_();
    eval_n_(&b, &ok, 1);
    const fault_t snap_b = b;
    eval_n_(&b, &ok, 10000);
    TEST_ASSERT(memcmp(&snap_b, &b, sizeof b) == 0);
}

int main(void)
{
    printf("== test_fault ==\n");
    RUN_TEST(test_init_and_reset);
    RUN_TEST(test_thresholds_table);
    RUN_TEST(test_ov_uses_uncorrected);
    RUN_TEST(test_arming_tracking_ov);
    RUN_TEST(test_arming_no_output);
    RUN_TEST(test_vin_arming_s16);
    RUN_TEST(test_measurement_error);
    RUN_TEST(test_invalid_input);
    RUN_TEST(test_hw_break);
    RUN_TEST(test_simultaneous_and_priority);
    RUN_TEST(test_stays_latched);
    RUN_TEST(test_clear_rejected);
    RUN_TEST(test_clear_after_recovery);
    RUN_TEST(test_clear_changes_only_latch);
    RUN_TEST(test_null_and_uninit);
    RUN_TEST(test_repeatable);
    return TEST_REPORT();
}
