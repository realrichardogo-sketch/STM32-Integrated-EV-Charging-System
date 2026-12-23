/*
 * fault.c - software fault detection, persistence and latching. See fault.h.
 *
 * Implementation rules: float32 only, no heap, no global/static mutable state, no library calls
 * (isfinite is a compiler builtin macro).
 */
#include "fault.h"

#include <math.h>   /* isfinite() type-generic macro only */
#include <stddef.h>

#include "config.h"

/* Measurement-based faults: present bits that are kept unchanged on an invalid sample. */
#define MEAS_BASED_MASK_ (FAULT_BIT(FAULT_OUT_OV) | FAULT_BIT(FAULT_TRACK_OV) | \
                          FAULT_BIT(FAULT_OUT_OC) | FAULT_BIT(FAULT_VIN_OV) |   \
                          FAULT_BIT(FAULT_VIN_UV) | FAULT_BIT(FAULT_NO_OUTPUT))

static bool valid_(const fault_t *f)
{
    return (f != NULL) && (f->init_marker == FAULT_INIT_MARKER);
}

/* Advance one consecutive-sample counter and set the fault's bits.
 * cond false -> counter 0. Counter saturates at n. Latches when it reaches n. */
static void persist_(fault_t *f, uint16_t *cnt, bool cond, unsigned n, fault_code_t code,
                     uint32_t *present)
{
    if (!cond) {
        *cnt = 0u;
        return;
    }
    *present |= FAULT_BIT(code);
    if (*cnt < n) {
        ++*cnt;
    }
    if (*cnt >= n) {
        f->latched |= FAULT_BIT(code);
    }
}

static bool input_valid_(const fault_input_t *in)
{
    return isfinite(in->vref_v) && (in->vref_v >= 0.0f) && (in->vref_v <= P2_CFG_VSET_MAX_V) &&
           ((in->arm == FAULT_ARM_OFF) || (in->arm == FAULT_ARM_SOFT_START) ||
            (in->arm == FAULT_ARM_RUN));
}

static bool meas_valid_(const fault_input_t *in)
{
    const meas_t *m = &in->meas;
    return (in->meas_status == MEAS_OK) && isfinite(m->vout_meas_v) && isfinite(m->vout_load_v) &&
           isfinite(m->vin_v) && isfinite(m->iout_a);
}

/* Invalid sample: latch the immediate fault, keep the measurement-based state. */
static void invalid_sample_(fault_t *f, fault_code_t code)
{
    f->present = (f->present & MEAS_BASED_MASK_) | FAULT_BIT(code);
    f->latched |= FAULT_BIT(code);
    f->sample_valid = false;
}

static void hw_inputs_(fault_t *f, const fault_input_t *in)
{
    f->hw_comp_active = in->hw_comp_active;
    f->hw_break_latched = in->hw_break_latched;
    if (in->hw_comp_active || in->hw_break_latched) {
        f->present |= FAULT_BIT(FAULT_HW_OC);
    }
    if (in->hw_break_latched) {
        f->latched |= FAULT_BIT(FAULT_HW_OC);   /* immediate */
    }
}

fault_status_t fault_init(fault_t *f)
{
    if (f == NULL) {
        return FAULT_ERR_NULL;
    }
    f->latched = 0u;
    f->present = 0u;
    f->sample_valid = false;   /* no sample yet: clearing blocked until one valid sample */
    f->current_low = false;
    f->hw_comp_active = false;
    f->hw_break_latched = false;
    f->cnt_out_ov = 0u;
    f->cnt_track_ov = 0u;
    f->cnt_out_oc = 0u;
    f->cnt_vin_ov = 0u;
    f->cnt_vin_uv = 0u;
    f->cnt_no_output = 0u;
    f->init_marker = FAULT_INIT_MARKER;
    return FAULT_OK;
}

fault_status_t fault_evaluate(fault_t *f, const fault_input_t *in)
{
    if (f == NULL) {
        return FAULT_ERR_NULL;
    }
    if (f->init_marker != FAULT_INIT_MARKER) {
        return FAULT_ERR_NOT_INIT;
    }
    if (in == NULL) {
        invalid_sample_(f, FAULT_INPUT);
        return FAULT_ERR_NULL;
    }
    if (!input_valid_(in)) {
        invalid_sample_(f, FAULT_INPUT);
        hw_inputs_(f, in);
        return FAULT_OK;
    }
    if (!meas_valid_(in)) {
        invalid_sample_(f, FAULT_MEAS);
        hw_inputs_(f, in);
        return FAULT_OK;
    }

    const meas_t *m = &in->meas;
    const bool track_armed = (in->arm == FAULT_ARM_SOFT_START) || (in->arm == FAULT_ARM_RUN);
    const bool run = (in->arm == FAULT_ARM_RUN);
    uint32_t present = 0u;

    persist_(f, &f->cnt_out_ov, m->vout_meas_v > P2_CFG_OV_ABS_V,
             P2_CFG_OV_ABS_SAMPLES, FAULT_OUT_OV, &present);
    persist_(f, &f->cnt_track_ov,
             track_armed && (m->vout_meas_v > in->vref_v + P2_CFG_OV_TRACK_MARGIN_V),
             P2_CFG_OV_TRACK_SAMPLES, FAULT_TRACK_OV, &present);
    persist_(f, &f->cnt_out_oc, m->iout_a > P2_CFG_OC_AVG_A,
             P2_CFG_OC_AVG_SAMPLES, FAULT_OUT_OC, &present);
    /* S1-6 correction: input faults latch only while the converter operates (SOFT_START/RUN),
     * so an idle converter without input supply does not latch VIN_UV. The condition is still
     * reported in the present mask in every state, so it keeps blocking CLEAR (D7). */
    const bool vin_ov = m->vin_v > P2_CFG_VIN_OV_V;
    const bool vin_uv = m->vin_v < P2_CFG_VIN_UV_V;
    persist_(f, &f->cnt_vin_ov, track_armed && vin_ov,
             P2_CFG_VIN_FAULT_SAMPLES, FAULT_VIN_OV, &present);
    persist_(f, &f->cnt_vin_uv, track_armed && vin_uv,
             P2_CFG_VIN_FAULT_SAMPLES, FAULT_VIN_UV, &present);
    if (vin_ov) { present |= FAULT_BIT(FAULT_VIN_OV); }
    if (vin_uv) { present |= FAULT_BIT(FAULT_VIN_UV); }
    persist_(f, &f->cnt_no_output,
             run && (m->vout_load_v < P2_CFG_NO_OUTPUT_RATIO * in->vref_v),
             P2_CFG_NO_OUTPUT_SAMPLES, FAULT_NO_OUTPUT, &present);

    f->present = present;
    f->sample_valid = true;
    f->current_low = m->iout_a < P2_CFG_CLEAR_I_MAX_A;
    hw_inputs_(f, in);
    return FAULT_OK;
}

uint32_t fault_clear_blockers(const fault_t *f)
{
    if (!valid_(f)) {
        return FAULT_CLR_ALL;
    }
    uint32_t b = 0u;
    if (f->present != 0u) { b |= FAULT_CLR_CONDITION; }
    if (!f->sample_valid) { b |= FAULT_CLR_MEAS; }
    if (!f->sample_valid || !f->current_low) { b |= FAULT_CLR_CURRENT; }
    if (f->hw_comp_active) { b |= FAULT_CLR_COMP; }
    if (f->hw_break_latched) { b |= FAULT_CLR_BREAK; }
    return b;
}

fault_status_t fault_clear(fault_t *f)
{
    if (f == NULL) {
        return FAULT_ERR_NULL;
    }
    if (f->init_marker != FAULT_INIT_MARKER) {
        return FAULT_ERR_NOT_INIT;
    }
    if (fault_clear_blockers(f) != 0u) {
        return FAULT_ERR_ACTIVE;   /* nothing changed */
    }
    f->latched = 0u;
    return FAULT_OK;
}

uint32_t fault_latched_mask(const fault_t *f)
{
    return valid_(f) ? f->latched : FAULT_BIT(FAULT_INPUT);
}

uint32_t fault_present_mask(const fault_t *f)
{
    return valid_(f) ? f->present : FAULT_BIT(FAULT_INPUT);
}

fault_code_t fault_primary(const fault_t *f)
{
    const uint32_t mask = fault_latched_mask(f);
    for (unsigned c = 1u; c < FAULT_CODE_COUNT; ++c) {
        if ((mask & FAULT_BIT(c)) != 0u) {
            return (fault_code_t)c;
        }
    }
    return FAULT_NONE;
}
