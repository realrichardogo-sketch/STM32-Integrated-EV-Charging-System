/*
 * meas.c - ADC scaling, current zero offset and R6 shunt-drop compensation. See meas.h.
 *
 * Implementation rules: float32 only, no heap, no global/static mutable state, no library calls
 * (isfinite is a compiler builtin macro).
 */
#include "meas.h"

#include <math.h>   /* isfinite() type-generic macro only */
#include <stddef.h>

#include "config.h"

/* Volts at the ADC pin per count. */
#define MEAS_V_PER_COUNT_   (P2_HW_ADC_VREF_V / (float)P2_HW_ADC_FULL_SCALE_COUNTS)

/* Sensor full scale (reading at 4095 counts). */
#define MEAS_VOUT_FS_V_     (P2_HW_ADC_VREF_V / P2_HW_VOUT_DIVIDER_RATIO)
#define MEAS_VIN_FS_V_      (P2_HW_ADC_VREF_V / P2_HW_VIN_DIVIDER_RATIO)
#define MEAS_ISENSE_FS_A_   (P2_HW_ADC_VREF_V / P2_HW_ISENSE_GAIN_V_PER_A)

static float counts_to_pin_v_(uint16_t n, bool *range_err)
{
    if (n > P2_HW_ADC_FULL_SCALE_COUNTS) {
        *range_err = true;
        n = (uint16_t)P2_HW_ADC_FULL_SCALE_COUNTS;
    }
    return (float)n * MEAS_V_PER_COUNT_;
}

/* Saturate a physical reading to [0, fs]; non-finite -> fs (fail-safe). */
static float sat_reading_(float x, float fs, bool *range_err)
{
    if (!isfinite(x)) {
        *range_err = true;
        return fs;
    }
    if (x < 0.0f) {
        *range_err = true;
        return 0.0f;
    }
    if (x > fs) {
        *range_err = true;
        return fs;
    }
    return x;
}

static bool offset_valid_(float offset_a)
{
    return isfinite(offset_a) && (offset_a >= 0.0f) && (offset_a <= MEAS_OFFSET_MAX_A);
}

/* Common back end: offset, clamp, compensation. Inputs already within range. */
static void compose_(float offset_a, float vout_meas_v, float vin_v, float isense_a, meas_t *out)
{
    float i = isense_a - offset_a;
    if (i < 0.0f) {
        i = 0.0f;
    }
    out->vout_meas_v = vout_meas_v;
    out->vin_v = vin_v;
    out->iout_a = i;
    out->vout_load_v = vout_meas_v - i * P2_HW_R_SHUNT_OHM;
}

static void fill_full_scale_(meas_t *out)
{
    compose_(0.0f, MEAS_VOUT_FS_V_, MEAS_VIN_FS_V_, MEAS_ISENSE_FS_A_, out);
}

/* Resolve the offset to use; invalid -> 0 A and *param_err. */
static float use_offset_(const meas_cal_t *cal, bool *param_err)
{
    if (!offset_valid_(cal->current_offset_a)) {
        *param_err = true;
        return 0.0f;
    }
    return cal->current_offset_a;
}

static meas_status_t status_(bool param_err, bool range_err)
{
    if (param_err) {
        return MEAS_ERR_PARAM;
    }
    return range_err ? MEAS_ERR_RANGE : MEAS_OK;
}

meas_status_t meas_cal_init(meas_cal_t *cal)
{
    if (cal == NULL) {
        return MEAS_ERR_NULL;
    }
    cal->current_offset_a = 0.0f;
    return MEAS_OK;
}

meas_status_t meas_cal_set_offset_a(meas_cal_t *cal, float offset_a)
{
    if (cal == NULL) {
        return MEAS_ERR_NULL;
    }
    if (!offset_valid_(offset_a)) {
        return MEAS_ERR_PARAM;   /* previous offset kept */
    }
    cal->current_offset_a = offset_a;
    return MEAS_OK;
}

meas_status_t meas_cal_set_offset_from_adc(meas_cal_t *cal, uint16_t iout_counts)
{
    if (cal == NULL) {
        return MEAS_ERR_NULL;
    }
    if (iout_counts > P2_HW_ADC_FULL_SCALE_COUNTS) {
        return MEAS_ERR_PARAM;
    }
    return meas_cal_set_offset_a(cal, (float)iout_counts * MEAS_V_PER_COUNT_ / P2_HW_ISENSE_GAIN_V_PER_A);
}

meas_status_t meas_from_adc(const meas_cal_t *cal, const adc_raw_t *raw, meas_t *out)
{
    if (out == NULL) {
        return MEAS_ERR_NULL;
    }
    if (cal == NULL || raw == NULL) {
        fill_full_scale_(out);
        return MEAS_ERR_NULL;
    }
    bool param_err = false;
    bool range_err = false;
    const float offset = use_offset_(cal, &param_err);
    const float vout = counts_to_pin_v_(raw->vout, &range_err) / P2_HW_VOUT_DIVIDER_RATIO;
    const float vin = counts_to_pin_v_(raw->vin, &range_err) / P2_HW_VIN_DIVIDER_RATIO;
    const float isense = counts_to_pin_v_(raw->iout, &range_err) / P2_HW_ISENSE_GAIN_V_PER_A;
    compose_(offset, vout, vin, isense, out);
    return status_(param_err, range_err);
}

meas_status_t meas_from_physical(const meas_cal_t *cal, float vout_meas_v, float vin_v,
                                 float isense_a, meas_t *out)
{
    if (out == NULL) {
        return MEAS_ERR_NULL;
    }
    if (cal == NULL) {
        fill_full_scale_(out);
        return MEAS_ERR_NULL;
    }
    bool param_err = false;
    bool range_err = false;
    const float offset = use_offset_(cal, &param_err);
    const float vout = sat_reading_(vout_meas_v, MEAS_VOUT_FS_V_, &range_err);
    const float vin = sat_reading_(vin_v, MEAS_VIN_FS_V_, &range_err);
    const float isense = sat_reading_(isense_a, MEAS_ISENSE_FS_A_, &range_err);
    compose_(offset, vout, vin, isense, out);
    return status_(param_err, range_err);
}
