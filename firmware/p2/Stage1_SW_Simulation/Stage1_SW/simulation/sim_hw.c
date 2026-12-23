/*
 * sim_hw.c - ADC / PWM / comparator emulation (PC only). See sim_hw.h.
 */
#include "sim_hw.h"

#include <math.h>
#include <stddef.h>

#include "config.h"

#define VREF_       ((double)P2_HW_ADC_VREF_V)
#define FS_COUNTS_  ((double)P2_HW_ADC_FULL_SCALE_COUNTS)
#define DUTY_MAX_   ((double)P2_CFG_DUTY_MAX)

static bool valid_(const sim_hw_t *hw)
{
    return (hw != NULL) && (hw->init_marker == SIM_HW_INIT_MARKER);
}

static void eval_comp_(sim_hw_t *hw)
{
    switch (hw->comp_mode) {
    case SIM_HW_COMP_FORCE_HIGH: hw->comp_active = true; break;
    case SIM_HW_COMP_FORCE_LOW:  hw->comp_active = false; break;
    case SIM_HW_COMP_AUTO:
    default:                     hw->comp_active = hw->ishunt_a > hw->p.comp_trip_a; break;
    }
    if (hw->comp_active) {
        hw->break_latched = true;   /* COMP1 -> TIM1 break input */
    }
}

sim_hw_status_t sim_hw_params_default(sim_hw_params_t *p)
{
    if (p == NULL) {
        return SIM_HW_ERR_NULL;
    }
    p->tau_vout_s = SIM_HW_TAU_VOUT_S;
    p->tau_vin_s = SIM_HW_TAU_VIN_S;
    p->comp_trip_a = (double)P2_HW_OC_HW_TRIP_A;
    return SIM_HW_OK;
}

sim_hw_status_t sim_hw_init(sim_hw_t *hw, const sim_hw_params_t *p)
{
    if (hw == NULL || p == NULL) {
        return SIM_HW_ERR_NULL;
    }
    hw->init_marker = 0u;
    if (!(isfinite(p->tau_vout_s) && p->tau_vout_s > 0.0 && isfinite(p->tau_vin_s) &&
          p->tau_vin_s > 0.0 && isfinite(p->comp_trip_a) && p->comp_trip_a > 0.0)) {
        return SIM_HW_ERR_PARAM;
    }
    hw->p = *p;
    hw->vout_filt_v = 0.0;
    hw->vin_filt_v = 0.0;
    hw->ishunt_a = 0.0;
    hw->adc_clip_low = 0u;
    hw->last_raw.vout = 0u;
    hw->last_raw.vin = 0u;
    hw->last_raw.iout = 0u;
    hw->pending_duty = 0.0;
    hw->applied_duty = 0.0;
    hw->pwm_enabled = false;
    hw->duty_errors = 0u;
    hw->comp_mode = SIM_HW_COMP_AUTO;
    hw->comp_active = false;
    hw->break_latched = false;
    hw->init_marker = SIM_HW_INIT_MARKER;
    return SIM_HW_OK;
}

sim_hw_status_t sim_hw_set_filters(sim_hw_t *hw, double vout_v, double vin_v)
{
    if (hw == NULL) {
        return SIM_HW_ERR_NULL;
    }
    if (!valid_(hw)) {
        return SIM_HW_ERR_NOT_INIT;
    }
    if (!isfinite(vout_v) || !isfinite(vin_v)) {
        return SIM_HW_ERR_PARAM;
    }
    hw->vout_filt_v = vout_v;
    hw->vin_filt_v = vin_v;
    return SIM_HW_OK;
}

sim_hw_status_t sim_hw_analog_step(sim_hw_t *hw, const buck_outputs_t *o, double vin_v, double h_s)
{
    if (hw == NULL || o == NULL) {
        return SIM_HW_ERR_NULL;
    }
    if (!valid_(hw)) {
        return SIM_HW_ERR_NOT_INIT;
    }
    if (!(isfinite(h_s) && h_s > 0.0)) {
        return SIM_HW_ERR_PARAM;
    }
    /* Non-finite plant values propagate into the filter/current and are reported by the ADC. */
    hw->vout_filt_v += (o->vout_gnd_v - hw->vout_filt_v) * (1.0 - exp(-h_s / hw->p.tau_vout_s));
    hw->vin_filt_v += (vin_v - hw->vin_filt_v) * (1.0 - exp(-h_s / hw->p.tau_vin_s));
    hw->ishunt_a = o->ishunt_a;
    eval_comp_(hw);
    return SIM_HW_OK;
}

/* Largest physically possible reverse shunt current (S1-9 correction): with iL = 0 only the VOUT
 * divider current flows backwards through R6, at most VOUT_full_scale / R_div = 13.5 V / 9 kohm
 * = 1.5 mA. A more negative (or non-finite) current is not a plausible reading. */
#define ISHUNT_NEG_MAX_A_ (((double)P2_HW_ADC_VREF_V / (double)P2_HW_VOUT_DIVIDER_RATIO) / BUCK_R_DIV_OHM)

/* Quantize one ADC channel. v_pin in volts at the pin. neg_clip_min_pin: most negative pin voltage
 * that is clipped to 0 counts without error (0 = any negative pin is an error). */
static uint16_t quantize_(double v_pin, double neg_clip_min_pin, uint32_t ch, uint32_t *clip_low,
                          bool *range_err)
{
    if (!isfinite(v_pin) && !(v_pin > 0.0)) {   /* NaN and -Inf (+Inf: saturation below) */
        *range_err = true;
        return 0u;
    }
    if (v_pin < 0.0) {
        if (v_pin < neg_clip_min_pin || !(neg_clip_min_pin < 0.0)) {
            *range_err = true;
        } else {
            *clip_low |= ch;
        }
        return 0u;
    }
    const double n = v_pin / VREF_ * FS_COUNTS_;
    if (n >= FS_COUNTS_ + 0.5) {   /* also +Inf */
        *range_err = true;
        return (uint16_t)P2_HW_ADC_FULL_SCALE_COUNTS;
    }
    return (uint16_t)lround(n);
}

sim_hw_status_t sim_hw_sample(sim_hw_t *hw, const meas_cal_t *cal, conv_input_t *in)
{
    if (hw == NULL || cal == NULL || in == NULL) {
        return SIM_HW_ERR_NULL;
    }
    if (!valid_(hw)) {
        return SIM_HW_ERR_NOT_INIT;
    }
    bool range_err = false;
    uint32_t clip = 0u;
    adc_raw_t raw;
    const double isense_gain = (double)P2_HW_ISENSE_GAIN_V_PER_A;
    raw.vout = quantize_(hw->vout_filt_v * (double)P2_HW_VOUT_DIVIDER_RATIO, 0.0, SIM_HW_CH_VOUT,
                         &clip, &range_err);
    raw.vin = quantize_(hw->vin_filt_v * (double)P2_HW_VIN_DIVIDER_RATIO, 0.0, SIM_HW_CH_VIN,
                        &clip, &range_err);
    raw.iout = quantize_(hw->ishunt_a * isense_gain, -ISHUNT_NEG_MAX_A_ * isense_gain,
                         SIM_HW_CH_IOUT, &clip, &range_err);
    hw->last_raw = raw;
    hw->adc_clip_low = clip;

    in->meas_status = meas_from_adc(cal, &raw, &in->meas);
    if (range_err && in->meas_status == MEAS_OK) {
        in->meas_status = MEAS_ERR_RANGE;
    }
    in->hw_comp_active = hw->comp_active;
    in->hw_break_latched = hw->break_latched;
    return range_err ? SIM_HW_ERR_RANGE : SIM_HW_OK;
}

sim_hw_status_t sim_hw_pwm_command(sim_hw_t *hw, float duty, bool pwm_enable)
{
    if (hw == NULL) {
        return SIM_HW_ERR_NULL;
    }
    if (!valid_(hw)) {
        return SIM_HW_ERR_NOT_INIT;
    }
    if (!pwm_enable) {
        hw->pwm_enabled = false;   /* immediate: MOE cleared, CCR cleared */
        hw->pending_duty = 0.0;
        hw->applied_duty = 0.0;
        return SIM_HW_OK;
    }
    sim_hw_status_t st = SIM_HW_OK;
    double d = (double)duty;
    if (!isfinite(d) || d < 0.0) {
        d = 0.0;
        st = SIM_HW_ERR_PARAM;
    } else if (d > DUTY_MAX_) {
        d = DUTY_MAX_;
        st = SIM_HW_ERR_PARAM;
    }
    if (st != SIM_HW_OK) {
        ++hw->duty_errors;
    }
    const double steps = (double)SIM_HW_PWM_STEPS;
    hw->pending_duty = (double)lround(d * steps) / steps;
    hw->pwm_enabled = true;
    return st;
}

sim_hw_status_t sim_hw_pwm_update_event(sim_hw_t *hw)
{
    if (hw == NULL) {
        return SIM_HW_ERR_NULL;
    }
    if (!valid_(hw)) {
        return SIM_HW_ERR_NOT_INIT;
    }
    hw->applied_duty = hw->pending_duty;
    return SIM_HW_OK;
}

sim_hw_status_t sim_hw_pwm_output(const sim_hw_t *hw, double *duty, bool *enabled)
{
    if (hw == NULL || duty == NULL || enabled == NULL) {
        return SIM_HW_ERR_NULL;
    }
    if (!valid_(hw)) {
        *duty = 0.0;
        *enabled = false;
        return SIM_HW_ERR_NOT_INIT;
    }
    const bool on = hw->pwm_enabled && !hw->break_latched;
    *enabled = on;
    *duty = on ? hw->applied_duty : 0.0;
    return SIM_HW_OK;
}

sim_hw_status_t sim_hw_set_comp_mode(sim_hw_t *hw, sim_hw_comp_mode_t mode)
{
    if (hw == NULL) {
        return SIM_HW_ERR_NULL;
    }
    if (!valid_(hw)) {
        return SIM_HW_ERR_NOT_INIT;
    }
    if (mode != SIM_HW_COMP_AUTO && mode != SIM_HW_COMP_FORCE_LOW && mode != SIM_HW_COMP_FORCE_HIGH) {
        return SIM_HW_ERR_PARAM;
    }
    hw->comp_mode = mode;
    eval_comp_(hw);   /* takes effect immediately */
    return SIM_HW_OK;
}

sim_hw_status_t sim_hw_inject_break(sim_hw_t *hw)
{
    if (hw == NULL) {
        return SIM_HW_ERR_NULL;
    }
    if (!valid_(hw)) {
        return SIM_HW_ERR_NOT_INIT;
    }
    hw->break_latched = true;
    return SIM_HW_OK;
}

sim_hw_status_t sim_hw_break_clear(sim_hw_t *hw)
{
    if (hw == NULL) {
        return SIM_HW_ERR_NULL;
    }
    if (!valid_(hw)) {
        return SIM_HW_ERR_NOT_INIT;
    }
    if (hw->comp_active) {
        return SIM_HW_ERR_REFUSED;
    }
    hw->break_latched = false;
    return SIM_HW_OK;
}
