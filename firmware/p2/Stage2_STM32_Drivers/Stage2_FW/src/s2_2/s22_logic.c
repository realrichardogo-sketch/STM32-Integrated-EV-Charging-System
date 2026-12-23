/*
 * s22_logic.c - S2-2 pure helpers. See s22_logic.h. float32 only, no library calls.
 */
#include "s22_logic.h"

#include <math.h>   /* isfinite() macro only */
#include <stddef.h>

#include "converter.h"   /* conv_state_t (header only) */
#include "fault.h"
#include "s22_config.h"

_Static_assert(P2_CCR_OFF == P2_TIM1_ARR + 1u, "OFF compare value must exceed ARR (S2-0 M4)");
_Static_assert(P2_TIM1_ARR == P2_HW_TIM1_ARR, "S2-1 board.h and Stage 1 config.h must agree");

#define S22_ADC_FS_F   ((float)P2_HW_ADC_FULL_SCALE_COUNTS)

uint32_t s22_duty_to_ccr(float duty)
{
    if (!isfinite(duty) || !(duty > 0.0f)) {
        return P2_CCR_OFF;
    }
    if (duty > P2_CFG_DUTY_MAX) {
        duty = P2_CFG_DUTY_MAX;
    }
    const uint32_t on = (uint32_t)((float)P2_TIM1_ARR * duty + 0.5f);
    if (on == 0u) {
        return P2_CCR_OFF;           /* CCR1 = ARR could leave a one-count sliver (M4) */
    }
    return P2_TIM1_ARR - on;
}

float s22_vrefp_from_vrefint(uint16_t cal, float avg_counts)
{
    if ((cal < S22_VREFINT_CAL_MIN) || (cal > S22_VREFINT_CAL_MAX) || !isfinite(avg_counts) ||
        !(avg_counts > 0.0f)) {
        return 0.0f;
    }
    return S22_VREFINT_CAL_VREF_V * (float)cal / avg_counts;
}

bool s22_vrefp_valid(float vrefp_v)
{
    return isfinite(vrefp_v) && (vrefp_v >= S22_VREFP_MIN_V) && (vrefp_v <= S22_VREFP_MAX_V);
}

uint32_t s22_dac_code(float pin_v, float vrefp_v)
{
    if (!isfinite(pin_v) || !isfinite(vrefp_v) || !(vrefp_v > 0.0f) || (pin_v < 0.0f)) {
        return P2_HW_ADC_FULL_SCALE_COUNTS;
    }
    const float code = pin_v / vrefp_v * S22_ADC_FS_F + 0.5f;
    if (code >= S22_ADC_FS_F) {
        return P2_HW_ADC_FULL_SCALE_COUNTS;
    }
    return (uint32_t)code;
}

uint16_t s22_normalize_counts(uint16_t raw, float vrefp_v)
{
    if ((raw >= P2_HW_ADC_FULL_SCALE_COUNTS) || !isfinite(vrefp_v) || !(vrefp_v > 0.0f)) {
        return (uint16_t)(P2_HW_ADC_FULL_SCALE_COUNTS + 1u);
    }
    const float n = (float)raw * (vrefp_v / P2_HW_ADC_VREF_V) + 0.5f;
    if (n >= 65535.0f) {
        return 65535u;
    }
    return (uint16_t)n;
}

float s22_ff_duty(float vref_v, float vin_v)
{
    if (!isfinite(vref_v) || !isfinite(vin_v) || !(vref_v > 0.0f) || !(vin_v > 1.0f)) {
        return 0.0f;
    }
    const float d = vref_v / vin_v;
    return (d > P2_CFG_DUTY_MAX) ? P2_CFG_DUTY_MAX : d;
}

_Static_assert(S22_TEST_CCR_D50 == P2_TIM1_ARR / 2u, "BENCH D50 must be 50 % duty");
_Static_assert(S22_TEST_CCR_D50 >= P2_TIM1_ARR / 5u, "test duty within the 0.80 limit");

bool s22_vin_present(uint16_t raw_vin, float vrefp_v)
{
    if (!isfinite(vrefp_v) || !(vrefp_v > 0.0f) || (raw_vin >= P2_HW_ADC_FULL_SCALE_COUNTS)) {
        return true;
    }
    const float vin = (float)raw_vin * (vrefp_v / S22_ADC_FS_F) / P2_HW_VIN_DIVIDER_RATIO;
    return !(vin < S22_TEST_VIN_MAX_V);
}

uint32_t s22_test_entry_check(const s22_test_in_t *in)
{
    if (in == NULL) {
        return 0x7Fu;
    }
    const uint32_t vin_bits = FAULT_BIT(FAULT_VIN_UV) | FAULT_BIT(FAULT_VIN_OV);
    uint32_t r = 0u;
    if (in->state != (uint32_t)CONV_STATE_OFF) {
        r |= S22_TEST_REF_STATE;
    }
    if (in->fault_latched != 0u) {
        r |= S22_TEST_REF_LATCHED;
    }
    if (in->comp1_high) {
        r |= S22_TEST_REF_COMP;
    }
    if (in->bif) {
        r |= S22_TEST_REF_BIF;
    }
    if (!in->meas_ok || !isfinite(in->iout_a)) {
        r |= S22_TEST_REF_MEAS;
    } else if (!(in->iout_a < P2_CFG_CLEAR_I_MAX_A) || ((in->fault_present & ~vin_bits) != 0u)) {
        r |= S22_TEST_REF_PRESENT;
    }
    if (s22_vin_present(in->raw_vin, in->vrefp_v)) {
        r |= S22_TEST_REF_VIN;
    }
    return r;
}

bool s22_cmd_fresh(uint32_t age_cycles, uint32_t limit_cycles)
{
    return age_cycles < limit_cycles;
}
