/*
 * meas.h - measurement scaling: 12-bit ADC counts -> physical values, current zero offset,
 *          and output-voltage compensation for the R6 shunt drop.
 *
 * Portable, hardware-independent C11 (float32 only, no heap, no global state, no libc calls).
 * No ADC driver: the caller supplies counts (STM32 ADC, Stage 2) or already-scaled physical
 * readings (PC simulation, tests). All constants come from config.h (P2_HW_*).
 *
 * Conversions (counts n in 0..4095, Vref = 3.3 V):
 *
 *     vout_meas_v = n_vout * Vref/4095 / (2.2k / 9.0k)        output vs GND, UNCORRECTED
 *     vin_v       = n_vin  * Vref/4095 / (10k / 43k)
 *     isense_a    = n_iout * Vref/4095 / 1.6 V/A              0.1 ohm x OPAMP3 PGA x16
 *     iout_a      = max(isense_a - current_offset_a, 0)
 *     vout_load_v = vout_meas_v - iout_a * 0.1 ohm            load voltage (VOUT to RTN)
 *
 *   Sensor full scale (n = 4095): vout 13.5 V, vin 14.19 V, current 2.0625 A.
 *   One count: vout 3.30 mV, vin 3.47 mV, current 0.504 mA.
 *
 * Which value is used where:
 *   - vout_load_v is the PI feedback (the load sits between VOUT and RTN, R6 is in the return);
 *   - vout_meas_v is kept unchanged for software overvoltage protection (approved decision D3).
 *
 * Current zero offset:
 *   - stored in meas_cal_t (amps, valid range 0 .. MEAS_OFFSET_MAX_A); the real system measures it
 *     with PWM disabled (Stage 2), tests supply it directly;
 *   - the same subtraction is applied in the ADC path and in the physical path;
 *   - a result below 0 A (offset or noise; an asynchronous buck cannot carry negative output
 *     current) is clamped to 0 A, so it never raises vout_load_v above vout_meas_v;
 *   - currents below about 30 mA are not reliable until the offset is calibrated on hardware
 *     (OPAMP3 input offset x16). No current-measurement accuracy has been verified.
 *
 * Error handling (every conversion still writes a usable result when out != NULL):
 *   MEAS_ERR_NULL   a pointer argument is NULL. If out is non-NULL it is filled with the
 *                   full-scale readings (see below).
 *   MEAS_ERR_PARAM  the stored offset is invalid (non-finite or outside 0..MEAS_OFFSET_MAX_A);
 *                   the conversion uses offset 0 A (reads high: conservative for overcurrent).
 *   MEAS_ERR_RANGE  an input is outside the sensor range (count > 4095, physical value < 0 or
 *                   above full scale, or non-finite); it is saturated to the range, a non-finite
 *                   value to FULL SCALE.
 *   Saturation towards full scale is the fail-safe direction: full-scale readings exceed the
 *   output OV (9 V), input OV (13.5 V) and overcurrent (1.0 A) thresholds. The caller (state
 *   machine, later stage) must still treat any status other than MEAS_OK as a fault condition.
 *   If several errors apply, NULL > PARAM > RANGE is reported.
 */
#ifndef P2_MEAS_H
#define P2_MEAS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MEAS_OFFSET_MAX_A   (0.1f)   /* largest accepted current zero offset (198 counts) */

typedef enum {
    MEAS_OK = 0,
    MEAS_ERR_NULL = 1,
    MEAS_ERR_PARAM = 2,
    MEAS_ERR_RANGE = 3
} meas_status_t;

typedef struct {
    uint16_t vout;   /* ADC counts, output divider (VOUT vs GND) */
    uint16_t vin;    /* ADC counts, input divider                */
    uint16_t iout;   /* ADC counts, OPAMP3 current-sense output   */
} adc_raw_t;

typedef struct {
    float vout_meas_v;   /* uncorrected output voltage (VOUT vs GND) - protection (D3) */
    float vout_load_v;   /* corrected load voltage = vout_meas_v - iout_a * R6 - PI feedback */
    float vin_v;         /* input voltage                                                */
    float iout_a;        /* output current after offset correction, >= 0                 */
} meas_t;

typedef struct {
    float current_offset_a;   /* sensed current at zero load current (PWM off), amps */
} meas_cal_t;

/* Offset 0 A. */
meas_status_t meas_cal_init(meas_cal_t *cal);

/* Store an offset in amps. Invalid (non-finite, < 0, > MEAS_OFFSET_MAX_A): MEAS_ERR_PARAM, the
 * previous offset is kept. */
meas_status_t meas_cal_set_offset_a(meas_cal_t *cal, float offset_a);

/* Store the offset from a current-channel ADC reading taken at zero current (PWM off). Same
 * validation as meas_cal_set_offset_a. */
meas_status_t meas_cal_set_offset_from_adc(meas_cal_t *cal, uint16_t iout_counts);

/* ADC path: counts -> physical values. */
meas_status_t meas_from_adc(const meas_cal_t *cal, const adc_raw_t *raw, meas_t *out);

/* Physical path (simulation/tests): readings already scaled to the sensed quantities -
 * vout_meas_v (VOUT vs GND), vin_v, isense_a (current as the amplifier reports it, offset
 * included). Same offset, clamping and compensation as the ADC path. */
meas_status_t meas_from_physical(const meas_cal_t *cal, float vout_meas_v, float vin_v,
                                 float isense_a, meas_t *out);

#ifdef __cplusplus
}
#endif

#endif /* P2_MEAS_H */
