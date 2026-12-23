/*
 * sim_hw.h - PC-only emulation of the MCU hardware between the buck plant and the controller:
 *            sensing filters, 12-bit ADC, TIM1 duty quantization with one-tick preload, immediate
 *            PWM disable, and simulated COMP1 / TIM1-break signals.
 *
 * Double precision, C11, no heap, no global state. Uses only public APIs: buck_outputs_t
 * (plant), meas_from_adc() (measurement conversion - formulas are NOT duplicated here) and the
 * conv_input_t type (converter). It never touches plant equations or controller internals.
 *
 * ------------------------------------------------------------------------------------------------
 * Scheduling (deterministic; plant step h, typically 1 us; control tick 100 us):
 *
 *   every control tick k:
 *     1. sim_hw_pwm_update_event()   preload transfer: applied duty = pending duty (TIM1 update)
 *     2. sim_hw_sample()             ADC sample of the filtered voltages and the shunt current
 *                                    -> meas_from_adc() -> conv_input_t (with comp/break flags)
 *     3. converter_step()            (controller, not part of this module)
 *     4. sim_hw_pwm_command()        pending duty = quantized new duty; PWM disable acts NOW
 *   every plant step (100 per tick):
 *     5. sim_hw_pwm_output()         effective duty / enable for buck_step()
 *     6. buck_step(), buck_outputs()
 *     7. sim_hw_analog_step()        RC filters, comparator, break latch
 *
 *   Result: a duty computed at tick k reaches the plant at tick k+1 (one-tick latency, Rev B
 *   "1-sample CCR latch"); a disable (or a break) removes the drive within one plant step.
 *
 * Sensing (Rev B wiring and BOM):
 *   VOUT channel: plant vout_gnd_v (VOUT vs GND, uncorrected) -> first-order RC, tau 16.6 us
 *                 ((6.8k || 2.2k) x C8 10 nF).
 *   VIN channel:  applied input voltage -> first-order RC, tau 0.767 ms ((33k || 10k) x C9 100 nF).
 *   Current:      plant ishunt_a (current in R6; NOT il_a - the 9 k divider current bypasses R6).
 *                 Not filtered: R7 4.7k x C7 220 pF = 1.03 us << 100 us.
 *   Filters use the exact discretization y += (x - y)(1 - exp(-h/tau)) of a first-order RC for
 *   an input held constant over h; their states start at 0 V (or sim_hw_set_filters()).
 *
 * ADC (12 bit, Vref 3.3 V, ratios and 1.6 V/A from config.h):
 *   counts = round(v_pin / Vref * 4095), v_pin = value x ratio (or x 1.6 V/A).
 *   - pin above full scale (> Vref + 0.5 LSB) or non-finite: counts saturated (4095, or 0 for
 *     NaN/-Inf) and the sample is REPORTED as MEAS_ERR_RANGE (sim_hw_sample returns
 *     SIM_HW_ERR_RANGE). Never a silent clamp.
 *   - current channel, -1.5 mA <= ishunt < 0: 0 counts, flagged in sim_hw_t.adc_clip_low but not
 *     an error. With iL = 0 the divider current flows backwards through R6, at most
 *     VOUT_full_scale / R_div = 13.5 V / 9 kohm = 1.5 mA, and the single-supply OPAMP3/ADC clip at
 *     0 V exactly like the real circuit. A current below -1.5 mA or non-finite (incl. -Inf) is
 *     implausible and reported as MEAS_ERR_RANGE (S1-9 correction). On the voltage channels any
 *     negative pin is a plant error and reported as MEAS_ERR_RANGE.
 *   No noise, offset, gain error, INL/DNL or sampling-instant (mid-off-time) effects: the plant
 *   is averaged, so the sample equals the period average.
 *
 * PWM (TIM1 centre-aligned, ARR 1700, preload enabled):
 *   - commanded duty is quantized to n/1700 (round to nearest) and limited to
 *     0 .. P2_CFG_DUTY_MAX; a request outside that range or non-finite is limited and reported
 *     (SIM_HW_ERR_PARAM, counted in duty_errors);
 *   - pending (CCR preload) and applied (active CCR) duty are separate; applied <- pending only
 *     at sim_hw_pwm_update_event();
 *   - pwm_enable = false: applied = pending = 0 and output disabled immediately (MOE cleared);
 *     after re-enable the output stays at 0 until the next update event loads a new duty.
 *   - This is the LOGICAL conduction duty of Q1. It does not model or prove the TIM1 PWM mode 2 /
 *     inverting TC4426 / P-MOSFET polarity chain (correction 3, Stage 2).
 *
 * Comparator and break (approximation):
 *   - comp_active = ishunt_a > P2_HW_OC_HW_TRIP_A (1.5 A, strict), evaluated every plant step
 *     (SIM_HW_COMP_AUTO), or forced high/low for tests (SIM_HW_COMP_FORCE_HIGH/LOW).
 *     The averaged current is compared, so the real trip (on the PEAK current, ripple
 *     ~0.1-0.2 A pk-pk) happens slightly earlier; no comparator/DAC offset, no propagation delay
 *     beyond one plant step.
 *   - comp_active sets break_latched (TIM1 break, BIF); while latched the effective duty is 0.
 *     sim_hw_inject_break() latches it without the comparator. sim_hw_break_clear() clears it
 *     only while the comparator is low (the hardware-layer duty documented in fault.h).
 *   - comp_active and break_latched are reported separately in conv_input_t.
 *   None of this verifies the real COMP1 -> TIM1 break path.
 * ------------------------------------------------------------------------------------------------
 */
#ifndef P2_SIM_HW_H
#define P2_SIM_HW_H

#include <stdbool.h>
#include <stdint.h>

#include "buck_model.h"
#include "converter.h"
#include "meas.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SIM_HW_TAU_VOUT_S   (16.6e-6)    /* (6.8k || 2.2k) x 10 nF (C8)  */
#define SIM_HW_TAU_VIN_S    (0.767e-3)   /* (33k || 10k) x 100 nF (C9)   */
#define SIM_HW_PWM_STEPS    (1700u)      /* duty resolution 1/ARR        */

typedef enum {
    SIM_HW_COMP_AUTO = 0,        /* threshold on ishunt_a */
    SIM_HW_COMP_FORCE_LOW = 1,
    SIM_HW_COMP_FORCE_HIGH = 2
} sim_hw_comp_mode_t;

typedef enum {
    SIM_HW_OK = 0,
    SIM_HW_ERR_NULL = 1,
    SIM_HW_ERR_PARAM = 2,
    SIM_HW_ERR_NOT_INIT = 3,
    SIM_HW_ERR_RANGE = 4,        /* ADC input out of range: reported as MEAS_ERR_RANGE        */
    SIM_HW_ERR_REFUSED = 5       /* break clear refused: comparator still active              */
} sim_hw_status_t;

typedef struct {
    double tau_vout_s;           /* > 0 */
    double tau_vin_s;            /* > 0 */
    double comp_trip_a;          /* > 0 */
} sim_hw_params_t;

/* Channel bits for adc_clip_low */
#define SIM_HW_CH_VOUT  (1u << 0)
#define SIM_HW_CH_VIN   (1u << 1)
#define SIM_HW_CH_IOUT  (1u << 2)

typedef struct {
    sim_hw_params_t p;
    /* analog front end */
    double   vout_filt_v;        /* filtered VOUT (physical volts, before the divider ratio) */
    double   vin_filt_v;         /* filtered VIN                                              */
    double   ishunt_a;           /* last shunt current (unfiltered)                           */
    uint32_t adc_clip_low;       /* channels clipped at 0 V in the last sample                */
    adc_raw_t last_raw;          /* last ADC sample                                           */
    /* PWM */
    double   pending_duty;       /* CCR preload, quantized                                    */
    double   applied_duty;       /* active CCR, quantized                                     */
    bool     pwm_enabled;        /* output enable as commanded (MOE)                          */
    uint32_t duty_errors;        /* commands outside 0..DUTY_MAX or non-finite                */
    /* comparator / break */
    sim_hw_comp_mode_t comp_mode;
    bool     comp_active;
    bool     break_latched;
    uint32_t init_marker;
} sim_hw_t;

#define SIM_HW_INIT_MARKER (0x53485731u)   /* "SHW1" */

sim_hw_status_t sim_hw_params_default(sim_hw_params_t *p);

/* Filters 0 V, duties 0, PWM disabled, comparator AUTO and low, break clear. */
sim_hw_status_t sim_hw_init(sim_hw_t *hw, const sim_hw_params_t *p);

/* Preset the filter states (e.g. supply already present at t = 0). Finite values only. */
sim_hw_status_t sim_hw_set_filters(sim_hw_t *hw, double vout_v, double vin_v);

/* Plant step: advance filters by h_s (> 0) with the plant outputs and input voltage, then
 * evaluate comparator and break latch. */
sim_hw_status_t sim_hw_analog_step(sim_hw_t *hw, const buck_outputs_t *o, double vin_v, double h_s);

/* ADC sample + meas_from_adc(cal) -> in (meas, meas_status, hw_comp_active, hw_break_latched).
 * A range error sets in->meas_status = MEAS_ERR_RANGE and returns SIM_HW_ERR_RANGE. */
sim_hw_status_t sim_hw_sample(sim_hw_t *hw, const meas_cal_t *cal, conv_input_t *in);

/* PWM: command from the controller (pending duty; disable acts immediately). */
sim_hw_status_t sim_hw_pwm_command(sim_hw_t *hw, float duty, bool pwm_enable);
/* PWM: update event at the start of each control tick (applied <- pending). */
sim_hw_status_t sim_hw_pwm_update_event(sim_hw_t *hw);
/* PWM: effective drive for the plant (0 / false while disabled or break latched). */
sim_hw_status_t sim_hw_pwm_output(const sim_hw_t *hw, double *duty, bool *enabled);

/* Comparator / break injection and clearing. */
sim_hw_status_t sim_hw_set_comp_mode(sim_hw_t *hw, sim_hw_comp_mode_t mode);
sim_hw_status_t sim_hw_inject_break(sim_hw_t *hw);
sim_hw_status_t sim_hw_break_clear(sim_hw_t *hw);

#ifdef __cplusplus
}
#endif

#endif /* P2_SIM_HW_H */
