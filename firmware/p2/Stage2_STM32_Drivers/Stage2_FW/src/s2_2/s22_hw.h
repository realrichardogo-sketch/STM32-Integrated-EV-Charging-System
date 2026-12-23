/*
 * s22_hw.h - S2-2 hardware layer: analog front end (ADC1, OPAMP3, DAC3, COMP1), TIM1 PWM with
 *            COMP1 -> break, cycle-counter time base, and the safe-halt entry used by every
 *            fault/unexpected exception handler.
 *
 * Context rules:
 *   - MOE is SET only by the control ISR (s22_pwm_output_on), on the OFF -> SOFT_START edge.
 *   - MOE may be CLEARED from any context (s22_pwm_emergency_off): clearing is always safe.
 *   - CCR1 and BIF are written only by the control ISR after initialization.
 */
#ifndef P2_S22_HW_H
#define P2_S22_HW_H

#include <stdbool.h>
#include <stdint.h>

#include "meas.h"   /* adc_raw_t */

/* ---- Time base (DWT cycle counter, 170 MHz) ------------------------------------------------- */
void     s22_time_init(void);
uint32_t s22_cycles(void);
void     s22_delay_us(uint32_t us);

/* ---- Analog front end ----------------------------------------------------------------------- */
/* Initialization error bits (0 = success). Any error leaves PWM unconfigured (PA8 analog, held
 * low by R4 on the Buck PCB). */
#define S22_INIT_ERR_ADC_CAL      (1u << 0)   /* ADC calibration timeout                      */
#define S22_INIT_ERR_ADC_RDY      (1u << 1)   /* ADC enable timeout                           */
#define S22_INIT_ERR_ADC_CONV     (1u << 2)   /* regular conversion timeout                   */
#define S22_INIT_ERR_VREFP        (1u << 3)   /* VREF+ outside 3.15..3.40 V or bad VREFINT_CAL */
#define S22_INIT_ERR_DAC          (1u << 4)   /* DAC3 channel 1 not ready                     */
#define S22_INIT_ERR_OFFSET       (1u << 5)   /* current zero offset rejected (> 0.1 A)       */
#define S22_INIT_ERR_CTRL         (1u << 6)   /* ol_ctrl_init failed                          */

typedef struct {
    uint16_t vrefint_cal;      /* factory VREFINT_CAL (counts at VREF+ = 3.0 V)              */
    float    vrefint_avg;      /* averaged VREFINT reading                                   */
    float    vrefp_v;          /* measured VREF+                                             */
    uint32_t dac_code;         /* DAC3_CH1 code for the 2.40 V (1.5 A) COMP1 threshold        */
    float    iamp_avg_counts;  /* averaged current channel at zero current (raw counts)       */
} s22_analog_info_t;

/* ADC1 (regulator, calibration, enable, VREFINT -> VREF+), DAC3_CH1, OPAMP3 PGA x16, COMP1.
 * Returns 0 or S22_INIT_ERR_* bits. Fills info as far as it got. */
uint32_t s22_analog_init(s22_analog_info_t *info);

/* Average of n regular conversions of the current channel (PWM must be off). */
bool s22_analog_measure_iamp(uint32_t n, float *avg_counts);

/* Injected sequence IAMP, VOUT, VIN on TIM1 TRGO2, JEOS interrupt. */
void s22_analog_start_injected(void);

/* Raw injected results (JDR1..3): .iout = IAMP, .vout = VOUT, .vin = VIN. Not normalized. */
void s22_analog_read_injected(adc_raw_t *raw);

bool s22_comp1_high(void);    /* COMP1 output level (VALUE bit; POL = 0) */

/* ---- TIM1 PWM + break ----------------------------------------------------------------------- */
/* TIM1 centre-aligned 50 kHz on PA8 (S2-1 timing), TRGO2 = update, break from COMP1 (active
 * high, asynchronous, latched: AOE = 0), MOE = 0, CCR1 = OFF. Call after s22_analog_init(). */
void s22_pwm_init(void);

void     s22_pwm_set_ccr(uint32_t ccr);     /* preload; takes effect at the next update event */
bool     s22_pwm_output_on(void);           /* sets MOE if BIF = 0 and COMP1 low; true if set */
void     s22_pwm_output_off(void);          /* MOE = 0 and CCR1 = OFF                         */
void     s22_pwm_emergency_off(void);       /* MOE = 0 only; any context                       */
bool     s22_pwm_moe(void);
bool     s22_pwm_bif(void);
bool     s22_pwm_try_clear_bif(void);       /* clears BIF only while COMP1 is low (M5); returns
                                               true if BIF reads 0 afterwards                  */

/* ---- Safe halt ------------------------------------------------------------------------------ */
#define S22_HALT_NMI              (1u)
#define S22_HALT_HARDFAULT        (2u)
#define S22_HALT_MEMMANAGE        (3u)
#define S22_HALT_BUSFAULT         (4u)
#define S22_HALT_USAGEFAULT       (5u)
#define S22_HALT_UNEXPECTED_IRQ   (6u)

/* Clears MOE, forces CCR1 off, records the reason, disables interrupts and stops. */
void s22_safe_halt(uint32_t reason);

#endif /* P2_S22_HW_H */
