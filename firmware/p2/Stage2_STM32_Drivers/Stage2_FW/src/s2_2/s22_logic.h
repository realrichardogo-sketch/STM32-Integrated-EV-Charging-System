/*
 * s22_logic.h - S2-2 pure helper functions (no hardware access; unit-tested on the host).
 *
 *   s22_duty_to_ccr       Q1 conduction duty -> TIM1 CCR1 (PWM mode 2, centre-aligned)
 *   s22_vrefp_from_vrefint VREF+ from an averaged VREFINT reading and its factory calibration
 *   s22_vrefp_valid       VREF+ acceptance window
 *   s22_dac_code          DAC code for a pin voltage at the measured VREF+
 *   s22_normalize_counts  ADC counts at the measured VREF+ -> counts on the 3.3 V scale used by
 *                         the frozen Stage 1 meas module (P2_HW_ADC_VREF_V)
 *   s22_ff_duty           open-loop feed-forward duty = vref / vin, bounded
 *   s22_vin_present       raw VIN counts -> "an input supply is present" (bench interlock)
 *   s22_test_entry_check  conditions for the bare-board BENCH D50 test mode
 *   s22_cmd_fresh         age check that discards stale mailbox requests
 */
#ifndef P2_S22_LOGIC_H
#define P2_S22_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

/* Duty semantics (Stage 1 correction 3): fraction of the PWM period during which Q1 conducts.
 * PA8 high -> TC4426 output low -> Q1 on (netlist: U1 inverting, VDD = +12V_F, P-MOSFET), so
 * the PA8 high fraction equals the Q1 conduction duty.
 * CCR1 = ARR - round(ARR * duty), with:
 *   duty not > 0 (including NaN), or a result of CCR1 >= ARR  -> P2_CCR_OFF = ARR + 1 (no pulse,
 *                                                               S2-0 M4)
 *   duty > P2_CFG_DUTY_MAX                                     -> limited to P2_CFG_DUTY_MAX
 *                                                               (CCR1 >= 340)               */
uint32_t s22_duty_to_ccr(float duty);

/* VREF+ = 3.0 V * cal / avg. Returns 0.0f for an implausible calibration value (outside
 * S22_VREFINT_CAL_MIN..MAX) or a non-positive / non-finite average. */
float s22_vrefp_from_vrefint(uint16_t cal, float avg_counts);

bool s22_vrefp_valid(float vrefp_v);

/* round(pin_v / vrefp_v * 4095), limited to 0..4095. Returns 4095 for invalid inputs. */
uint32_t s22_dac_code(float pin_v, float vrefp_v);

/* round(raw * vrefp_v / 3.3 V). raw >= 4095 (ADC saturated) returns 4096 so that the Stage 1
 * meas module reports MEAS_ERR_RANGE (fail-safe: a saturated input is never trusted). */
uint16_t s22_normalize_counts(uint16_t raw, float vrefp_v);

/* Feed-forward duty vref / vin limited to [0, P2_CFG_DUTY_MAX]; 0 for vin <= 1 V, a
 * non-positive vref, or non-finite inputs. */
float s22_ff_duty(float vref_v, float vin_v);

/* ---- BENCH D50 test mode (bare Nucleo only) -------------------------------------------------- */
/* Fixed test duty 0.50: CCR1 = 850 (high 10.00 us of 20.00 us), identical to S2-1 D50. */
#define S22_TEST_CCR_D50          (850u)
/* Interlock: the test mode is refused, and left, while the VIN channel reads >= 1.0 V (input
 * side). The bare-board test keeps PA1 at 0 V; a connected, powered Buck PCB reads ~10-12 V. */
#define S22_TEST_VIN_MAX_V        (1.0f)

/* True if raw (ADC counts at the measured VREF+) corresponds to VIN >= S22_TEST_VIN_MAX_V.
 * Fail-safe: an invalid VREF+ or a saturated reading counts as present. */
bool s22_vin_present(uint16_t raw_vin, float vrefp_v);

/* Refusal reasons (bit mask; 0 = entry allowed). */
#define S22_TEST_REF_STATE        (1u << 0)   /* supervisor not in OFF                         */
#define S22_TEST_REF_LATCHED      (1u << 1)   /* a fault is latched                            */
#define S22_TEST_REF_COMP         (1u << 2)   /* COMP1 output high                             */
#define S22_TEST_REF_BIF          (1u << 3)   /* TIM1 break flag set                           */
#define S22_TEST_REF_MEAS         (1u << 4)   /* last measurement invalid                      */
#define S22_TEST_REF_PRESENT      (1u << 5)   /* current >= 0.1 A, or a non-VIN fault present  */
#define S22_TEST_REF_VIN          (1u << 6)   /* VIN >= 1.0 V (power stage may be connected)   */
#define S22_TEST_REF_MOE          (1u << 7)   /* hardware refused MOE (set by the driver)      */

typedef struct {
    uint32_t state;            /* conv_state_t after this sample                               */
    uint32_t fault_latched;    /* FAULT_BIT mask                                               */
    uint32_t fault_present;    /* FAULT_BIT mask                                               */
    bool     meas_ok;          /* meas_status == MEAS_OK                                       */
    float    iout_a;
    bool     comp1_high;
    bool     bif;
    uint16_t raw_vin;
    float    vrefp_v;
} s22_test_in_t;

uint32_t s22_test_entry_check(const s22_test_in_t *in);

/* Mailbox freshness: a request older than limit_cycles (or exactly that old) is stale. */
bool s22_cmd_fresh(uint32_t age_cycles, uint32_t limit_cycles);

#endif /* P2_S22_LOGIC_H */
