/*
 * fault.h - software fault detection, persistence and latching (Rev B fault table, D1/D3/D7).
 *
 * Portable, hardware-independent C11 (float32 only, no heap, no global state, no libc calls).
 * Called once per control sample (10 kHz) with one fault_input_t. The module only records faults;
 * it has no outputs and never operates PWM. The future converter module reads the latched mask,
 * enters FAULT and requests PWM shutdown.
 *
 * Fault conditions (all thresholds and persistence counts from config.h; comparisons STRICT):
 *
 *   code             condition per sample                               armed       samples
 *   FAULT_INPUT      fault_input_t invalid: NULL, vref_v non-finite or   always      1
 *                    outside [0, P2_CFG_VSET_MAX_V], arm out of range
 *   FAULT_MEAS       meas_status != MEAS_OK, or a non-finite meas value  always      1
 *   FAULT_HW_OC      hw_break_latched (TIM1 break event, COMP1 1.5 A)    always      1
 *   FAULT_OUT_OV     vout_meas_v > P2_CFG_OV_ABS_V (9.0 V)               always      2
 *   FAULT_TRACK_OV   vout_meas_v > vref_v + P2_CFG_OV_TRACK_MARGIN_V     SOFT_START, 20
 *                    (1.0 V)                                             RUN
 *   FAULT_OUT_OC     iout_a > P2_CFG_OC_AVG_A (1.0 A)                    always      3 (D1)
 *   FAULT_VIN_OV     vin_v > P2_CFG_VIN_OV_V (13.5 V)                    SOFT_START, 100
 *                                                                        RUN (*)
 *   FAULT_VIN_UV     vin_v < P2_CFG_VIN_UV_V (10.0 V)                    SOFT_START, 100
 *                                                                        RUN (*)
 *   FAULT_NO_OUTPUT  vout_load_v < P2_CFG_NO_OUTPUT_RATIO * vref_v (0.5) RUN only    1000
 *
 *   (*) S1-6 correction: in OFF/FAULT the input conditions do not count or latch (an idle
 *       converter without supply must not latch VIN_UV), but they ARE reported in the present
 *       mask, so they still block CLEAR. START itself requires 10.5 V <= vin <= 13.5 V
 *       (converter module).
 *
 *   Both OV checks use the UNCORRECTED reading vout_meas_v (D3); no-output uses the corrected
 *   load voltage. A value exactly at a threshold does not satisfy the condition.
 *
 * Persistence counters: one per persistent fault. The counter counts CONSECUTIVE samples with the
 * condition and latches the fault when it reaches its count. It resets to 0 when a valid sample
 * no longer has the condition, or when the fault is disarmed (arm state outside its window).
 * Counters saturate at their count (no overflow). A sample with FAULT_INPUT or FAULT_MEAS gives
 * no trustworthy values: the measurement-based counters are left unchanged (neither advanced
 * nor reset), and the hardware inputs are still evaluated.
 *
 * Hardware overcurrent: three separate things (ARCHITECTURE correction 2):
 *   hw_comp_active    live COMP1 output level (current above 1.5 A now)    - input
 *   hw_break_latched  TIM1 break event flag; hardware has already stopped  - input
 *                     PWM (MOE cleared). Cleared only by the hardware layer.
 *   FAULT_HW_OC       software latch, set when hw_break_latched is seen     - this module
 *   On the PC both inputs are simulated; no comparator latency or TIM1 shutdown is validated.
 *
 * Present vs latched:
 *   present mask   conditions on the LAST sample, without persistence (FAULT_HW_OC present while
 *                  hw_comp_active or hw_break_latched). Measurement-based bits are kept from the
 *                  last valid sample when the current sample is invalid.
 *   latched mask   faults that reached their persistence; sticky until fault_clear() succeeds.
 *
 * Priority (several faults may be latched together): fault_primary() returns the latched code with
 * the lowest number, independent of latch order:
 *   INPUT > MEAS > HW_OC > OUT_OV > TRACK_OV > OUT_OC > VIN_OV > VIN_UV > NO_OUTPUT.
 *   Invalid inputs/measurements make every other reading untrustworthy; a hardware break means
 *   the current already exceeded 1.5 A; output OV endangers the load; then software OC; input
 *   faults; no-output (a symptom rather than a hazard) last.
 *
 * Clearing (D7; no automatic recovery). fault_clear_blockers() returns why clearing is refused,
 * judged on the LAST evaluated sample:
 *   FAULT_CLR_CONDITION  a fault condition is present (present mask != 0)
 *   FAULT_CLR_MEAS       the last sample was invalid (FAULT_INPUT / FAULT_MEAS), or no sample has
 *                        been evaluated since fault_init(). An invalid measurement is NEVER taken
 *                        as a safe zero current.
 *   FAULT_CLR_CURRENT    iout_a of the last valid sample not below P2_CFG_CLEAR_I_MAX_A (0.1 A)
 *   FAULT_CLR_COMP       hw_comp_active
 *   FAULT_CLR_BREAK      hw_break_latched still set
 *   fault_clear() clears the latched mask only when there are no blockers, otherwise it returns
 *   FAULT_ERR_ACTIVE and changes nothing. It changes nothing else (counters, present mask, inputs).
 *
 * Clearing responsibility:
 *   hardware layer (Stage 2 driver / simulation) clears the TIM1 break flag only when COMP1 is
 *     low, and keeps MOE off; it reports the result through hw_break_latched on the next sample;
 *   fault module checks the blockers and clears the software latch;
 *   converter (S1-6) issues CLEAR only in FAULT, returns to OFF and needs a separate START
 *     (Rev B). This module never re-enables PWM.
 *
 * NULL / not-initialized objects: the getters report FAULT_BIT(FAULT_INPUT) (the object reads as
 * faulted, fail-safe), fault_clear_blockers() reports every blocker, the other functions return an
 * error and change nothing. fault_evaluate() with a NULL input latches FAULT_INPUT.
 *
 * Not re-entrant: one owner context per instance (ARCHITECTURE correction 1).
 */
#ifndef P2_FAULT_H
#define P2_FAULT_H

#include <stdbool.h>
#include <stdint.h>

#include "meas.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Fault codes in priority order (lower value = higher priority). */
typedef enum {
    FAULT_NONE = 0,
    FAULT_INPUT = 1,
    FAULT_MEAS = 2,
    FAULT_HW_OC = 3,
    FAULT_OUT_OV = 4,
    FAULT_TRACK_OV = 5,
    FAULT_OUT_OC = 6,
    FAULT_VIN_OV = 7,
    FAULT_VIN_UV = 8,
    FAULT_NO_OUTPUT = 9
} fault_code_t;

#define FAULT_CODE_COUNT    (10u)
#define FAULT_BIT(code)     (1u << (unsigned)(code))   /* bit in the fault masks */

/* Converter state as seen by the fault module (arming only; not a state machine). */
typedef enum {
    FAULT_ARM_OFF = 0,          /* OFF or FAULT: tracking OV, no-output, VIN latch disarmed */
    FAULT_ARM_SOFT_START = 1,   /* tracking OV and VIN armed                        */
    FAULT_ARM_RUN = 2           /* tracking OV, VIN and no-output armed             */
} fault_arm_t;

typedef struct {
    meas_status_t meas_status;  /* status returned by meas_from_adc / meas_from_physical */
    meas_t        meas;         /* the same sample                                       */
    float         vref_v;       /* present ramp reference, 0 .. P2_CFG_VSET_MAX_V         */
    fault_arm_t   arm;
    bool          hw_comp_active;
    bool          hw_break_latched;
} fault_input_t;

typedef enum {
    FAULT_OK = 0,
    FAULT_ERR_NULL = 1,
    FAULT_ERR_NOT_INIT = 2,
    FAULT_ERR_ACTIVE = 3        /* fault_clear refused: see fault_clear_blockers() */
} fault_status_t;

/* Clear blockers (bit mask). */
#define FAULT_CLR_CONDITION (1u << 0)
#define FAULT_CLR_MEAS      (1u << 1)
#define FAULT_CLR_CURRENT   (1u << 2)
#define FAULT_CLR_COMP      (1u << 3)
#define FAULT_CLR_BREAK     (1u << 4)
#define FAULT_CLR_ALL       (0x1Fu)

typedef struct {
    uint32_t latched;           /* FAULT_BIT mask, sticky until fault_clear()  */
    uint32_t present;           /* FAULT_BIT mask, conditions on the last sample */
    bool     sample_valid;      /* last sample had valid input and measurement */
    bool     current_low;       /* last valid sample: iout_a < P2_CFG_CLEAR_I_MAX_A */
    bool     hw_comp_active;    /* last reported hardware inputs */
    bool     hw_break_latched;
    uint16_t cnt_out_ov;        /* consecutive-sample counters (saturating) */
    uint16_t cnt_track_ov;
    uint16_t cnt_out_oc;
    uint16_t cnt_vin_ov;
    uint16_t cnt_vin_uv;
    uint16_t cnt_no_output;
    uint32_t init_marker;
} fault_t;

#define FAULT_INIT_MARKER   (0x464C5432u)   /* "FLT2" */

/* Power-on reset: nothing latched or present, counters 0, no sample yet. */
fault_status_t fault_init(fault_t *f);

/* Evaluate one control sample. */
fault_status_t fault_evaluate(fault_t *f, const fault_input_t *in);

uint32_t       fault_clear_blockers(const fault_t *f);   /* 0 = clearing allowed */
fault_status_t fault_clear(fault_t *f);

uint32_t     fault_latched_mask(const fault_t *f);
uint32_t     fault_present_mask(const fault_t *f);
fault_code_t fault_primary(const fault_t *f);         /* highest-priority latched code */

#ifdef __cplusplus
}
#endif

#endif /* P2_FAULT_H */
