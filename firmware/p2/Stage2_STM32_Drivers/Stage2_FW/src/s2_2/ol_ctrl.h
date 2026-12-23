/*
 * ol_ctrl.h - S2-2 open-loop supervisor: the Stage 1 converter state machine (OFF / SOFT_START /
 *             RUN / FAULT) with the PI step replaced by a bounded feed-forward duty.
 *
 * Pure C11, float32, no hardware access (host-tested). Reuses the frozen Stage 1 modules:
 *   fault.c  - all software fault detection, persistence, latching and the D7 CLEAR blockers
 *   ramp.c   - the 40 V/s reference ramp (soft start and slew-limited setpoint changes, D5/D6)
 *   meas.h   - measurement types (the caller converts ADC counts with meas_from_adc())
 *   converter.h - command, result, state, input and output types (identical semantics)
 *
 * Rules: identical to converter_step() (Stage 1 converter.h), except step 4:
 *   converter: duty = PI(vref - vout_load_v)
 *   ol_ctrl:   duty = s22_ff_duty(vref, vin) = vref / vin, limited to [0, P2_CFG_DUTY_MAX]
 * So: faults are evaluated first on every sample; any latched fault forces FAULT on the same
 * sample (duty 0, PWM off); START only from OFF with a stored 2..8 V setpoint, VIN within
 * 10.5..13.5 V and no latched or present fault; STOP never clears a fault; CLEAR only in FAULT
 * when fault_clear_blockers() == 0; every start ramps from 0 V (D6).
 *
 * Open loop: the output follows the input-voltage ratio without regulation. Load, losses and
 * the diode drop make it read below the target. This supervisor is for Stage 4 open-loop tests
 * and is replaced by converter_step() in Stage 5. Not re-entrant; owned by the control ISR.
 */
#ifndef P2_OL_CTRL_H
#define P2_OL_CTRL_H

#include <stdint.h>

#include "converter.h"   /* conv_* types (header only; converter.c is not linked in S2-2) */
#include "fault.h"
#include "ramp.h"

typedef struct {
    conv_state_t state;
    float        vset_v;        /* stored setpoint, 0 = not set */
    ramp_t       ramp;
    fault_t      fault;
    uint32_t     init_marker;
} ol_ctrl_t;

#define OL_CTRL_INIT_MARKER (0x4F4C4331u)   /* "OLC1" */

conv_status_t ol_ctrl_init(ol_ctrl_t *c);

/* One control period. cmd may be NULL. Same contract as converter_step(). */
conv_status_t ol_ctrl_step(ol_ctrl_t *c, const conv_input_t *in, const conv_cmd_t *cmd,
                           conv_output_t *out);

#endif /* P2_OL_CTRL_H */
