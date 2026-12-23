/*
 * converter.h - converter state machine: integrates measurement validity, fault, ramp and PI into
 *               one 10 kHz control step (OFF / SOFT_START / RUN / FAULT).
 *
 * Portable, hardware-independent C11 (float32 only, no heap, no global state, no libc calls).
 * The caller (PC test/simulation now, STM32 control ISR in Stage 2) converts the ADC sample with
 * the meas module, then calls converter_step() once per control period with:
 *   - the measurement and its status, and the simulated/real hardware OC inputs (conv_input_t),
 *   - at most one command (conv_cmd_t, or NULL for none).
 * It returns the Q1 conduction duty (0 .. P2_CFG_DUTY_MAX) and a separate PWM-enable flag. The
 * duty is the MOSFET conduction duty, never the MCU pin high-time (correction 3); the future PWM
 * driver maps it to TIM1 CCR1. In OFF and FAULT: duty = 0.0f and pwm_enable = false, always.
 *
 * Order inside converter_step():
 *   1. fault_evaluate() on this sample (arming from the state at entry; vref = present ramp value)
 *   2. any latched fault -> FAULT immediately (from any state), PI and ramp not executed
 *   3. command processing (decisions use the fault state of THIS sample)
 *   4. SOFT_START / RUN: ramp_step(), pi_step(vref - vout_load_v), SOFT_START -> RUN at target
 *   5. outputs
 *   Faults are evaluated before the command so that START and CLEAR are judged on the newest
 *   sample, and a fault on the same sample always wins over a command.
 *
 * States and transitions:
 *   OFF         duty 0, PWM off.  START (accepted) -> SOFT_START.  Any latched fault -> FAULT.
 *   SOFT_START  ramp from 0 V to the setpoint at 40 V/s, PI on the corrected load voltage.
 *               Reaches the target -> RUN.  STOP -> OFF.  Fault -> FAULT.
 *   RUN         PI regulation; SET_VREF is slew-limited through the ramp (D5).
 *               STOP -> OFF.  Fault -> FAULT.
 *   FAULT       duty 0, PWM off, fault latched.  CLEAR (accepted) -> OFF, never to RUN.
 *               A separate START is needed afterwards.
 *
 * Commands (result reported in conv_output_t.cmd_result):
 *   START     accepted only in OFF, with: setpoint set (SET_VREF, 2..8 V); no latched fault and
 *             no present fault condition on this sample (includes a valid measurement and COMP1
 *             low); P2_CFG_VIN_START_MIN_V <= vin <= P2_CFG_VIN_START_MAX_V (10.5..13.5 V).
 *             Effect: PI integrator = 0 and ramp = 0 V (D6), ramp target = setpoint, first ramp
 *             and PI step executed on the same tick.
 *   STOP      SOFT_START/RUN -> OFF (accepted); OFF: accepted, no effect; FAULT: rejected (STOP
 *             never clears a fault).
 *   CLEAR     accepted only in FAULT and only when fault_clear_blockers() == 0 (D7: no condition
 *             present, valid measurement, current < 0.1 A, COMP1 low, break flag cleared by the
 *             hardware layer) -> OFF. Otherwise rejected, state unchanged.
 *   SET_VREF  2..8 V accepted in every state and stored as the setpoint; in SOFT_START/RUN it
 *             also becomes the ramp target (slew-limited, D5). Out of range / non-finite:
 *             rejected, setpoint unchanged.
 *   The setpoint is unset (0 V) after converter_init(), so START needs a prior SET_VREF.
 *
 * Fail-safe behaviour:
 *   - input NULL: the fault module latches FAULT_INPUT -> FAULT (status CONV_ERR_NULL);
 *   - output NULL: same, so a caller that cannot receive the duty ends up in FAULT;
 *   - not-initialized object: CONV_ERR_NOT_INIT, out (if given) = duty 0, PWM off, state OFF;
 *   - the duty passed out is additionally limited to [0, P2_CFG_DUTY_MAX].
 *
 * Concurrency boundary (Stage 2, ARCHITECTURE correction 1): converter_step() and the converter
 * object belong to the control ISR only. Commands from UART/button (main context) must reach the
 * ISR through a single-slot mailbox with atomic hand-over (C11 atomics or a PRIMASK critical
 * section around a {type, value} copy); the ISR takes at most one command per tick and passes it
 * here. The command result is reported back the same way. Stage 1 passes the command as a plain
 * argument, which is deterministic and needs no shared state.
 */
#ifndef P2_CONVERTER_H
#define P2_CONVERTER_H

#include <stdbool.h>
#include <stdint.h>

#include "fault.h"
#include "meas.h"
#include "pi.h"
#include "ramp.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CONV_STATE_OFF = 0,
    CONV_STATE_SOFT_START = 1,
    CONV_STATE_RUN = 2,
    CONV_STATE_FAULT = 3
} conv_state_t;

typedef enum {
    CONV_CMD_NONE = 0,
    CONV_CMD_START = 1,
    CONV_CMD_STOP = 2,
    CONV_CMD_CLEAR = 3,
    CONV_CMD_SET_VREF = 4
} conv_cmd_type_t;

typedef struct {
    conv_cmd_type_t type;
    float           vref_v;     /* SET_VREF only */
} conv_cmd_t;

typedef enum {
    CONV_CMD_NO_COMMAND = 0,    /* no command this tick                                   */
    CONV_CMD_ACCEPTED = 1,
    CONV_CMD_REJ_STATE = 2,     /* not allowed in the present state                       */
    CONV_CMD_REJ_PARAM = 3,     /* setpoint invalid / not set, or unknown command         */
    CONV_CMD_REJ_VIN = 4,       /* START: input voltage outside 10.5 .. 13.5 V            */
    CONV_CMD_REJ_FAULT = 5,     /* START: fault latched or condition present              */
    CONV_CMD_REJ_UNSAFE = 6     /* CLEAR: D7 conditions not met (see clear_blockers)      */
} conv_cmd_result_t;

typedef struct {
    meas_status_t meas_status;  /* from meas_from_adc / meas_from_physical */
    meas_t        meas;
    bool          hw_comp_active;     /* live COMP1 level            */
    bool          hw_break_latched;   /* TIM1 break flag              */
} conv_input_t;

typedef struct {
    float             duty;           /* Q1 conduction duty, 0 .. 0.80; 0 unless pwm_enable */
    bool              pwm_enable;
    conv_state_t      state;          /* state after this step */
    float             vref_v;         /* ramp reference used this step (0 in OFF/FAULT) */
    conv_cmd_result_t cmd_result;
    uint32_t          fault_latched;  /* fault_latched_mask() */
    fault_code_t      fault_primary;
    uint32_t          clear_blockers; /* fault_clear_blockers() after this step */
} conv_output_t;

typedef enum {
    CONV_OK = 0,
    CONV_ERR_NULL = 1,
    CONV_ERR_NOT_INIT = 2,
    CONV_ERR_INIT = 3           /* a sub-module failed to initialize */
} conv_status_t;

typedef struct {
    conv_state_t state;
    float        vset_v;        /* stored setpoint, 0 = not set */
    pi_t         pi;
    ramp_t       ramp;
    fault_t      fault;
    uint32_t     init_marker;
} converter_t;

#define CONV_INIT_MARKER (0x434E5631u)   /* "CNV1" */

/* State OFF, setpoint unset, PI/ramp/fault initialized with the config.h defaults. */
conv_status_t converter_init(converter_t *c);

/* One control period. cmd may be NULL (no command). */
conv_status_t converter_step(converter_t *c, const conv_input_t *in, const conv_cmd_t *cmd,
                             conv_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* P2_CONVERTER_H */
