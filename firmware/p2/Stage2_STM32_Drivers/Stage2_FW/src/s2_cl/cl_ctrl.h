/*
 * cl_ctrl.h - S2 closed-loop control tick: the frozen Stage 1 converter (converter_step(), PI,
 *             ramp, fault, meas) plus the decision of what the PWM driver must do on this tick.
 *
 * Pure C11, float32, no hardware access (host-tested in tests_host/test_cl.c). Owned by the
 * control ISR; not re-entrant. The ISR keeps all hardware access:
 *   1. builds conv_input_t: meas_from_adc() result and status, live COMP1 level, TIM1 BIF
 *      (three distinct inputs; an invalid sample goes to the converter, whose fault module
 *      latches FAULT_MEAS / FAULT_INPUT),
 *   2. cl_ctrl_step() with at most one mailbox command,
 *   3. applies the decision through the S2-2 PWM driver (s22_pwm.c),
 *   4. cl_ctrl_output_result() with the MOE state the driver reports.
 *
 * Decision rules (cl_decision_t.action):
 *   CL_ACT_OFF     converter status != CONV_OK, pwm_enable == false (OFF, FAULT), state not
 *                  SOFT_START/RUN, or a non-finite duty -> driver output_off (MOE = 0, CCR1 off).
 *   CL_ACT_ENABLE  first active tick: write CCR1, then s22_pwm_output_on() (refused by the driver
 *                  while BIF or COMP1 is active; fails closed on a MOE read-back timeout).
 *   CL_ACT_UPDATE  later active ticks: write CCR1 only (preload, next update event).
 *   CCR1 = s22_duty_to_ccr(out.duty): Q1 conduction duty -> PWM mode 2 compare value; the
 *   conversion stays in the S2-2 driver helper (duty 0 -> ARR + 1, no pulse).
 *
 * Output loss: if the driver could not set MOE (ENABLE) or MOE is no longer set (UPDATE: a
 * hardware break, B1 or the stall supervisor cleared it), the ISR turns the output off and
 * cl_ctrl_output_result() schedules an internal STOP. That STOP is passed to converter_step() on
 * the next tick in place of a mailbox command (the mailbox request then stays pending for one
 * more tick, so still at most one command per tick). After a hardware break the converter sees
 * BIF on the next sample and latches FAULT_HW_OC; converter_step() evaluates faults before the
 * command, so FAULT wins and that STOP is rejected (STOP never clears a fault). PWM is never
 * re-enabled without a new accepted START.
 */
#ifndef P2_CL_CTRL_H
#define P2_CL_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "converter.h"

typedef enum {
    CL_ACT_OFF = 0,
    CL_ACT_ENABLE = 1,
    CL_ACT_UPDATE = 2
} cl_action_t;

typedef struct {
    cl_action_t action;
    uint32_t    ccr;              /* CCR1 to write; P2_CCR_OFF for CL_ACT_OFF */
    bool        mailbox_cmd_used; /* false: the command was not consumed this tick */
    bool        internal_stop;    /* an internal STOP was passed this tick */
} cl_decision_t;

typedef struct {
    converter_t conv;             /* frozen Stage 1 controller instance */
    bool        pwm_on;           /* output enabled and MOE confirmed by the driver */
    bool        stop_pending;     /* internal STOP for the next tick */
    uint32_t    output_losses;    /* enable refused or MOE lost while active */
    uint32_t    init_marker;
} cl_ctrl_t;

#define CL_CTRL_INIT_MARKER (0x434C4331u)   /* "CLC1" */

/* converter_init() and the tick state. Returns its status; the object is unusable (every step
 * gives CL_ACT_OFF) unless CONV_OK. */
conv_status_t cl_ctrl_init(cl_ctrl_t *c);

/* One 10 kHz tick: converter_step() once, with the internal STOP or cmd (may be NULL). */
conv_status_t cl_ctrl_step(cl_ctrl_t *c, const conv_input_t *in, const conv_cmd_t *cmd,
                           conv_output_t *out, cl_decision_t *d);

/* True if a mailbox command passed to the next cl_ctrl_step() will be consumed (no internal
 * STOP takes its place). The ISR uses it to clear BIF for a CLEAR (S2-0 M5) only when that CLEAR
 * really reaches the converter on this tick. */
bool cl_ctrl_takes_cmd(const cl_ctrl_t *c);

/* After applying CL_ACT_ENABLE / CL_ACT_UPDATE: moe_set = driver MOE state. Returns true if the
 * ISR must turn the output off (enable failed or MOE lost). No effect for CL_ACT_OFF. */
bool cl_ctrl_output_result(cl_ctrl_t *c, const cl_decision_t *d, bool moe_set);

#endif /* P2_CL_CTRL_H */
