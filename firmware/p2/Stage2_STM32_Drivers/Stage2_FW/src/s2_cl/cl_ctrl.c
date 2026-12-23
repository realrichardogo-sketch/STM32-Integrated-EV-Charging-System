/*
 * cl_ctrl.c - S2 closed-loop control tick. See cl_ctrl.h.
 */
#include "cl_ctrl.h"

#include <math.h>    /* isfinite() macro only */
#include <stddef.h>

#include "board.h"   /* P2_CCR_OFF */
#include "s22_logic.h"

static void off_(cl_ctrl_t *c, cl_decision_t *d)
{
    d->action = CL_ACT_OFF;
    d->ccr = P2_CCR_OFF;
    if (c != NULL) {
        c->pwm_on = false;
    }
}

conv_status_t cl_ctrl_init(cl_ctrl_t *c)
{
    if (c == NULL) {
        return CONV_ERR_NULL;
    }
    c->init_marker = 0u;
    c->pwm_on = false;
    c->stop_pending = false;
    c->output_losses = 0u;
    const conv_status_t st = converter_init(&c->conv);
    if (st == CONV_OK) {
        c->init_marker = CL_CTRL_INIT_MARKER;
    }
    return st;
}

static bool active_state_(conv_state_t s)
{
    return (s == CONV_STATE_SOFT_START) || (s == CONV_STATE_RUN);
}

bool cl_ctrl_takes_cmd(const cl_ctrl_t *c)
{
    return (c != NULL) && !(c->stop_pending && active_state_(c->conv.state));
}

conv_status_t cl_ctrl_step(cl_ctrl_t *c, const conv_input_t *in, const conv_cmd_t *cmd,
                           conv_output_t *out, cl_decision_t *d)
{
    if (d == NULL) {
        return CONV_ERR_NULL;
    }
    d->mailbox_cmd_used = false;
    d->internal_stop = false;
    off_(NULL, d);
    if ((c == NULL) || (out == NULL)) {
        if (c != NULL) {
            c->pwm_on = false;
        }
        return CONV_ERR_NULL;
    }
    if (c->init_marker != CL_CTRL_INIT_MARKER) {
        c->pwm_on = false;
        (void)converter_step(&c->conv, in, NULL, out);   /* fills a safe output */
        return CONV_ERR_NOT_INIT;
    }

    /* An internal STOP only matters while the converter is active; in OFF it has no effect and
     * in FAULT it would be rejected (STOP never clears a fault). If a fault latches on this same
     * sample, converter_step() evaluates it first, so FAULT still wins and the STOP is rejected. */
    const conv_cmd_t stop = { CONV_CMD_STOP, 0.0f };
    const conv_cmd_t *pass = cmd;
    if (c->stop_pending) {
        c->stop_pending = false;
        if (active_state_(c->conv.state)) {
            pass = &stop;
            d->internal_stop = true;
        }
    }
    d->mailbox_cmd_used = (cmd != NULL) && !d->internal_stop;

    const conv_status_t st = converter_step(&c->conv, in, pass, out);
    if ((st != CONV_OK) || !out->pwm_enable || !active_state_(out->state) ||
        !isfinite(out->duty)) {
        off_(c, d);
        return st;
    }
    d->ccr = s22_duty_to_ccr(out->duty);
    d->action = c->pwm_on ? CL_ACT_UPDATE : CL_ACT_ENABLE;
    return st;
}

bool cl_ctrl_output_result(cl_ctrl_t *c, const cl_decision_t *d, bool moe_set)
{
    if ((c == NULL) || (d == NULL)) {
        return true;
    }
    if (d->action == CL_ACT_OFF) {
        return false;
    }
    if (moe_set) {
        c->pwm_on = true;
        return false;
    }
    c->pwm_on = false;
    c->stop_pending = true;
    c->output_losses = c->output_losses + 1u;
    return true;
}
