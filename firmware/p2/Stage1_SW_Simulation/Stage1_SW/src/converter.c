/*
 * converter.c - OFF / SOFT_START / RUN / FAULT state machine. See converter.h.
 *
 * Implementation rules: float32 only, no heap, no global/static mutable state, no library calls
 * (isfinite is a compiler builtin macro).
 */
#include "converter.h"

#include <math.h>   /* isfinite() type-generic macro only */
#include <stddef.h>

#include "config.h"

static bool active_(conv_state_t s)
{
    return (s == CONV_STATE_SOFT_START) || (s == CONV_STATE_RUN);
}

static fault_arm_t arm_of_(conv_state_t s)
{
    switch (s) {
    case CONV_STATE_SOFT_START: return FAULT_ARM_SOFT_START;
    case CONV_STATE_RUN:        return FAULT_ARM_RUN;
    case CONV_STATE_OFF:
    case CONV_STATE_FAULT:
    default:                    return FAULT_ARM_OFF;
    }
}

static bool setpoint_valid_(float v)
{
    return isfinite(v) && (v >= P2_CFG_VSET_MIN_V) && (v <= P2_CFG_VSET_MAX_V);
}

static void safe_out_(conv_output_t *out, conv_state_t state)
{
    out->duty = 0.0f;
    out->pwm_enable = false;
    out->state = state;
    out->vref_v = 0.0f;
    out->cmd_result = CONV_CMD_NO_COMMAND;
    out->fault_latched = 0u;
    out->fault_primary = FAULT_NONE;
    out->clear_blockers = 0u;
}

conv_status_t converter_init(converter_t *c)
{
    if (c == NULL) {
        return CONV_ERR_NULL;
    }
    c->init_marker = 0u;
    c->state = CONV_STATE_OFF;
    c->vset_v = 0.0f;
    pi_params_t p;
    if ((pi_params_default(&p) != PI_OK) || (pi_init(&c->pi, &p) != PI_OK) ||
        (ramp_init(&c->ramp, P2_CFG_RAMP_RATE_V_PER_S, P2_CFG_CONTROL_PERIOD_S) != RAMP_OK) ||
        (fault_init(&c->fault) != FAULT_OK)) {
        return CONV_ERR_INIT;
    }
    c->init_marker = CONV_INIT_MARKER;
    return CONV_OK;
}

static conv_cmd_result_t do_start_(converter_t *c, const conv_input_t *in)
{
    if (c->state != CONV_STATE_OFF) {
        return CONV_CMD_REJ_STATE;
    }
    if (!setpoint_valid_(c->vset_v)) {
        return CONV_CMD_REJ_PARAM;
    }
    const float vin = in->meas.vin_v;   /* valid and finite: otherwise FAULT_MEAS above */
    if (!((vin >= P2_CFG_VIN_START_MIN_V) && (vin <= P2_CFG_VIN_START_MAX_V))) {
        return CONV_CMD_REJ_VIN;        /* checked first: VIN UV/OV is also a present condition */
    }
    if ((fault_latched_mask(&c->fault) != 0u) || (fault_present_mask(&c->fault) != 0u)) {
        return CONV_CMD_REJ_FAULT;
    }
    /* D6: every start from 0 V with integrator 0. */
    if ((pi_reset(&c->pi, 0.0f) != PI_OK) || (ramp_reset(&c->ramp, 0.0f) != RAMP_OK) ||
        (ramp_set_target(&c->ramp, c->vset_v) != RAMP_OK)) {
        return CONV_CMD_REJ_PARAM;   /* unreachable with an initialized object */
    }
    c->state = CONV_STATE_SOFT_START;
    return CONV_CMD_ACCEPTED;
}

static conv_cmd_result_t do_command_(converter_t *c, const conv_input_t *in, const conv_cmd_t *cmd)
{
    if (cmd == NULL) {
        return CONV_CMD_NO_COMMAND;
    }
    switch (cmd->type) {
    case CONV_CMD_NONE:
        return CONV_CMD_NO_COMMAND;
    case CONV_CMD_START:
        return do_start_(c, in);
    case CONV_CMD_STOP:
        if (c->state == CONV_STATE_FAULT) {
            return CONV_CMD_REJ_STATE;
        }
        c->state = CONV_STATE_OFF;
        return CONV_CMD_ACCEPTED;
    case CONV_CMD_CLEAR:
        if (c->state != CONV_STATE_FAULT) {
            return CONV_CMD_REJ_STATE;
        }
        if (fault_clear(&c->fault) != FAULT_OK) {
            return CONV_CMD_REJ_UNSAFE;
        }
        c->state = CONV_STATE_OFF;
        return CONV_CMD_ACCEPTED;
    case CONV_CMD_SET_VREF:
        if (!setpoint_valid_(cmd->vref_v)) {
            return CONV_CMD_REJ_PARAM;
        }
        c->vset_v = cmd->vref_v;
        if (active_(c->state) && (ramp_set_target(&c->ramp, cmd->vref_v) != RAMP_OK)) {
            return CONV_CMD_REJ_PARAM;   /* unreachable: same range as ramp_set_target */
        }
        return CONV_CMD_ACCEPTED;
    default:
        return CONV_CMD_REJ_PARAM;
    }
}

conv_status_t converter_step(converter_t *c, const conv_input_t *in, const conv_cmd_t *cmd,
                             conv_output_t *out)
{
    if (c == NULL) {
        if (out != NULL) {
            safe_out_(out, CONV_STATE_FAULT);
        }
        return CONV_ERR_NULL;
    }
    if (c->init_marker != CONV_INIT_MARKER) {
        if (out != NULL) {
            safe_out_(out, CONV_STATE_OFF);
        }
        return CONV_ERR_NOT_INIT;
    }

    conv_status_t status = CONV_OK;

    /* 1-2: faults on this sample; any latched fault shuts down immediately. */
    if ((in == NULL) || (out == NULL)) {
        (void)fault_evaluate(&c->fault, NULL);    /* latches FAULT_INPUT */
        status = CONV_ERR_NULL;
    } else {
        const fault_input_t fin = {
            .meas_status = in->meas_status,
            .meas = in->meas,
            .vref_v = active_(c->state) ? c->ramp.value_v : 0.0f,
            .arm = arm_of_(c->state),
            .hw_comp_active = in->hw_comp_active,
            .hw_break_latched = in->hw_break_latched,
        };
        (void)fault_evaluate(&c->fault, &fin);
    }
    if (fault_latched_mask(&c->fault) != 0u) {
        c->state = CONV_STATE_FAULT;
    }
    if (status != CONV_OK) {
        if (out != NULL) {
            safe_out_(out, c->state);
            out->fault_latched = fault_latched_mask(&c->fault);
            out->fault_primary = fault_primary(&c->fault);
            out->clear_blockers = fault_clear_blockers(&c->fault);
        }
        return status;
    }

    /* 3: command. */
    const conv_cmd_result_t res = do_command_(c, in, cmd);

    /* 4: reference and control. */
    float duty = 0.0f;
    float vref = 0.0f;
    if (active_(c->state)) {
        vref = ramp_step(&c->ramp);
        duty = pi_step(&c->pi, vref - in->meas.vout_load_v);
        if (!isfinite(duty) || (duty < 0.0f)) {
            duty = 0.0f;
        } else if (duty > P2_CFG_DUTY_MAX) {
            duty = P2_CFG_DUTY_MAX;
        }
        if ((c->state == CONV_STATE_SOFT_START) && ramp_at_target(&c->ramp)) {
            c->state = CONV_STATE_RUN;
        }
    }

    /* 5: outputs. */
    safe_out_(out, c->state);
    if (active_(c->state)) {
        out->duty = duty;
        out->pwm_enable = true;
        out->vref_v = vref;
    }
    out->cmd_result = res;
    out->fault_latched = fault_latched_mask(&c->fault);
    out->fault_primary = fault_primary(&c->fault);
    out->clear_blockers = fault_clear_blockers(&c->fault);
    return CONV_OK;
}
