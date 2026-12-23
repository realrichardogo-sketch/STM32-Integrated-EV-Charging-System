/*
 * s4_ctrl.c - Stage 4 supervisor. See s4_ctrl.h.
 *
 * float32 only, no heap, no library calls (isfinite is a compiler builtin macro).
 *
 * Order inside s4_step() (one control sample):
 *   0. stop precedence: a pending stop (or a STOP / MODE OFF command) is executed on this tick; a
 *      different mailbox command on the same tick is consumed as PREEMPTED, not executed
 *   1. open-loop protection instance olf (same sample, before the converter)
 *   2. route at most one command to the converter; cl_ctrl_step() -> converter_step() exactly once
 *   3. internal STOP / converter bookkeeping
 *   4. stop
 *   5. the remaining command (results judged on this sample's fault state)
 *   6. any latched fault (converter | olf) ends the run, mode -> OFF, reported as FAULT
 *   7. run update (open-loop slew / timeout, bench interlock / timeout) and the PWM decision
 */
#include "s4_ctrl.h"

#include <math.h>    /* isfinite() macro only */
#include <stddef.h>

#include "board.h"
#include "config.h"
#include "s22_logic.h"

static bool active_(conv_state_t s)
{
    return (s == CONV_STATE_SOFT_START) || (s == CONV_STATE_RUN);
}

static bool cap_(const s4_ctrl_t *c, uint32_t cap)
{
    return (c->cfg.caps & cap) != 0u;
}

static uint32_t primary_of_(uint32_t mask)
{
    for (uint32_t code = 1u; code < FAULT_CODE_COUNT; ++code) {
        if ((mask & FAULT_BIT(code)) != 0u) {
            return code;
        }
    }
    return (uint32_t)FAULT_NONE;
}

static bool run_limit_ok_(uint32_t ticks)
{
    return (ticks > 0u) && (ticks <= S4_RUN_TICKS_LIMIT);
}

bool s4_config_valid(const s4_config_t *cfg)
{
    if (cfg == NULL) {
        return false;
    }
    if ((cfg->profile != S4_PROFILE_BENCH) && (cfg->profile != S4_PROFILE_INTEGRATION)) {
        return false;
    }
    const uint32_t caps = cfg->caps;
    if (((caps & ~S4_CAP_ALL) != 0u) || ((caps & S4_CAP_ADC_MONITOR) == 0u)) {
        return false;
    }
    if ((cfg->profile == S4_PROFILE_INTEGRATION) && ((caps & S4_CAP_BENCH_PWM) != 0u)) {
        return false;                        /* bench-only PWM never in the integration image */
    }
    if (((caps & S4_CAP_VSET_8V) != 0u) &&
        ((caps & (S4_CAP_OPEN_LOOP | S4_CAP_CLOSED_LOOP)) == 0u)) {
        return false;
    }
    if ((cfg->ol_duty_max_x1e4 < S4_OL_DUTY_MIN_X1E4) ||
        (cfg->ol_duty_max_x1e4 > S4_DUTY_LIMIT_X1E4)) {
        return false;
    }
    if (((caps & S4_CAP_VSET_8V) == 0u) && (cfg->ol_duty_max_x1e4 > S4_OL_DUTY_MAX_NO8V_X1E4)) {
        return false;
    }
    return run_limit_ok_(cfg->ol_max_run_ticks) && run_limit_ok_(cfg->bench_max_run_ticks);
}

conv_status_t s4_ctrl_init(s4_ctrl_t *c, const s4_config_t *cfg)
{
    if (c == NULL) {
        return CONV_ERR_NULL;
    }
    c->init_marker = 0u;
    c->olf_live = false;
    c->mode_sel = S4_MODE_OFF;
    c->run = false;
    c->pwm_on = false;
    c->duty_req_x1e4 = 0u;
    c->duty_applied_x1e4 = 0u;
    c->vset_req_mv = 0u;
    c->run_ticks = 0u;
    c->stop_reason = S4_STOP_NONE;
    c->output_losses = 0u;
    c->ol_timeouts = 0u;
    c->bench_timeouts = 0u;
    c->vin_interlock_exits = 0u;
    c->preempted = 0u;
    c->invariant_errors = 0u;
    if (!s4_config_valid(cfg)) {
        return CONV_ERR_INIT;
    }
    c->cfg = *cfg;
    if ((cl_ctrl_init(&c->cl) != CONV_OK) || (fault_init(&c->olf) != FAULT_OK)) {
        return CONV_ERR_INIT;
    }
    c->init_marker = S4_CTRL_INIT_MARKER;
    return CONV_OK;
}

bool s4_clear_reaches_converter(const s4_ctrl_t *c, const s4_cmd_t *cmd, bool stop)
{
    if ((c == NULL) || (c->init_marker != S4_CTRL_INIT_MARKER) || (cmd == NULL) || stop ||
        (cmd->type != S4_CMD_CLEAR) || (c->cl.conv.state != CONV_STATE_FAULT)) {
        return false;
    }
    if ((fault_latched_mask(&c->olf) != 0u) && (fault_clear_blockers(&c->olf) != 0u)) {
        return false;
    }
    return cl_ctrl_takes_cmd(&c->cl);
}

/* ---- helpers -------------------------------------------------------------------------------- */
static void out_init_(s4_out_t *o)
{
    o->action = CL_ACT_OFF;
    o->ccr = P2_CCR_OFF;
    o->src = S4_SRC_NONE;
    o->cl.action = CL_ACT_OFF;
    o->cl.ccr = P2_CCR_OFF;
    o->cl.mailbox_cmd_used = false;
    o->cl.internal_stop = false;
    o->cmd_done = false;
    o->cmd_result = S4_RES_NONE;
    o->cmd_detail = 0u;
    o->stop_done = false;
    o->conv.duty = 0.0f;
    o->conv.pwm_enable = false;
    o->conv.state = CONV_STATE_OFF;
    o->conv.vref_v = 0.0f;
    o->conv.cmd_result = CONV_CMD_NO_COMMAND;
    o->conv.fault_latched = 0u;
    o->conv.fault_primary = FAULT_NONE;
    o->conv.clear_blockers = 0u;
    o->conv_status = CONV_OK;
    o->mode_sel = S4_MODE_OFF;
    o->mode = S4_MODE_OFF;
    o->run = S4_RUN_IDLE;
    o->fault_latched = 0u;
    o->fault_present = 0u;
    o->fault_primary = (uint32_t)FAULT_NONE;
    o->clear_blockers = 0u;
    o->duty_req_x1e4 = 0u;
    o->duty_x1e4 = 0u;
    o->vset_req_mv = 0u;
    o->vref_v = 0.0f;
    o->stop_reason = S4_STOP_NONE;
    o->run_ticks = 0u;
}

/* Fields that the normal path sets only conditionally. Every other field of s4_out_t is written
 * unconditionally on the normal path (cl_ctrl_step() fills conv / cl; the telemetry view at the
 * end of s4_step() fills the rest), so the per-tick cost of a full clear is avoided there. */
static void out_tick_init_(s4_out_t *o)
{
    o->action = CL_ACT_OFF;
    o->ccr = P2_CCR_OFF;
    o->src = S4_SRC_NONE;
    o->cmd_done = false;
    o->cmd_result = S4_RES_NONE;
    o->cmd_detail = 0u;
    o->stop_done = false;
    o->duty_x1e4 = 0u;
}

static void final_(s4_out_t *o, uint32_t result, uint32_t detail)
{
    o->cmd_done = true;
    o->cmd_result = result;
    o->cmd_detail = detail;
}

/* Ends an open-loop / bench run. The reason is recorded only if a run was active. */
static void end_run_(s4_ctrl_t *c, uint32_t reason)
{
    if (c->run) {
        c->stop_reason = reason;
    }
    c->run = false;
    c->pwm_on = false;
    c->duty_applied_x1e4 = 0u;
}

static uint32_t cap_of_mode_(uint32_t mode)
{
    switch (mode) {
    case S4_MODE_ADC_MONITOR: return S4_CAP_ADC_MONITOR;
    case S4_MODE_OPEN_LOOP:   return S4_CAP_OPEN_LOOP;
    case S4_MODE_CLOSED_LOOP: return S4_CAP_CLOSED_LOOP;
    case S4_MODE_BENCH_PWM:   return S4_CAP_BENCH_PWM;
    default:                  return 0u;
    }
}

/* Closed-loop targets: exactly 2 V, 5 V, and 8 V only with the 8 V release. Returns 0.0f for an
 * argument that is not a target of this image. */
static float vset_of_(const s4_ctrl_t *c, uint32_t mv)
{
    switch (mv) {
    case S4_VSET_2V_MV: return 2.0f;
    case S4_VSET_5V_MV: return 5.0f;
    case S4_VSET_8V_MV: return cap_(c, S4_CAP_VSET_8V) ? 8.0f : 0.0f;
    default:            return 0.0f;
    }
}

static bool bench_duty_valid_(uint32_t x1e4)
{
    return (x1e4 == S4_BENCH_D10_X1E4) || (x1e4 == S4_BENCH_D50_X1E4) ||
           (x1e4 == S4_BENCH_D80_X1E4);
}

static float duty_of_(uint32_t x1e4)
{
    return (float)x1e4 / (float)S4_DUTY_FULL_X1E4;
}

/* Ideal open-loop output (applied duty x measured VIN), limited to the fault module's valid
 * reference range [0, P2_CFG_VSET_MAX_V]. Used only as the tracking-OV reference: never reported
 * or used as a measurement. */
static float ol_ideal_v_(uint32_t duty_x1e4, const conv_input_t *in)
{
    const float vin = in->meas.vin_v;
    if ((in->meas_status != MEAS_OK) || !isfinite(vin) || !(vin > 0.0f)) {
        return 0.0f;
    }
    const float v = duty_of_(duty_x1e4) * vin;
    if (!(v > 0.0f)) {
        return 0.0f;
    }
    return (v > P2_CFG_VSET_MAX_V) ? P2_CFG_VSET_MAX_V : v;
}

static uint32_t latched_(const s4_ctrl_t *c)
{
    return fault_latched_mask(&c->cl.conv.fault) | fault_latched_mask(&c->olf);
}

/* ---- commands that are not routed to the converter, or whose result needs the converter's ----- */
static void cmd_start_(s4_ctrl_t *c, const conv_input_t *in, const s4_aux_t *aux, s4_out_t *o,
                       bool routed, bool used, bool latched_in)
{
    const uint32_t latched = latched_(c);
    if (latched_in || (latched != 0u)) {
        final_(o, S4_RES_REJ_FAULT, latched);
        return;
    }
    const uint32_t present = fault_present_mask(&c->cl.conv.fault);
    switch (c->mode_sel) {
    case S4_MODE_CLOSED_LOOP:
        if (routed) {
            if (used) {
                final_(o, (uint32_t)o->conv.cmd_result,
                       (o->conv.cmd_result == CONV_CMD_REJ_FAULT) ? present : 0u);
            }                                   /* else deferred by an internal STOP */
        } else if (active_(c->cl.conv.state)) {
            final_(o, S4_RES_REJ_STATE, 0u);
        } else {
            final_(o, S4_RES_REJ_PARAM, 0u);    /* no target set in this mode selection */
        }
        return;
    case S4_MODE_OPEN_LOOP: {
        if (c->run) {
            final_(o, S4_RES_REJ_STATE, 0u);
            return;
        }
        if (c->duty_req_x1e4 == 0u) {
            final_(o, S4_RES_REJ_PARAM, 0u);
            return;
        }
        if (in->meas_status != MEAS_OK) {
            final_(o, S4_RES_REJ_FAULT, present);
            return;
        }
        const float vin = in->meas.vin_v;
        if (!((vin >= P2_CFG_VIN_START_MIN_V) && (vin <= P2_CFG_VIN_START_MAX_V))) {
            final_(o, S4_RES_REJ_VIN, 0u);
            return;
        }
        if (present != 0u) {
            final_(o, S4_RES_REJ_FAULT, present);
            return;
        }
        (void)fault_init(&c->olf);              /* fresh open-loop protection for this run */
        c->run = true;
        c->pwm_on = false;
        c->duty_applied_x1e4 = 0u;              /* slew from 0: no start-up step */
        c->run_ticks = 0u;
        c->stop_reason = S4_STOP_NONE;
        final_(o, S4_RES_ACCEPTED, 0u);
        return;
    }
    case S4_MODE_BENCH_PWM: {
        if (c->run) {
            final_(o, S4_RES_REJ_STATE, 0u);
            return;
        }
        if (c->duty_req_x1e4 == 0u) {
            final_(o, S4_RES_REJ_PARAM, 0u);
            return;
        }
        const s22_test_in_t ti = {
            .state = (uint32_t)c->cl.conv.state,
            .fault_latched = latched,
            .fault_present = present,
            .meas_ok = (in->meas_status == MEAS_OK),
            .iout_a = in->meas.iout_a,
            .comp1_high = in->hw_comp_active,
            .bif = in->hw_break_latched,
            .raw_vin = aux->raw_vin,
            .vrefp_v = aux->vrefp_v,
        };
        const uint32_t refuse = s22_test_entry_check(&ti);
        if (refuse != 0u) {
            final_(o, S4_RES_REJ_INTERLOCK, refuse);
            return;
        }
        c->run = true;
        c->pwm_on = false;
        c->duty_applied_x1e4 = c->duty_req_x1e4;   /* bench: fixed duty, bare board only */
        c->run_ticks = 0u;
        c->stop_reason = S4_STOP_NONE;
        final_(o, S4_RES_ACCEPTED, 0u);
        return;
    }
    case S4_MODE_OFF:
    case S4_MODE_ADC_MONITOR:
    default:
        final_(o, S4_RES_REJ_MODE, 0u);
        return;
    }
}

static void cmd_clear_(s4_ctrl_t *c, s4_out_t *o, bool routed, bool used, conv_state_t cs_in,
                       uint32_t olf_blk)
{
    const bool olf_latched = fault_latched_mask(&c->olf) != 0u;
    if (routed) {
        if (!used) {
            return;                              /* deferred by an internal STOP */
        }
        if (o->conv.cmd_result != CONV_CMD_ACCEPTED) {
            final_(o, (uint32_t)o->conv.cmd_result, o->conv.clear_blockers | olf_blk);
            return;
        }
        if (olf_latched && (fault_clear(&c->olf) != FAULT_OK)) {
            final_(o, S4_RES_REJ_UNSAFE, fault_clear_blockers(&c->olf));
            return;
        }
        c->mode_sel = S4_MODE_OFF;
        final_(o, S4_RES_ACCEPTED, 0u);
        return;
    }
    if (cs_in == CONV_STATE_FAULT) {
        final_(o, S4_RES_REJ_UNSAFE, o->conv.clear_blockers | olf_blk);   /* olf blocks */
        return;
    }
    if (olf_latched) {
        const uint32_t blk = o->conv.clear_blockers | olf_blk;
        if ((fault_latched_mask(&c->cl.conv.fault) != 0u) || (blk != 0u) ||
            (fault_clear(&c->olf) != FAULT_OK)) {
            final_(o, S4_RES_REJ_UNSAFE, blk | fault_clear_blockers(&c->olf));
            return;
        }
        c->mode_sel = S4_MODE_OFF;
        final_(o, S4_RES_ACCEPTED, 0u);
        return;
    }
    final_(o, S4_RES_REJ_STATE, 0u);             /* nothing latched */
}

static void cmd_set_vref_(s4_ctrl_t *c, const s4_cmd_t *cmd, s4_out_t *o, bool routed, bool used)
{
    if (c->mode_sel != S4_MODE_CLOSED_LOOP) {
        final_(o, S4_RES_REJ_MODE, 0u);
        return;
    }
    if ((cmd->arg == S4_VSET_8V_MV) && !cap_(c, S4_CAP_VSET_8V)) {
        final_(o, S4_RES_REJ_CAPABILITY, 0u);
        return;
    }
    if (!routed) {
        final_(o, S4_RES_REJ_PARAM, 0u);
        return;
    }
    if (!used) {
        return;                                  /* deferred by an internal STOP */
    }
    if (o->conv.cmd_result == CONV_CMD_ACCEPTED) {
        c->vset_req_mv = cmd->arg;
    }
    final_(o, (uint32_t)o->conv.cmd_result, 0u);
}

static void cmd_set_duty_(s4_ctrl_t *c, const s4_cmd_t *cmd, s4_out_t *o)
{
    if (c->mode_sel == S4_MODE_OPEN_LOOP) {
        if ((cmd->arg < S4_OL_DUTY_MIN_X1E4) || (cmd->arg > c->cfg.ol_duty_max_x1e4)) {
            final_(o, S4_RES_REJ_PARAM, c->cfg.ol_duty_max_x1e4);
            return;
        }
        c->duty_req_x1e4 = cmd->arg;             /* while running: new slew target */
        final_(o, S4_RES_ACCEPTED, 0u);
        return;
    }
    if (c->mode_sel == S4_MODE_BENCH_PWM) {
        if (c->run) {
            final_(o, S4_RES_REJ_STATE, 0u);
            return;
        }
        if (!bench_duty_valid_(cmd->arg)) {
            final_(o, S4_RES_REJ_PARAM, 0u);
            return;
        }
        c->duty_req_x1e4 = cmd->arg;
        final_(o, S4_RES_ACCEPTED, 0u);
        return;
    }
    final_(o, S4_RES_REJ_MODE, 0u);
}

static void cmd_mode_(s4_ctrl_t *c, const s4_cmd_t *cmd, s4_out_t *o)
{
    const uint32_t need = cap_of_mode_(cmd->arg);
    if (need == 0u) {
        final_(o, S4_RES_REJ_PARAM, 0u);         /* MODE OFF is handled as a stop */
        return;
    }
    if (!cap_(c, need)) {
        final_(o, S4_RES_REJ_CAPABILITY, c->cfg.caps);
        return;
    }
    const uint32_t latched = latched_(c);
    if (latched != 0u) {
        final_(o, S4_RES_REJ_FAULT, latched);
        return;
    }
    if ((c->mode_sel != S4_MODE_OFF) && (c->mode_sel != S4_MODE_ADC_MONITOR)) {
        final_(o, S4_RES_REJ_MODE, c->mode_sel); /* power modes change only through OFF */
        return;
    }
    if (c->run || active_(c->cl.conv.state)) {
        final_(o, S4_RES_REJ_STATE, 0u);
        return;
    }
    c->mode_sel = cmd->arg;
    c->duty_req_x1e4 = 0u;                       /* no inherited duty or target */
    c->duty_applied_x1e4 = 0u;
    c->vset_req_mv = 0u;
    c->run_ticks = 0u;
    final_(o, S4_RES_ACCEPTED, 0u);
}

/* ---- one tick ------------------------------------------------------------------------------- */
conv_status_t s4_step(s4_ctrl_t *c, const conv_input_t *in, const s4_aux_t *aux,
                      const s4_cmd_t *cmd, bool stop, s4_out_t *o)
{
    if (o == NULL) {
        if (c != NULL) {
            c->run = false;
            c->pwm_on = false;
        }
        return CONV_ERR_NULL;
    }
    if ((c == NULL) || (c->init_marker != S4_CTRL_INIT_MARKER) || (in == NULL) || (aux == NULL)) {
        out_init_(o);
        conv_status_t st = ((c == NULL) || (in == NULL) || (aux == NULL)) ? CONV_ERR_NULL
                                                                          : CONV_ERR_NOT_INIT;
        if (c != NULL) {
            c->run = false;
            c->pwm_on = false;
            if (c->init_marker == S4_CTRL_INIT_MARKER) {
                /* Initialized but called without input: the frozen converter latches
                 * FAULT_INPUT (fail-safe); the output stays off. */
                st = cl_ctrl_step(&c->cl, NULL, NULL, &o->conv, &o->cl);
                c->mode_sel = S4_MODE_OFF;
                o->fault_latched = latched_(c);
                o->fault_primary = primary_of_(o->fault_latched);
            }
        }
        if (st == CONV_OK) {
            st = CONV_ERR_NULL;
        }
        o->action = CL_ACT_OFF;
        o->ccr = P2_CCR_OFF;
        o->mode = S4_MODE_FAULT;
        if (cmd != NULL) {
            final_(o, S4_RES_NOT_EXECUTED, 0u);
        }
        o->stop_done = stop;
        return st;
    }

    out_tick_init_(o);
    const conv_state_t cs_in = c->cl.conv.state;
    const bool conv_active_in = active_(cs_in);
    const bool latched_in = latched_(c) != 0u;

    /* 0. Stop precedence. */
    bool do_stop = stop;
    const s4_cmd_t *ncmd = cmd;
    if ((ncmd != NULL) && ((ncmd->type == S4_CMD_STOP) ||
                           ((ncmd->type == S4_CMD_MODE) && (ncmd->arg == S4_MODE_OFF)))) {
        do_stop = true;
        final_(o, S4_RES_ACCEPTED, 0u);
        ncmd = NULL;
    } else if ((ncmd != NULL) && do_stop) {
        final_(o, S4_RES_PREEMPTED, 0u);
        c->preempted = c->preempted + 1u;
        ncmd = NULL;
    } else {
        /* no stop, or no command */
    }

    /* 1. Open-loop protection instance: evaluated while the open loop runs (armed as SOFT_START:
     *    VIN UV/OV and tracking OV against the ideal output) and while it holds a latched fault
     *    (fresh CLEAR blockers). Same sample as the converter. */
    const bool ol_running = c->run && (c->mode_sel == S4_MODE_OPEN_LOOP);
    const bool olf_latched_in = fault_latched_mask(&c->olf) != 0u;
    c->olf_live = ol_running || olf_latched_in;
    if (c->olf_live) {
        const fault_input_t fin = {
            .meas_status = in->meas_status,
            .meas = in->meas,
            .vref_v = ol_running ? ol_ideal_v_(c->duty_applied_x1e4, in) : 0.0f,
            .arm = ol_running ? FAULT_ARM_SOFT_START : FAULT_ARM_OFF,
            .hw_comp_active = in->hw_comp_active,
            .hw_break_latched = in->hw_break_latched,
        };
        (void)fault_evaluate(&c->olf, &fin);
    }
    const uint32_t olf_blk = c->olf_live ? fault_clear_blockers(&c->olf) : 0u;

    /* 2. Route at most one command to the converter; exactly one converter_step(). */
    conv_cmd_t ccmd = { CONV_CMD_NONE, 0.0f };
    bool routed = false;
    if (do_stop) {
        if (conv_active_in) {
            ccmd.type = CONV_CMD_STOP;
            routed = true;
        }
    } else if (ncmd != NULL) {
        switch (ncmd->type) {
        case S4_CMD_START:
            if ((c->mode_sel == S4_MODE_CLOSED_LOOP) && !latched_in && (c->vset_req_mv != 0u) &&
                (cs_in == CONV_STATE_OFF)) {
                ccmd.type = CONV_CMD_START;
                routed = true;
            }
            break;
        case S4_CMD_SET_VREF: {
            const float v = vset_of_(c, ncmd->arg);
            if ((c->mode_sel == S4_MODE_CLOSED_LOOP) && (v > 0.0f)) {
                ccmd.type = CONV_CMD_SET_VREF;
                ccmd.vref_v = v;
                routed = true;
            }
            break;
        }
        case S4_CMD_CLEAR:
            if ((cs_in == CONV_STATE_FAULT) && (!olf_latched_in || (olf_blk == 0u))) {
                ccmd.type = CONV_CMD_CLEAR;
                routed = true;
            }
            break;
        default:
            break;
        }
    } else {
        /* no command */
    }
    o->conv_status = cl_ctrl_step(&c->cl, in, routed ? &ccmd : NULL, &o->conv, &o->cl);
    const bool used = routed && o->cl.mailbox_cmd_used;

    /* 3. Converter bookkeeping: an internal STOP after an output loss ended the closed-loop run;
     *    a fault ended it (stop reason, step 6). */
    if (o->cl.internal_stop && (o->conv.state == CONV_STATE_OFF) &&
        (c->mode_sel == S4_MODE_CLOSED_LOOP)) {
        c->mode_sel = S4_MODE_OFF;
        c->stop_reason = S4_STOP_OUTPUT_LOST;
    }

    /* 4. Stop. */
    if (do_stop) {
        if (conv_active_in) {
            c->stop_reason = S4_STOP_CMD;
        }
        end_run_(c, S4_STOP_CMD);
        c->mode_sel = S4_MODE_OFF;
        o->stop_done = true;
    }

    /* 5. Remaining command. A command routed to the converter but held back by an internal STOP
     *    stays pending (no result); it is judged again, from scratch, on the next tick. */
    if ((ncmd != NULL) && routed && !used) {
        /* deferred */
    } else if (ncmd != NULL) {
        switch (ncmd->type) {
        case S4_CMD_START:
            cmd_start_(c, in, aux, o, routed, used, latched_in);
            break;
        case S4_CMD_CLEAR:
            cmd_clear_(c, o, routed, used, cs_in, olf_blk);
            break;
        case S4_CMD_SET_VREF:
            cmd_set_vref_(c, ncmd, o, routed, used);
            break;
        case S4_CMD_SET_DUTY:
            cmd_set_duty_(c, ncmd, o);
            break;
        case S4_CMD_MODE:
            cmd_mode_(c, ncmd, o);
            break;
        default:
            final_(o, S4_RES_UNKNOWN, 0u);
            break;
        }
    }

    /* 6. Any latched fault ends every run; the next run needs CLEAR, MODE and START. */
    const uint32_t olf_latched = fault_latched_mask(&c->olf);
    const uint32_t latched = fault_latched_mask(&c->cl.conv.fault) | olf_latched;
    if (latched != 0u) {
        if (conv_active_in && (o->conv.state == CONV_STATE_FAULT)) {
            c->stop_reason = S4_STOP_FAULT;
        }
        end_run_(c, S4_STOP_FAULT);
        c->mode_sel = S4_MODE_OFF;
    }

    /* 7. Run update and the PWM decision (one owner per tick). */
    if (c->run) {
        c->run_ticks = c->run_ticks + 1u;
        if (c->mode_sel == S4_MODE_OPEN_LOOP) {
            if (c->run_ticks > c->cfg.ol_max_run_ticks) {
                end_run_(c, S4_STOP_TIMEOUT);
                c->ol_timeouts = c->ol_timeouts + 1u;
                c->mode_sel = S4_MODE_OFF;
            } else {
                const uint32_t req = c->duty_req_x1e4;
                uint32_t a = c->duty_applied_x1e4;
                if (a < req) {
                    a = ((req - a) > S4_OL_SLEW_X1E4_PER_TICK) ? (a + S4_OL_SLEW_X1E4_PER_TICK) : req;
                } else if (a > req) {
                    a = ((a - req) > S4_OL_SLEW_X1E4_PER_TICK) ? (a - S4_OL_SLEW_X1E4_PER_TICK) : req;
                } else {
                    /* at the target */
                }
                c->duty_applied_x1e4 = a;
                o->src = S4_SRC_OL;
            }
        } else if (c->mode_sel == S4_MODE_BENCH_PWM) {
            if (s22_vin_present(aux->raw_vin, aux->vrefp_v)) {
                end_run_(c, S4_STOP_VIN_INTERLOCK);
                c->vin_interlock_exits = c->vin_interlock_exits + 1u;
                c->mode_sel = S4_MODE_OFF;
            } else if (c->run_ticks > c->cfg.bench_max_run_ticks) {
                end_run_(c, S4_STOP_TIMEOUT);
                c->bench_timeouts = c->bench_timeouts + 1u;
                c->mode_sel = S4_MODE_OFF;
            } else {
                o->src = S4_SRC_BENCH;
            }
        } else {
            end_run_(c, S4_STOP_CMD);            /* run without its mode: never expected */
            c->invariant_errors = c->invariant_errors + 1u;
        }
    }

    if ((o->src == S4_SRC_OL) || (o->src == S4_SRC_BENCH)) {
        o->ccr = s22_duty_to_ccr(duty_of_(c->duty_applied_x1e4));
        o->action = c->pwm_on ? CL_ACT_UPDATE : CL_ACT_ENABLE;
        o->duty_x1e4 = c->duty_applied_x1e4;
    } else if (o->cl.action != CL_ACT_OFF) {
        if (c->mode_sel == S4_MODE_CLOSED_LOOP) {
            o->action = o->cl.action;
            o->ccr = o->cl.ccr;
            o->src = S4_SRC_CL;
            o->duty_x1e4 = (uint32_t)(o->conv.duty * (float)S4_DUTY_FULL_X1E4 + 0.5f);
        } else {
            /* Converter active outside CLOSED_LOOP: never expected. Output stays off and the
             * converter receives an internal STOP on the next tick. */
            (void)cl_ctrl_output_result(&c->cl, &o->cl, false);
            c->invariant_errors = c->invariant_errors + 1u;
        }
    } else {
        c->pwm_on = false;
    }

    /* Telemetry view. */
    o->mode_sel = c->mode_sel;
    o->mode = (latched != 0u) ? S4_MODE_FAULT : c->mode_sel;
    if (o->src == S4_SRC_CL) {
        o->run = (o->conv.state == CONV_STATE_RUN) ? S4_RUN_STEADY : S4_RUN_RAMP;
    } else if (o->src == S4_SRC_OL) {
        o->run = (c->duty_applied_x1e4 == c->duty_req_x1e4) ? S4_RUN_STEADY : S4_RUN_RAMP;
    } else if (o->src == S4_SRC_BENCH) {
        o->run = S4_RUN_STEADY;
    } else {
        o->run = S4_RUN_IDLE;
    }
    o->fault_latched = latched;
    o->fault_present = fault_present_mask(&c->cl.conv.fault) |
                       (c->olf_live ? fault_present_mask(&c->olf) : 0u);
    o->fault_primary = primary_of_(latched);
    o->clear_blockers = o->conv.clear_blockers |
                        ((olf_latched != 0u) ? fault_clear_blockers(&c->olf) : 0u);
    o->duty_req_x1e4 = c->duty_req_x1e4;
    o->vset_req_mv = c->vset_req_mv;
    o->vref_v = o->conv.vref_v;
    o->stop_reason = c->stop_reason;
    o->run_ticks = c->run_ticks;
    return o->conv_status;
}

bool s4_output_result(s4_ctrl_t *c, s4_out_t *o, bool moe_set)
{
    if ((c == NULL) || (o == NULL)) {
        return true;
    }
    if (o->action == CL_ACT_OFF) {
        return false;
    }
    if (o->src == S4_SRC_CL) {
        const bool lost = cl_ctrl_output_result(&c->cl, &o->cl, moe_set);
        if (lost) {
            o->duty_x1e4 = 0u;
        }
        return lost;   /* the internal STOP on the next tick ends the run (stop reason there) */
    }
    if (moe_set) {
        c->pwm_on = true;
        return false;
    }
    end_run_(c, S4_STOP_OUTPUT_LOST);
    c->mode_sel = S4_MODE_OFF;
    c->output_losses = c->output_losses + 1u;
    o->duty_x1e4 = 0u;
    o->run = S4_RUN_IDLE;
    o->mode_sel = S4_MODE_OFF;
    if (o->mode != S4_MODE_FAULT) {
        o->mode = S4_MODE_OFF;
    }
    o->stop_reason = c->stop_reason;
    return true;
}
