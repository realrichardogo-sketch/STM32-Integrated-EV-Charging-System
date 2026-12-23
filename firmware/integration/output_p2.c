/* output_p2.c - see output_p2.h */
#include "output_p2.h"

#include <stddef.h>
#include <string.h>

#include "protocol/gbt_codec.h"
#include "s4_config.h"           /* Project 2: S4_CMD_*, S4_RES_*, S4_MODE_*, S4_RUN_* */

#define CONV_STATE_OFF_   (0u)   /* Stage 1 conv_state_t (converter.h), kept numeric here */
#define CONV_STATE_RUN_   (2u)
#define CONV_STATE_FAULT_ (3u)

static void ev_(output_if_backend_t *a, uint16_t type, uint16_t prev, uint16_t next, uint32_t arg)
{
    if (a->event != NULL) {
        a->event(a->ev_ctx, type, prev, next, arg);
    }
}

static void set_state_(output_if_backend_t *a, uint8_t st)
{
    if (a->state != st) {
        ev_(a, P3_EV_AD_STATE, a->state, st, a->faults);
        a->state = st;
        a->state_t_ms = a->now_ms;
    }
}

static bool active_(const output_if_backend_t *a)
{
    return (a->state == P3_AD_REQUESTED) || (a->state == P3_AD_STARTING) || (a->state == P3_AD_RUNNING);
}

static bool elapsed_ge_(uint32_t now, uint32_t t0, uint32_t ms)
{
    return (uint32_t)(now - t0) >= ms;
}

uint32_t p3_round_to_100(int32_t v)
{
    if (v <= 0) {
        return 0u;
    }
    const uint32_t u = (uint32_t)v;
    return ((u / 100u) + (((u % 100u) >= 50u) ? 1u : 0u)) * 100u;
}

bool p3_voltage_allowed(uint32_t vmask, uint32_t mv)
{
    switch (mv) {
    case P3_VSET_2V_MV: return (vmask & P3_VMASK_2V) != 0u;
    case P3_VSET_5V_MV: return (vmask & P3_VMASK_5V) != 0u;
    case P3_VSET_8V_MV: return (vmask & P3_VMASK_8V) != 0u;
    default:            return false;
    }
}

uint32_t p3_ilim_min_ma(uint32_t mv)
{
    switch (mv) {
    case P3_VSET_2V_MV: return P3_ILIM_MIN_2V_MA;
    case P3_VSET_5V_MV: return P3_ILIM_MIN_5V_MA;
    case P3_VSET_8V_MV: return P3_ILIM_MIN_8V_MA;
    default:            return 0u;
    }
}

const char *p3_ad_state_name(uint32_t st)
{
    static const char *const n[] = { "OFF", "REQUESTED", "STARTING", "RUNNING", "STOPPING", "FAULT" };
    return (st < 6u) ? n[st] : "?";
}

const char *p3_ref_name(uint32_t ref)
{
    static const char *const n[] = { "NONE", "NOT_ARMED", "LATCHED", "VOLTAGE", "CLAMPED", "MODE_CC",
                                     "CURRENT", "MEAS", "CONV_FAULT", "BUSY", "ARM_LIMIT", "NO_BCL" };
    return (ref < 12u) ? n[ref] : "?";
}

bool p3_out_meas_fresh(const output_if_backend_t *a, uint32_t now_ms, uint32_t max_age_ms)
{
    return (a->meas.valid != 0u) && (a->meas.seq != 0u) && ((uint32_t)(now_ms - a->meas.t_ms) <= max_age_ms);
}

void p3_out_disarm(output_if_backend_t *a, uint32_t reason)
{
    if (a->armed != 0u) {
        a->armed = 0u;
        ev_(a, P3_EV_DISARM, 0u, (uint16_t)reason, a->arm_max_mv);
    }
    a->started = 0u;
}

/* Output off now; drop every queued request (the request already in the ISR slot, if any, is
 * preempted by the stop channel, which the ISR executes first). */
static void stop_output_(output_if_backend_t *a)
{
    a->ops.stop_now(a->ops.ctx);
    a->tx_step = P3_TX_NONE;
    a->ilim_over = 0u;
}

static void fault_(output_if_backend_t *a, uint32_t bit, uint32_t detail)
{
    if ((a->faults & bit) != 0u) {
        return;
    }
    const bool was_active = active_(a);
    a->faults |= bit;
    a->fault_detail = detail;
    a->fault_events++;
    stop_output_(a);
    ev_(a, P3_EV_AD_FAULT, 0u, (uint16_t)bit, detail);
    if (was_active || (a->armed != 0u) || (a->started != 0u)) {
        a->stop_req = 1u;
        a->stop_req_reason = GBT_STOP_REASON_FAULT;
    }
    p3_out_disarm(a, P3_DISARM_FAULT);
    set_state_(a, P3_AD_FAULT);
}

static void refuse_(output_if_backend_t *a, uint8_t ref, uint32_t mv)
{
    a->last_refusal = ref;
    a->refusals++;
    ev_(a, P3_EV_AD_REFUSE, 0u, ref, mv);
}

/* ---- ND-1 sink -------------------------------------------------------------------------------- */
static uint8_t validate_(const output_if_backend_t *a, const gbt_output_cmd_t *cmd)
{
    if ((a->faults != 0u) || (a->state == P3_AD_FAULT)) {
        return P3_REF_LATCHED;
    }
    if ((a->meas.fault_latched != 0u) || (a->meas.mode == S4_MODE_FAULT)) {
        return P3_REF_CONV_FAULT;
    }
    if (a->armed == 0u) {
        return P3_REF_NOT_ARMED;
    }
    if (!p3_voltage_allowed(a->vmask, cmd->voltage_mv)) {
        return P3_REF_VOLTAGE;
    }
    if (cmd->voltage_mv > a->arm_max_mv) {
        return P3_REF_ARM_LIMIT;
    }
    if (a->node == NULL) {
        return P3_REF_NO_BCL;
    }
    /* Cross-check against the BCL as decoded by Project 1 (the command is derived from it). */
    const gbt_bcl_t *bcl = &a->node->s.bcl;
    uint32_t bcl_ma = 0u;
    if (bcl->mode != GBT_BCL_MODE_CV) {
        return P3_REF_MODE_CC;
    }
    if (gbt_voltage_0p1v_raw_to_mv(bcl->voltage_demand_raw) != cmd->voltage_mv) {
        return P3_REF_CLAMPED;
    }
    if ((gbt_current_raw_to_magnitude_ma(bcl->current_demand_raw, &bcl_ma) != GBT_CODEC_OK) ||
        (cmd->current_ma > bcl_ma)) {
        return P3_REF_CLAMPED;   /* raised above the request: never allowed */
    }
    const uint32_t imin = p3_ilim_min_ma(cmd->voltage_mv);
    if ((imin == 0u) || (cmd->current_ma < imin)) {
        return P3_REF_CURRENT;
    }
    if (!p3_out_meas_fresh(a, a->now_ms, P3_MEAS_STALE_MS) || (a->meas.isr_stall != 0u)) {
        return P3_REF_MEAS;
    }
    return P3_REF_NONE;
}

static gbt_hal_status_t sink_apply_(void *ctx, const gbt_output_cmd_t *cmd)
{
    output_if_backend_t *a = (output_if_backend_t *)ctx;
    a->applies++;
    ev_(a, P3_EV_OUT_CMD, cmd->enabled, (uint16_t)(cmd->voltage_mv / 100u), cmd->current_ma);

    if (cmd->enabled == 0u) {
        const bool was = active_(a) || (a->state == P3_AD_STOPPING);
        if (was || (a->meas.moe != 0u)) {
            stop_output_(a);
            a->stops++;
        }
        if (active_(a)) {
            set_state_(a, P3_AD_STOPPING);
        }
        if (was || (a->started != 0u)) {
            p3_out_disarm(a, P3_DISARM_P1_STOP);
        }
        return GBT_HAL_OK;   /* MOE is off when this returns */
    }

    const uint8_t ref = validate_(a, cmd);
    if (ref != P3_REF_NONE) {
        refuse_(a, ref, cmd->voltage_mv);
        if (active_(a)) {
            stop_output_(a);
            set_state_(a, P3_AD_STOPPING);
        }
        return (ref == P3_REF_VOLTAGE || ref == P3_REF_CURRENT || ref == P3_REF_MODE_CC ||
                ref == P3_REF_CLAMPED) ? GBT_HAL_E_PARAM : GBT_HAL_E_STATE;
    }

    if (active_(a)) {
        if (cmd->voltage_mv == a->target_mv) {
            a->ilim_ma = cmd->current_ma;       /* same target: never restart the soft start */
            return GBT_HAL_OK;
        }
        if ((a->state == P3_AD_RUNNING) && (a->tx_step == P3_TX_NONE) && (a->tx_posted == 0u)) {
            a->target_mv = cmd->voltage_mv;     /* allowlisted change: SET_VREF, ramped by P2 */
            a->ilim_ma = cmd->current_ma;
            a->tx_step = P3_TX_VREF_ONLY;
            return GBT_HAL_OK;
        }
        refuse_(a, P3_REF_BUSY, cmd->voltage_mv);
        return GBT_HAL_E_STATE;
    }
    if ((a->state != P3_AD_OFF) || (a->tx_step != P3_TX_NONE) || (a->tx_posted != 0u)) {
        refuse_(a, P3_REF_BUSY, cmd->voltage_mv);
        return GBT_HAL_E_STATE;
    }
    a->target_mv = cmd->voltage_mv;
    a->ilim_ma = cmd->current_ma;
    a->tx_step = P3_TX_MODE;
    a->started = 1u;
    a->starts++;
    set_state_(a, P3_AD_REQUESTED);
    return GBT_HAL_OK;   /* validated and queued (state REQUESTED), not running */
}

static gbt_hal_status_t sink_feedback_(void *ctx, gbt_output_fb_t *fb)
{
    const output_if_backend_t *a = (const output_if_backend_t *)ctx;
    memset(fb, 0, sizeof *fb);
    fb->t_ms = a->meas.t_ms;                    /* measurement time, never the read time */
    if (!p3_out_meas_fresh(a, a->now_ms, P3_FB_MAX_AGE_MS) || (a->meas.isr_stall != 0u)) {
        fb->valid = 0u;                         /* Project 1 then reports 0 V / 0 A (SAF-5) */
        return GBT_HAL_OK;
    }
    fb->valid = 1u;
    fb->voltage_mv = p3_round_to_100(a->meas.vout_mv);
    fb->current_ma = p3_round_to_100(a->meas.iout_ma);
    return GBT_HAL_OK;
}

gbt_hal_status_t output_if_make_sink(output_if_backend_t *backend, gbt_output_sink_t *sink)
{
    if ((backend == NULL) || (sink == NULL)) {
        return GBT_HAL_E_PARAM;
    }
    sink->apply = sink_apply_;
    sink->feedback = sink_feedback_;
    sink->ctx = backend;
    return GBT_HAL_OK;
}

/* ---- Control ------------------------------------------------------------------------------- */
void p3_out_init(output_if_backend_t *a, const p3_conv_ops_t *ops, uint32_t vmask,
                 p3_event_fn event, void *ev_ctx)
{
    memset(a, 0, sizeof *a);
    a->ops = *ops;
    a->vmask = vmask;
    a->event = event;
    a->ev_ctx = ev_ctx;
    a->state = P3_AD_OFF;
}

void p3_out_set_node(output_if_backend_t *a, const gbt_node_t *node) { a->node = node; }
void p3_out_set_now(output_if_backend_t *a, uint32_t now_ms) { a->now_ms = now_ms; }
void p3_out_set_meas(output_if_backend_t *a, const p3_meas_t *m) { a->meas = *m; }

static void issue_(output_if_backend_t *a)
{
    uint32_t type = S4_CMD_NONE;
    uint32_t arg = 0u;
    switch (a->tx_step) {
    case P3_TX_MODE:      type = S4_CMD_MODE;     arg = S4_MODE_CLOSED_LOOP; break;
    case P3_TX_VREF:
    case P3_TX_VREF_ONLY: type = S4_CMD_SET_VREF; arg = a->target_mv;        break;
    case P3_TX_START:     type = S4_CMD_START;                               break;
    case P3_TX_CLEAR:     type = S4_CMD_CLEAR;                               break;
    default:              return;
    }
    if (a->ops.post(a->ops.ctx, type, arg)) {
        a->tx_posted = 1u;
        a->tx_cmd = type;
        a->tx_t_ms = a->now_ms;
    }
    /* slot busy: retried on the next pass (bounded by the REQUESTED timeout) */
}

static void on_result_(output_if_backend_t *a, uint32_t res, uint32_t detail)
{
    a->last_conv_cmd = a->tx_cmd;
    a->last_conv_result = res;
    a->last_conv_detail = detail;
    ev_(a, P3_EV_CONV_REQ, (uint16_t)a->tx_cmd, (uint16_t)res, detail);
    const uint8_t step = a->tx_step;

    if (step == P3_TX_CLEAR) {
        a->tx_step = P3_TX_NONE;
        a->clear_pending = 0u;
        if (res == S4_RES_ACCEPTED) {
            a->faults = 0u;
            a->fault_detail = 0u;
            a->clear_result = P3_RES_OK;
            set_state_(a, P3_AD_OFF);
        } else {
            a->clear_result = P3_RES_FAULT;
        }
        ev_(a, P3_EV_CLEAR, 0u, (uint16_t)a->clear_result, res);
        return;
    }
    if (step == P3_TX_NONE) {
        return;   /* request of a cancelled transaction (stop won): ignore its result */
    }
    if (res != S4_RES_ACCEPTED) {
        fault_(a, P3_FLT_CONV_REJECT, (a->tx_cmd << 8) | res);
        return;
    }
    switch (step) {
    case P3_TX_MODE:  a->tx_step = P3_TX_VREF;  break;
    case P3_TX_VREF:  a->tx_step = P3_TX_START; break;
    case P3_TX_START:
        a->tx_step = P3_TX_NONE;
        a->start_ack_ms = a->now_ms;
        set_state_(a, P3_AD_STARTING);
        break;
    case P3_TX_VREF_ONLY: a->tx_step = P3_TX_NONE; break;
    default: break;
    }
}

void p3_out_poll(output_if_backend_t *a, uint32_t now_ms, const p3_link_t *link)
{
    a->now_ms = now_ms;
    const p3_meas_t *m = &a->meas;

    /* 1. Finish the request in flight. */
    if (a->tx_posted != 0u) {
        uint32_t res = 0u;
        uint32_t det = 0u;
        if (a->ops.poll(a->ops.ctx, &res, &det)) {
            a->tx_posted = 0u;
            on_result_(a, res, det);
        } else if (elapsed_ge_(now_ms, a->tx_t_ms, P3_REQ_TIMEOUT_MS)) {
            a->tx_posted = 0u;
            on_result_(a, S4_RES_NOT_EXECUTED, 0u);
        } else {
            /* still in flight */
        }
    }
    /* 2. Issue the next request of the transaction. */
    if ((a->tx_posted == 0u) && (a->tx_step != P3_TX_NONE)) {
        issue_(a);
    }

    /* 3. Supervision. */
    const bool fresh = p3_out_meas_fresh(a, now_ms, P3_MEAS_STALE_MS);
    if ((m->isr_stall != 0u) && (active_(a) || (a->state == P3_AD_STOPPING))) {
        fault_(a, P3_FLT_ISR_STALL, 0u);
    }
    if (active_(a)) {
        if (!fresh) {
            fault_(a, P3_FLT_MEAS_STALE, (uint32_t)(now_ms - m->t_ms));
        } else if ((m->fault_latched != 0u) || (m->mode == S4_MODE_FAULT)) {
            fault_(a, P3_FLT_CONV_FAULT, (m->fault_latched << 8) | (m->fault_primary & 0xFFu));
        } else if ((link != NULL) && (link->bus_off != 0u)) {
            fault_(a, P3_FLT_BUS_OFF, 0u);
        } else if ((link != NULL) && (link->bcl_seen != 0u) &&
                   elapsed_ge_(now_ms, link->last_bcl_ms, P3_COMM_LOSS_MS)) {
            fault_(a, P3_FLT_COMM_LOSS, (uint32_t)(now_ms - link->last_bcl_ms));
        } else {
            /* healthy inputs: state-specific checks below */
        }
    }
    const bool post_ack = ((int32_t)(m->t_ms - a->start_ack_ms) > 0) &&
                          elapsed_ge_(now_ms, a->start_ack_ms, P3_START_GRACE_MS);
    /* The demand can change WITHOUT a new Project 1 command (P1 clamps a BCL above the CML maximum
     * to the same value as before, so no new seq reaches apply()). Re-validate the decoded BCL on
     * every pass while active: anything the active target no longer satisfies stops the output. */
    if (active_(a) && (a->faults == 0u) && (a->node != NULL)) {
        const gbt_bcl_t *bcl = &a->node->s.bcl;
        uint32_t bcl_ma = 0u;
        uint8_t ref = P3_REF_NONE;
        if (bcl->mode != GBT_BCL_MODE_CV) {
            ref = P3_REF_MODE_CC;
        } else if (gbt_voltage_0p1v_raw_to_mv(bcl->voltage_demand_raw) != a->target_mv) {
            ref = p3_voltage_allowed(a->vmask, gbt_voltage_0p1v_raw_to_mv(bcl->voltage_demand_raw))
                      ? P3_REF_BUSY : P3_REF_CLAMPED;
        } else if ((gbt_current_raw_to_magnitude_ma(bcl->current_demand_raw, &bcl_ma) != GBT_CODEC_OK) ||
                   (bcl_ma < p3_ilim_min_ma(a->target_mv))) {
            ref = P3_REF_CURRENT;
        } else {
            /* still satisfied */
        }
        /* A different allowlisted voltage arrives as a new command (apply -> SET_VREF); give it
         * one pass (tx in flight) before treating the mismatch as an unsupported request. */
        if ((ref == P3_REF_BUSY) && ((a->tx_step != P3_TX_NONE) || (a->tx_posted != 0u))) {
            ref = P3_REF_NONE;
        }
        if (ref != P3_REF_NONE) {
            refuse_(a, (ref == P3_REF_BUSY) ? P3_REF_CLAMPED : ref, gbt_voltage_0p1v_raw_to_mv(bcl->voltage_demand_raw));
            stop_output_(a);
            set_state_(a, P3_AD_STOPPING);
            a->stop_req = 1u;
            a->stop_req_reason = GBT_STOP_REASON_FAULT;   /* request cannot be served -> CST */
            p3_out_disarm(a, P3_DISARM_P1_STOP);
        }
    }

    switch (a->state) {
    case P3_AD_REQUESTED:
        if (elapsed_ge_(now_ms, a->state_t_ms, P3_START_TIMEOUT_MS)) {
            fault_(a, P3_FLT_START_TIMEOUT, a->tx_step);
        }
        break;
    case P3_AD_STARTING:
        if (post_ack && (m->moe == 0u)) {
            fault_(a, P3_FLT_UNEXPECTED_STOP, m->stop_reason);
        } else if (post_ack && (m->conv_state == CONV_STATE_RUN_) && (m->run == S4_RUN_STEADY)) {
            set_state_(a, P3_AD_RUNNING);
        } else if (elapsed_ge_(now_ms, a->start_ack_ms, P3_START_TIMEOUT_MS)) {
            fault_(a, P3_FLT_START_TIMEOUT, m->conv_state);
        } else {
            /* soft start in progress */
        }
        break;
    case P3_AD_RUNNING:
        if (elapsed_ge_(now_ms, a->start_ack_ms, P3_MAX_RUN_MS)) {
            ev_(a, P3_EV_OPER_STOP, a->state, P3_SRC_ADAPTER, P3_MAX_RUN_MS);
            stop_output_(a);
            a->stops++;
            set_state_(a, P3_AD_STOPPING);
            a->stop_req = 1u;
            a->stop_req_reason = GBT_STOP_REASON_REQUEST;   /* run-time limit: normal charger stop */
            p3_out_disarm(a, P3_DISARM_OPERATOR);
        } else if ((m->moe == 0u) || (m->run == S4_RUN_IDLE) || (m->conv_state != CONV_STATE_RUN_)) {
            fault_(a, P3_FLT_UNEXPECTED_STOP, m->stop_reason);
        } else if ((m->iout_ma > 0) && ((uint32_t)m->iout_ma > a->ilim_ma)) {
            if (a->ilim_over == 0u) {
                a->ilim_over = 1u;
                a->ilim_since_ms = now_ms;
            } else if (elapsed_ge_(now_ms, a->ilim_since_ms, P3_ILIM_PERSIST_MS)) {
                fault_(a, P3_FLT_CURRENT_LIMIT, (uint32_t)m->iout_ma);
            } else {
                /* persistence window */
            }
        } else {
            a->ilim_over = 0u;
        }
        break;
    case P3_AD_STOPPING:
        if (fresh && (m->moe == 0u) && ((m->conv_state == CONV_STATE_OFF_) || (m->conv_state == CONV_STATE_FAULT_))) {
            set_state_(a, (a->faults != 0u) ? P3_AD_FAULT : P3_AD_OFF);
        } else if (elapsed_ge_(now_ms, a->state_t_ms, P3_STOP_TIMEOUT_MS)) {
            a->ops.stop_now(a->ops.ctx);          /* again; MOE was cleared at the stop */
            fault_(a, P3_FLT_STOP_TIMEOUT, m->conv_state);
        } else {
            /* waiting for the converter to report OFF */
        }
        break;
    case P3_AD_OFF:
        if ((a->armed != 0u) && (a->started == 0u) && elapsed_ge_(now_ms, a->arm_t_ms, P3_ARM_TIMEOUT_MS)) {
            p3_out_disarm(a, P3_DISARM_EXPIRED);
        }
        break;
    default:
        break;
    }
}

uint32_t p3_out_arm(output_if_backend_t *a, uint32_t max_mv, uint32_t now_ms)
{
    uint32_t r = P3_RES_OK;
    if (a->state != P3_AD_OFF) {
        r = P3_RES_STATE;
    } else if ((a->faults != 0u) || (a->meas.fault_latched != 0u) || (a->meas.mode == S4_MODE_FAULT)) {
        r = P3_RES_FAULT;
    } else if (!p3_voltage_allowed(a->vmask, max_mv)) {
        r = P3_RES_PARAM;
    } else if (!p3_out_meas_fresh(a, now_ms, P3_MEAS_STALE_MS) || (a->meas.isr_stall != 0u)) {
        r = P3_RES_MEAS;
    } else {
        a->armed = 1u;
        a->started = 0u;
        a->arm_max_mv = max_mv;
        a->arm_t_ms = now_ms;
    }
    ev_(a, P3_EV_ARM, 0u, (uint16_t)r, max_mv);
    return r;
}

uint32_t p3_out_clear(output_if_backend_t *a, uint32_t now_ms)
{
    a->now_ms = now_ms;
    uint32_t r;
    if (active_(a) || (a->state == P3_AD_STOPPING)) {
        r = P3_RES_STATE;
    } else if ((a->tx_step != P3_TX_NONE) || (a->tx_posted != 0u)) {
        r = P3_RES_BUSY;
    } else if ((a->meas.fault_latched != 0u) || (a->meas.mode == S4_MODE_FAULT)) {
        a->tx_step = P3_TX_CLEAR;               /* Project 2 CLEAR: FAULT -> OFF, never starts */
        a->clear_pending = 1u;
        issue_(a);
        r = P3_RES_PENDING;
    } else {
        a->faults = 0u;
        a->fault_detail = 0u;
        set_state_(a, P3_AD_OFF);
        r = P3_RES_OK;
    }
    a->clear_result = r;
    p3_out_disarm(a, P3_DISARM_OPERATOR);
    if (r != P3_RES_PENDING) {
        ev_(a, P3_EV_CLEAR, 0u, (uint16_t)r, 0u);
    }
    return r;
}

void p3_out_operator_stop(output_if_backend_t *a, uint32_t source, uint32_t now_ms)
{
    a->now_ms = now_ms;
    ev_(a, P3_EV_OPER_STOP, a->state, (uint16_t)source, 0u);
    const bool was = active_(a);
    stop_output_(a);
    a->stops++;
    if (was) {
        set_state_(a, P3_AD_STOPPING);
    }
    if (was || (a->started != 0u) || (a->armed != 0u)) {
        a->stop_req = 1u;
        a->stop_req_reason = GBT_STOP_REASON_REQUEST;
    }
    p3_out_disarm(a, P3_DISARM_OPERATOR);
}

bool p3_out_take_stop_request(output_if_backend_t *a, uint8_t *reason)
{
    if (a->stop_req == 0u) {
        return false;
    }
    a->stop_req = 0u;
    *reason = a->stop_req_reason;
    return true;
}
