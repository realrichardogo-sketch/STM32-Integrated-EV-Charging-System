/* p3_app.c - see p3_app.h */
#include "p3_app.h"

#include <stddef.h>
#include <string.h>

#include "protocol/gbt_node_internal.h"   /* GBT_TO(): TO-14 timer slot (read only) */
#include "p3_config.h"

void p3_app_event(void *ctx, uint16_t type, uint16_t prev, uint16_t next, uint32_t arg)
{
    p3_app_t *app = (p3_app_t *)ctx;
    p3_evlog_add(&app->log, app->now_ms, type, prev, next, arg);
}

void p3_app_freeze(p3_app_t *app, uint32_t trigger)
{
    if (app->ff.valid != 0u) {
        if (app->ff.count != 0xFFFFFFFFu) {
            app->ff.count++;                       /* first fault is kept */
        }
        p3_freeze_seal(&app->ff);
        return;
    }
    p3_freeze_t ff;
    memset(&ff, 0, sizeof ff);                     /* defined padding for the CRC */
    gbt_node_status_t ns;
    gbt_node_get_status(&app->node, &ns);
    gbt_can_status_t cs;
    memset(&cs, 0, sizeof cs);
    (void)gbt_hal_can_get_status(app->hal, &cs);
    p3_plat_status_t ps;
    memset(&ps, 0, sizeof ps);
    app->plat.plat_status(app->plat.ctx, &ps);
    ff.valid = 1u;
    ff.count = 1u;
    ff.trigger = trigger;
    ff.t_ms = app->now_ms;
    ff.fw_version = P3_FW_VERSION;
    ff.reset_flags = ps.reset_flags;
    ff.p1_phase = ns.phase;
    ff.p1_step = ns.step;
    ff.p1_stop_reason = ns.stop_reason;
    ff.ad_state = app->out.state;
    ff.ad_faults = app->out.faults;
    ff.ad_detail = app->out.fault_detail;
    ff.cmd_enabled = app->last_cmd.enabled;        /* command in force at the trigger    */
    ff.cmd_voltage_mv = app->last_en_cmd.voltage_mv;   /* last valid (enabled) command    */
    ff.cmd_current_ma = app->last_en_cmd.current_ma;
    ff.meas = app->out.meas;
    ff.can_state = cs.state;
    ff.can_tec = cs.tec;
    ff.can_rec = cs.rec;
    app->ff = ff;
    p3_freeze_seal(&app->ff);
    p3_app_event(app, P3_EV_FREEZE, 0u, 0u, trigger);
}

gbt_hal_status_t p3_app_init(p3_app_t *app, gbt_hal_t *hal, const p3_platform_t *plat,
                             uint32_t vmask, uint32_t now_ms, uint32_t reset_flags)
{
    memset(app, 0, sizeof *app);
    app->hal = hal;
    app->plat = *plat;
    app->now_ms = now_ms;
    p3_evlog_init(&app->log);
    p3_diag_init(&app->diag);
    p3_app_event(app, P3_EV_BOOT, 0u, 0u, reset_flags);

    /* Bench profile (p3_config.h). Protocol timing and policies exactly as Project 1 main.c. */
    app->cp.max_voltage_mv = P3_CHG_MAX_VOLTAGE_MV;
    app->cp.min_voltage_mv = P3_CHG_MIN_VOLTAGE_MV;
    app->cp.max_current_ma = P3_CHG_MAX_CURRENT_MA;
    app->cp.min_current_ma = P3_CHG_MIN_CURRENT_MA;
    app->cp.charger_number = P3_CHG_NUMBER;
    app->cfg.role = GBT_NODE_ROLE_CHARGER;
    app->cfg.charger = &app->cp;
    app->cfg.vehicle = NULL;
    app->cfg.t_handle_ms = 1000u;                          /* K-6A PROVISIONAL (P1) */
    app->cfg.selfcheck_delay_ms = 0u;                      /* S-8 PROVISIONAL (P1)  */
    app->cfg.apply_fail_tx_policy = GBT_NODE_FAILTX_OPTION_A;

    p3_out_init(&app->out, &plat->conv, vmask, p3_app_event, app);
    p3_out_set_now(&app->out, now_ms);
    p3_out_set_node(&app->out, &app->node);
    gbt_output_sink_t sink;
    gbt_hal_status_t st = output_if_make_sink(&app->out, &sink);
    if (st == GBT_HAL_OK) {
        st = gbt_integ_attach(&app->integ, &app->node, hal, &app->cfg, &sink);
    }
    app->init_status = (uint32_t)st;
    if (st != GBT_HAL_OK) {
        return st;
    }
    gbt_integ_set_evlog(&app->integ, &app->p1log);
    gbt_node_set_connected(&app->node, 1u, now_ms);
    app->prev_conv_state = 0u;
    return GBT_HAL_OK;
}

void p3_app_set_meas(p3_app_t *app, const p3_meas_t *m)
{
    p3_out_set_meas(&app->out, m);
}

static void detect_events_(p3_app_t *app)
{
    gbt_node_status_t ns;
    gbt_node_get_status(&app->node, &ns);
    if (ns.step != app->prev_step) {
        p3_app_event(app, P3_EV_P1_STEP, app->prev_step, ns.step, 0u);
        app->prev_step = ns.step;
    }
    if (ns.phase != app->prev_phase) {
        p3_app_event(app, P3_EV_P1_PHASE, app->prev_phase, ns.phase, ns.stop_reason);
        if (ns.phase == GBT_NODE_PHASE_TIMEOUT) {
            const uint32_t ef = (uint32_t)ns.err_fields[0] | ((uint32_t)ns.err_fields[1] << 8) |
                                ((uint32_t)ns.err_fields[2] << 16) | ((uint32_t)ns.err_fields[3] << 24);
            p3_app_event(app, P3_EV_COMM_TIMEOUT, 0u, 0u, ef);
            p3_app_freeze(app, P3_FREEZE_P1_TIMEOUT);
        }
        app->prev_phase = ns.phase;
    }
    if (ns.diag.rx_overflow != app->prev_ovf) {
        p3_app_event(app, P3_EV_RX_OVERFLOW, 0u, 0u, ns.diag.rx_overflow);
        app->prev_ovf = ns.diag.rx_overflow;
    }
    const p3_meas_t *m = &app->out.meas;
    if (m->conv_state != app->prev_conv_state) {
        p3_app_event(app, P3_EV_CONV_STATE, (uint16_t)app->prev_conv_state, (uint16_t)m->conv_state, m->stop_reason);
        app->prev_conv_state = m->conv_state;
    }
    if (m->fault_latched != app->prev_conv_latched) {
        if ((m->fault_latched & ~app->prev_conv_latched) != 0u) {
            p3_app_event(app, P3_EV_CONV_FAULT, 0u, (uint16_t)m->fault_primary, m->fault_latched);
            p3_app_freeze(app, P3_FREEZE_CONV_FAULT);
        }
        app->prev_conv_latched = m->fault_latched;
    }
    if ((app->out.faults & ~app->prev_ad_faults) != 0u) {
        p3_app_freeze(app, P3_FREEZE_AD_FAULT);
    }
    app->prev_ad_faults = app->out.faults;
}

void p3_app_step(p3_app_t *app, uint32_t now_ms)
{
    app->now_ms = now_ms;
    p3_out_set_now(&app->out, now_ms);

    /* Project 1 integration pass (RX, tick, APPLY -> output_p2 sink, SEND), unchanged. */
    gbt_integ_step(&app->integ);
    app->last_cmd = app->integ.last_cmd;
    if (app->last_cmd.enabled != 0u) {
        app->last_en_cmd = app->last_cmd;          /* last valid charging command (freeze frame) */
    }

    /* Link supervision inputs. */
    p3_link_t link;
    memset(&link, 0, sizeof link);
    gbt_can_status_t cs;
    if (gbt_hal_can_get_status(app->hal, &cs) == GBT_HAL_OK) {
        link.bus_off = (cs.state == GBT_CAN_STATE_BUS_OFF) ? 1u : 0u;
        if (cs.state != app->prev_can_state) {
            p3_app_event(app, P3_EV_CAN_STATE, app->prev_can_state, cs.state, cs.tec);
            app->prev_can_state = cs.state;
        }
    }
    /* Every valid BCL restarts TO-14 (gbt_charger_sm.c on_bcl): its start time is the BCL time. */
    const gbt_timer_t *to14 = &app->node.timer[GBT_TO(14U)];
    if ((to14->armed != 0u) && (to14->start_ms != app->prev_to14_start || app->bcl_seen == 0u)) {
        app->prev_to14_start = to14->start_ms;
        app->last_bcl_ms = to14->start_ms;
        app->bcl_seen = 1u;
    }
    gbt_node_status_t ns;
    gbt_node_get_status(&app->node, &ns);
    if (ns.phase != GBT_NODE_PHASE_CHARGING) {
        app->bcl_seen = 0u;                        /* only supervised while charging */
    }
    link.bcl_seen = app->bcl_seen;
    link.last_bcl_ms = app->last_bcl_ms;

    p3_out_poll(&app->out, now_ms, &link);

    /* Project 2 -> Project 1: adapter faults and operator stops become a charger stop. */
    uint8_t reason = 0u;
    if (p3_out_take_stop_request(&app->out, &reason)) {
        gbt_node_request_stop(&app->node, reason, now_ms);   /* APPLY follows in the next pass */
        app->p1_stop_requests++;
        p3_app_event(app, P3_EV_STOP_REQ, 0u, reason, P3_SRC_ADAPTER);
    }
    detect_events_(app);
    /* A CLEAR that completed (synchronously or after the Project 2 CLEAR) resets the freeze frame. */
    if ((app->ff_clear_pending != 0u) && (app->out.clear_pending == 0u)) {
        app->ff_clear_pending = 0u;
        if (app->out.clear_result == P3_RES_OK) {
            memset(&app->ff, 0, sizeof app->ff);
        }
    }
    p3_diag_poll(app);
}

void p3_app_uart_rx(p3_app_t *app, uint8_t c)
{
    p3_diag_rx(app, c);
}

void p3_app_operator_stop(p3_app_t *app, uint32_t source)
{
    p3_out_operator_stop(&app->out, source, app->now_ms);
}

bool p3_app_restart(p3_app_t *app)
{
    const bool ok = gbt_node_restart_session(&app->node, app->now_ms);
    if (ok) {
        app->restarts++;
        app->bcl_seen = 0u;
        /* gbt_node_restart_session() re-initializes the node (connected = 0, step IDLE); start the
         * new session exactly as p3_app_init() does. The output command stays disabled and the
         * adapter stays DISARMED: only an operator ARM permits a later start. */
        gbt_node_set_connected(&app->node, 1u, app->now_ms);
    }
    p3_app_event(app, P3_EV_RESTART, 0u, (uint16_t)(ok ? 0u : 1u), 0u);
    return ok;
}
