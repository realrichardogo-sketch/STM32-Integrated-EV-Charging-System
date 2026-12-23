/*
 * p3_diag.c - Project 3 diagnostic interface (USART2 / ST-LINK VCP, or the SIL pipe).
 *
 * Line protocol, ASCII, one command per line (CR and/or LF), at most P3_DIAG_LINE_MAX characters.
 * Every response consists of zero or more data lines "D <TAG> key=value ..." and exactly one final
 * line "OK <CMD> ..." or "ERR <CMD|reason> ...". Responses are produced line by line; a line is
 * written only when the TX buffer can take all of it (never blocks, never truncates a line).
 *
 * Commands: PING VERSION STATUS ADC FAULT EVENTS FREEZE STOP CLEAR ARM <mV> DISARM RESTART NVIC
 * STOP is executed the moment its line is complete, even while another response is still being
 * sent. CLEAR never enables the output. ARM only permits the next charging session to start the
 * converter at an allowlisted voltage; it bypasses no interlock.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "p3_app.h"
#include "p3_config.h"

#define P3_DCMD_NONE    0u
#define P3_DCMD_PING    1u
#define P3_DCMD_VERSION 2u
#define P3_DCMD_STATUS  3u
#define P3_DCMD_ADC     4u
#define P3_DCMD_FAULT   5u
#define P3_DCMD_EVENTS  6u
#define P3_DCMD_FREEZE  7u
#define P3_DCMD_STOP    8u
#define P3_DCMD_CLEAR   9u
#define P3_DCMD_ARM    10u
#define P3_DCMD_DISARM 11u
#define P3_DCMD_RESTART 12u
#define P3_DCMD_NVIC   13u
#define P3_DCMD_ERR    14u   /* error response, resp_arg = P3_DERR_* */

#define P3_DERR_UNKNOWN 1u
#define P3_DERR_TOOLONG 2u
#define P3_DERR_PARAM   3u

/* ---- Line builder ----------------------------------------------------------------------------- */
typedef struct {
    char     b[P3_DIAG_OUT_MAX + 2u];
    uint32_t n;
} ln_t;

static void ls_(ln_t *l, const char *s)
{
    while ((*s != '\0') && (l->n < P3_DIAG_OUT_MAX)) {
        l->b[l->n++] = *s++;
    }
}

static void lu_(ln_t *l, uint32_t v)
{
    char t[11];
    uint32_t i = 0u;
    do {
        t[i++] = (char)('0' + (char)(v % 10u));
        v /= 10u;
    } while ((v != 0u) && (i < sizeof t));
    while ((i > 0u) && (l->n < P3_DIAG_OUT_MAX)) {
        l->b[l->n++] = t[--i];
    }
}

static void li_(ln_t *l, int32_t v)
{
    if (v < 0) {
        ls_(l, "-");
        lu_(l, (uint32_t)(-(v + 1)) + 1u);
    } else {
        lu_(l, (uint32_t)v);
    }
}

static void lx_(ln_t *l, uint32_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    ls_(l, "0x");
    for (int s = 28; s >= 0; s -= 4) {
        if (l->n < P3_DIAG_OUT_MAX) {
            l->b[l->n++] = hex[(v >> (unsigned)s) & 0xFu];
        }
    }
}

static void ku_(ln_t *l, const char *k, uint32_t v) { ls_(l, " "); ls_(l, k); ls_(l, "="); lu_(l, v); }
static void ki_(ln_t *l, const char *k, int32_t v) { ls_(l, " "); ls_(l, k); ls_(l, "="); li_(l, v); }
static void kx_(ln_t *l, const char *k, uint32_t v) { ls_(l, " "); ls_(l, k); ls_(l, "="); lx_(l, v); }
static void ks_(ln_t *l, const char *k, const char *v) { ls_(l, " "); ls_(l, k); ls_(l, "="); ls_(l, v); }

static bool emit_(p3_app_t *app, ln_t *l)
{
    l->b[l->n++] = '\r';
    l->b[l->n++] = '\n';
    if (app->plat.uart_write(app->plat.ctx, l->b, l->n)) {
        return true;
    }
    app->diag.tx_retries++;
    return false;
}

static const char *res_name_(uint32_t r)
{
    static const char *const n[] = { "OK", "BUSY", "STATE", "PARAM", "FAULT", "MEAS", "PENDING" };
    return (r < 7u) ? n[r] : "?";
}

/* ---- Response generators: fill line `idx`; return false when the response is complete -------- */
static bool gen_status_(p3_app_t *app, uint32_t idx, ln_t *l)
{
    const output_if_backend_t *a = &app->out;
    const p3_meas_t *m = &a->meas;
    gbt_node_status_t ns;
    gbt_node_get_status(&app->node, &ns);
    switch (idx) {
    case 0u:
        ls_(l, "D P1");
        ku_(l, "phase", ns.phase); ku_(l, "step", ns.step); ku_(l, "stop", ns.stop_reason);
        ku_(l, "out_state", ns.output_state); ku_(l, "inhibit", ns.inhibit_latched);
        ku_(l, "cmd_seq", app->last_cmd.seq); ku_(l, "cmd_en", app->last_cmd.enabled);
        ku_(l, "cmd_mv", app->last_cmd.voltage_mv); ku_(l, "cmd_ma", app->last_cmd.current_ma);
        ku_(l, "timeouts", ns.diag.timeouts); ku_(l, "out_fail", ns.diag.output_failures);
        ku_(l, "rx_ovf", ns.diag.rx_overflow); ku_(l, "tx_disc", ns.diag.tx_discarded);
        ku_(l, "stop_req", app->p1_stop_requests);
        return true;
    case 1u:
        ls_(l, "D AD"); ks_(l, "state", p3_ad_state_name(a->state)); kx_(l, "faults", a->faults);
        kx_(l, "detail", a->fault_detail); ks_(l, "ref", p3_ref_name(a->last_refusal));
        ku_(l, "refusals", a->refusals); ku_(l, "armed", a->armed); ku_(l, "arm_mv", a->arm_max_mv);
        ku_(l, "target_mv", a->target_mv); ku_(l, "ilim_ma", a->ilim_ma); ku_(l, "starts", a->starts);
        ku_(l, "stops", a->stops); ku_(l, "conv_cmd", a->last_conv_cmd); ku_(l, "conv_res", a->last_conv_result);
        kx_(l, "vmask", a->vmask);
        return true;
    case 2u:
        ls_(l, "D CONV"); ku_(l, "conv", m->conv_state); ku_(l, "mode", m->mode); ku_(l, "run", m->run);
        ki_(l, "vin_mv", m->vin_mv); ki_(l, "vout_mv", m->vout_mv); ki_(l, "vout_meas_mv", m->vout_meas_mv);
        ki_(l, "iout_ma", m->iout_ma); ku_(l, "duty_x1e4", m->duty_x1e4); kx_(l, "flt", m->fault_latched);
        kx_(l, "present", m->fault_present); ku_(l, "prim", m->fault_primary); ku_(l, "stop", m->stop_reason);
        ku_(l, "moe", m->moe); ku_(l, "bif", m->bif); ku_(l, "comp1", m->comp1); ku_(l, "valid", m->valid);
        ku_(l, "age_ms", (uint32_t)(app->now_ms - m->t_ms)); ku_(l, "seq", m->seq);
        return true;
    case 3u: {
        gbt_can_status_t cs;
        memset(&cs, 0, sizeof cs);
        (void)gbt_hal_can_get_status(app->hal, &cs);
        p3_plat_status_t ps;
        memset(&ps, 0, sizeof ps);
        app->plat.plat_status(app->plat.ctx, &ps);
        ls_(l, "D CAN"); ku_(l, "state", cs.state); ku_(l, "tec", cs.tec); ku_(l, "rec", cs.rec);
        ku_(l, "rx_ovf_sw", cs.rx_overflow_sw); ku_(l, "rx_ovf_hw", cs.rx_overflow_hw);
        ku_(l, "rx_invalid", cs.rx_invalid); ku_(l, "tx_error", cs.tx_error);
        ku_(l, "bus_off_ev", ps.can_bus_off_events); ku_(l, "rx", ps.can_rx_frames); ku_(l, "tx", ps.can_tx_frames);
        ku_(l, "tx_conf", ps.can_tx_confirmed); ku_(l, "tx_dropped", app->integ.tx_dropped);
        return true;
    }
    case 4u: {
        p3_plat_status_t ps;
        memset(&ps, 0, sizeof ps);
        app->plat.plat_status(app->plat.ctx, &ps);
        ls_(l, "D SYS"); ku_(l, "t_ms", app->now_ms); ku_(l, "isr_max", ps.isr_cycles_max);
        ku_(l, "isr_last", ps.isr_cycles_last); ku_(l, "isr_off", ps.isr_max_off);
        ku_(l, "isr_en", ps.isr_max_enable); ku_(l, "isr_up", ps.isr_max_update); ku_(l, "isr_n", ps.isr_count);
        kx_(l, "reset", ps.reset_flags); ku_(l, "wdg", ps.wdg_enabled); ku_(l, "halt", ps.halt_reason);
        kx_(l, "init_err", ps.init_err); ku_(l, "stack_free", ps.stack_free_bytes); ku_(l, "nvic_ok", ps.nvic_ok);
        ku_(l, "uart_rxovf", ps.uart_rx_overflow); ku_(l, "uart_rxerr", ps.uart_rx_errors);
        ku_(l, "uart_txdrop", ps.uart_tx_drops); ku_(l, "b1", ps.b1_presses); ku_(l, "events", app->log.total);
        ku_(l, "out_en", m->moe);
        return true;
    }
    case 5u:
        ls_(l, "OK STATUS");
        return true;
    default:
        return false;
    }
}

static bool gen_(p3_app_t *app, uint32_t idx, ln_t *l)
{
    p3_diag_t *d = &app->diag;
    const output_if_backend_t *a = &app->out;
    switch (d->resp) {
    case P3_DCMD_PING:
        if (idx > 0u) { return false; }
        ls_(l, "OK PING");
        return true;
    case P3_DCMD_VERSION:
        if (idx == 0u) {
            ls_(l, "D VERSION fw=" P3_FW_VERSION_STR);
            kx_(l, "magic", P3_FW_MAGIC);
            ls_(l, " p1=STEP07-FI04 p2=S5-03C profile=BENCH");
            kx_(l, "vmask", a->vmask);
            ks_(l, "build", (app->plat.build_id != NULL) ? app->plat.build_id : "?");
            return true;
        }
        if (idx > 1u) { return false; }
        ls_(l, "OK VERSION");
        return true;
    case P3_DCMD_STATUS:
        return gen_status_(app, idx, l);
    case P3_DCMD_ADC: {
        if (idx > 1u) { return false; }
        if (idx == 1u) { ls_(l, "OK ADC"); return true; }
        p3_plat_status_t ps;
        memset(&ps, 0, sizeof ps);
        app->plat.plat_status(app->plat.ctx, &ps);
        ls_(l, "D ADC"); ku_(l, "raw_iamp", ps.raw_iamp); ku_(l, "raw_vout", ps.raw_vout);
        ku_(l, "raw_vin", ps.raw_vin); ku_(l, "vrefp_mv", ps.vrefp_mv); ki_(l, "offset_ua", ps.offset_ua);
        ku_(l, "dac_code", ps.dac_code); ku_(l, "cal_valid", ps.cal_valid);
        ki_(l, "vin_mv", a->meas.vin_mv); ki_(l, "vout_mv", a->meas.vout_mv); ki_(l, "iout_ma", a->meas.iout_ma);
        ku_(l, "t_ms", a->meas.t_ms); ku_(l, "seq", a->meas.seq);
        return true;
    }
    case P3_DCMD_FAULT:
        if (idx > 1u) { return false; }
        if (idx == 1u) { ls_(l, "OK FAULT"); return true; }
        ls_(l, "D FAULT"); kx_(l, "ad_faults", a->faults); kx_(l, "ad_detail", a->fault_detail);
        ks_(l, "ad_state", p3_ad_state_name(a->state)); ks_(l, "last_ref", p3_ref_name(a->last_refusal));
        kx_(l, "conv_latched", a->meas.fault_latched); kx_(l, "conv_present", a->meas.fault_present);
        ku_(l, "conv_primary", a->meas.fault_primary); ku_(l, "conv_stop", a->meas.stop_reason);
        ku_(l, "bif", a->meas.bif); ku_(l, "comp1", a->meas.comp1);
        ku_(l, "freeze", app->ff.valid); ku_(l, "freeze_count", app->ff.count);
        ks_(l, "clear", res_name_(a->clear_result));
        return true;
    case P3_DCMD_EVENTS: {
        const uint32_t n = p3_evlog_count(&app->log);
        if (idx < n) {
            p3_event_t e;
            (void)p3_evlog_get(&app->log, idx, &e);
            ls_(l, "D EV"); ku_(l, "i", idx); ku_(l, "t", e.t_ms); ks_(l, "type", p3_ev_name(e.type));
            ku_(l, "prev", e.prev); ku_(l, "next", e.next); ku_(l, "arg", e.arg);
            return true;
        }
        if (idx > n) { return false; }
        ls_(l, "OK EVENTS"); ku_(l, "n", n); ku_(l, "total", app->log.total);
        return true;
    }
    case P3_DCMD_FREEZE: {
        const p3_freeze_t *f = &app->ff;
        if (idx == 0u && f->valid != 0u) {
            ls_(l, "D FREEZE"); ku_(l, "crc_ok", p3_freeze_check(f) ? 1u : 0u); kx_(l, "crc", f->crc32);
            ku_(l, "trigger", f->trigger); ku_(l, "count", f->count); ku_(l, "t", f->t_ms);
            kx_(l, "fw", f->fw_version); kx_(l, "reset", f->reset_flags); ku_(l, "p1_phase", f->p1_phase);
            ku_(l, "p1_step", f->p1_step); ku_(l, "p1_stop", f->p1_stop_reason);
            ks_(l, "ad_state", p3_ad_state_name(f->ad_state)); kx_(l, "ad_faults", f->ad_faults);
            kx_(l, "ad_detail", f->ad_detail);
            return true;
        }
        if (idx == 1u && f->valid != 0u) {
            ls_(l, "D FREEZE_CMD"); ku_(l, "en", f->cmd_enabled); ku_(l, "mv", f->cmd_voltage_mv);
            ku_(l, "ma", f->cmd_current_ma); ku_(l, "can_state", f->can_state); ku_(l, "tec", f->can_tec);
            ku_(l, "rec", f->can_rec);
            return true;
        }
        if (idx == 2u && f->valid != 0u) {
            ls_(l, "D FREEZE_MEAS"); ki_(l, "vin_mv", f->meas.vin_mv); ki_(l, "vout_mv", f->meas.vout_mv);
            ki_(l, "iout_ma", f->meas.iout_ma); ku_(l, "duty_x1e4", f->meas.duty_x1e4);
            ku_(l, "conv", f->meas.conv_state); kx_(l, "flt", f->meas.fault_latched);
            ku_(l, "prim", f->meas.fault_primary); ku_(l, "moe", f->meas.moe); ku_(l, "t", f->meas.t_ms);
            return true;
        }
        const uint32_t last = (f->valid != 0u) ? 3u : 0u;
        if (idx != last) { return false; }
        ls_(l, "OK FREEZE"); ku_(l, "valid", f->valid);
        return true;
    }
    case P3_DCMD_STOP:
        if (idx > 0u) { return false; }
        ls_(l, "OK STOP");
        return true;
    case P3_DCMD_CLEAR:
        if (idx > 0u) { return false; }
        ls_(l, (d->resp_arg == P3_RES_OK || d->resp_arg == P3_RES_PENDING) ? "OK CLEAR" : "ERR CLEAR");
        ks_(l, "result", res_name_(d->resp_arg));
        return true;
    case P3_DCMD_ARM:
        if (idx > 0u) { return false; }
        ls_(l, (d->resp_arg == P3_RES_OK) ? "OK ARM" : "ERR ARM");
        ks_(l, "result", res_name_(d->resp_arg)); ku_(l, "mv", a->arm_max_mv);
        return true;
    case P3_DCMD_DISARM:
        if (idx > 0u) { return false; }
        ls_(l, "OK DISARM");
        return true;
    case P3_DCMD_RESTART: {
        if (idx > 0u) { return false; }
        gbt_node_status_t ns;
        gbt_node_get_status(&app->node, &ns);
        ls_(l, (d->resp_arg != 0u) ? "OK RESTART" : "ERR RESTART");
        ku_(l, "phase", ns.phase);
        return true;
    }
    case P3_DCMD_NVIC: {
        if (idx > 1u) { return false; }
        if (idx == 1u) { ls_(l, "OK NVIC"); return true; }
        p3_plat_status_t ps;
        memset(&ps, 0, sizeof ps);
        app->plat.plat_status(app->plat.ctx, &ps);
        ls_(l, "D NVIC"); ku_(l, "adc1_2", ps.nvic_adc); ku_(l, "systick", ps.nvic_systick);
        ku_(l, "fdcan1_it0", ps.nvic_fdcan); ku_(l, "usart2", ps.nvic_usart); ku_(l, "ok", ps.nvic_ok);
        return true;
    }
    case P3_DCMD_ERR:
        if (idx > 0u) { return false; }
        ls_(l, (d->resp_arg == P3_DERR_TOOLONG) ? "ERR TOOLONG" :
               (d->resp_arg == P3_DERR_PARAM) ? "ERR PARAM" : "ERR UNKNOWN");
        return true;
    default:
        return false;
    }
}

/* ---- Interpreter ------------------------------------------------------------------------------- */
void p3_diag_init(p3_diag_t *d)
{
    memset(d, 0, sizeof *d);
}

static bool parse_u32_(const char *s, uint32_t *out)
{
    uint32_t v = 0u;
    if (*s == '\0') {
        return false;
    }
    while (*s != '\0') {
        if ((*s < '0') || (*s > '9') || (v > 429496728u)) {
            return false;
        }
        v = (v * 10u) + (uint32_t)(*s - '0');
        ++s;
    }
    *out = v;
    return true;
}

static void start_resp_(p3_diag_t *d, uint8_t cmd, uint32_t arg)
{
    d->resp = cmd;
    d->resp_arg = arg;
    d->cursor = 0u;
}

static void exec_(p3_app_t *app, char *line)
{
    p3_diag_t *d = &app->diag;
    char *arg = NULL;
    for (char *p = line; *p != '\0'; ++p) {
        if (*p == ' ') {
            *p = '\0';
            arg = p + 1;
            while (*arg == ' ') { ++arg; }
            break;
        }
    }
    const bool has_arg = (arg != NULL) && (*arg != '\0');
    d->lines++;

    /* STOP first: executed immediately, independent of a response in progress. */
    if (strcmp(line, "STOP") == 0) {
        p3_out_operator_stop(&app->out, P3_SRC_UART, app->now_ms);
        if (d->resp != P3_DCMD_NONE) {
            d->pend_stop_ok = 1u;
        } else {
            start_resp_(d, P3_DCMD_STOP, 0u);
        }
        return;
    }
    if (d->resp != P3_DCMD_NONE) {
        d->busy++;
        d->pend_busy = 1u;
        return;
    }
    uint8_t cmd = P3_DCMD_ERR;
    uint32_t r = P3_DERR_UNKNOWN;
    if (strcmp(line, "PING") == 0) { cmd = P3_DCMD_PING; }
    else if (strcmp(line, "VERSION") == 0) { cmd = P3_DCMD_VERSION; }
    else if (strcmp(line, "STATUS") == 0) { cmd = P3_DCMD_STATUS; }
    else if (strcmp(line, "ADC") == 0) { cmd = P3_DCMD_ADC; }
    else if (strcmp(line, "FAULT") == 0) { cmd = P3_DCMD_FAULT; }
    else if (strcmp(line, "EVENTS") == 0) { cmd = P3_DCMD_EVENTS; }
    else if (strcmp(line, "FREEZE") == 0) { cmd = P3_DCMD_FREEZE; }
    else if (strcmp(line, "NVIC") == 0) { cmd = P3_DCMD_NVIC; }
    else if (strcmp(line, "CLEAR") == 0) {
        cmd = P3_DCMD_CLEAR;
        r = p3_out_clear(&app->out, app->now_ms);
        app->ff_clear_pending = 1u;
    } else if (strcmp(line, "ARM") == 0) {
        uint32_t mv = 0u;
        if (has_arg && parse_u32_(arg, &mv)) {
            cmd = P3_DCMD_ARM;
            r = p3_out_arm(&app->out, mv, app->now_ms);
        } else {
            r = P3_DERR_PARAM;
        }
    } else if (strcmp(line, "DISARM") == 0) {
        cmd = P3_DCMD_DISARM;
        p3_out_disarm(&app->out, P3_DISARM_OPERATOR);
    } else if (strcmp(line, "RESTART") == 0) {
        cmd = P3_DCMD_RESTART;
        r = p3_app_restart(app) ? 1u : 0u;
    } else {
        /* unknown */
    }
    if ((cmd != P3_DCMD_ERR) && (cmd != P3_DCMD_ARM) && (cmd != P3_DCMD_CLEAR) &&
        (cmd != P3_DCMD_RESTART) && has_arg) {
        cmd = P3_DCMD_ERR;
        r = P3_DERR_PARAM;           /* commands without arguments reject one */
    }
    if (cmd == P3_DCMD_ERR) {
        d->errors++;
    }
    start_resp_(d, cmd, r);
}

void p3_diag_rx(p3_app_t *app, uint8_t c)
{
    p3_diag_t *d = &app->diag;
    if ((c == (uint8_t)'\r') || (c == (uint8_t)'\n')) {
        if (d->overlong != 0u) {
            d->overlong = 0u;
            d->len = 0u;
            d->errors++;
            if (d->resp == P3_DCMD_NONE) {
                start_resp_(d, P3_DCMD_ERR, P3_DERR_TOOLONG);
            } else {
                d->pend_busy = 1u;
            }
            return;
        }
        if (d->len == 0u) {
            return;                          /* empty line (e.g. the LF of CR LF) */
        }
        d->line[d->len] = '\0';
        d->len = 0u;
        exec_(app, d->line);
        return;
    }
    if (d->overlong != 0u) {
        return;                              /* discard until end of line */
    }
    if ((c < 0x20u) || (c > 0x7Eu) || (d->len >= P3_DIAG_LINE_MAX)) {
        d->overlong = 1u;                    /* too long or non-printable: whole line rejected */
        return;
    }
    d->line[d->len++] = (char)c;
}

void p3_diag_poll(p3_app_t *app)
{
    p3_diag_t *d = &app->diag;
    for (uint32_t k = 0u; k < 4u; ++k) {      /* bounded work per pass */
        if (d->resp == P3_DCMD_NONE) {
            if (d->pend_stop_ok != 0u) {
                d->pend_stop_ok = 0u;
                start_resp_(d, P3_DCMD_STOP, 0u);
            } else if (d->pend_busy != 0u) {
                ln_t l;
                l.n = 0u;
                ls_(&l, "ERR BUSY");
                if (!emit_(app, &l)) {
                    return;
                }
                d->pend_busy = 0u;
                continue;
            } else {
                return;
            }
        }
        ln_t l;
        l.n = 0u;
        if (!gen_(app, d->cursor, &l)) {
            d->resp = P3_DCMD_NONE;
            continue;
        }
        if (!emit_(app, &l)) {
            return;                           /* retried next pass */
        }
        d->cursor++;
        ln_t peek;
        peek.n = 0u;
        if (!gen_(app, d->cursor, &peek)) {
            d->resp = P3_DCMD_NONE;           /* final line sent: ready for the next command now */
        }
    }
}
