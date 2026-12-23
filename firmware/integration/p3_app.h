/*
 * p3_app.h - Project 3 portable application layer (foreground only).
 *
 * Owns the Project 1 charger node and integration loop (unchanged gbt_integ_step()), the Project 3
 * converter backend (output_p2.c), the system event ring, the freeze frame and the diagnostic
 * command interpreter. Identical code in the firmware (main_p3.c supplies the hardware platform)
 * and in the host SIL (tests/sil supplies a simulated converter and the Project 1 fake HAL).
 *
 * Never called from an interrupt. No blocking call, no dynamic memory.
 */
#ifndef P3_APP_H
#define P3_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "app/gbt_integration.h"
#include "hal/hal.h"
#include "protocol/gbt_node.h"
#include "output_p2.h"
#include "p3_evlog.h"
#include "p3_types.h"

/* Platform values shown by the diagnostic interface (filled by the platform on request). */
typedef struct {
    uint32_t isr_cycles_max, isr_cycles_last, isr_max_off, isr_max_enable, isr_max_update;
    uint32_t isr_count;
    uint32_t reset_flags, wdg_enabled, halt_reason, init_err;
    uint32_t stack_free_bytes;
    uint32_t nvic_adc, nvic_fdcan, nvic_usart, nvic_systick, nvic_ok;
    uint32_t uart_rx_overflow, uart_rx_errors, uart_tx_drops;
    uint32_t can_rx_frames, can_tx_frames, can_tx_confirmed, can_bus_off_events;
    uint32_t b1_presses, stop_count, conv_errors, output_losses, stale_discards;
    uint32_t raw_iamp, raw_vout, raw_vin, vrefp_mv, cal_valid, dac_code;
    int32_t  offset_ua;
} p3_plat_status_t;

typedef struct {
    p3_conv_ops_t conv;
    /* Writes one complete line or nothing (non-blocking); false = no space now. */
    bool (*uart_write)(void *ctx, const char *s, uint32_t len);
    void (*plat_status)(void *ctx, p3_plat_status_t *ps);
    void *ctx;
    const char *build_id;
} p3_platform_t;

#define P3_DIAG_LINE_MAX 64u     /* command line, characters without CR/LF */
#define P3_DIAG_OUT_MAX  240u    /* one response line */

typedef struct {
    char     line[P3_DIAG_LINE_MAX + 1u];
    uint32_t len;
    uint8_t  overlong;
    uint8_t  resp;               /* response in progress (P3_DCMD_*), 0 = none          */
    uint32_t cursor;             /* next line of that response                           */
    uint32_t resp_arg;
    uint8_t  pend_stop_ok;       /* "OK STOP" owed after the current response            */
    uint8_t  pend_busy;          /* "ERR BUSY" owed                                       */
    uint32_t lines, errors, busy, tx_retries;
} p3_diag_t;

typedef struct {
    gbt_hal_t           *hal;
    p3_platform_t        plat;
    gbt_node_t           node;
    gbt_integ_t          integ;
    gbt_charger_params_t cp;
    gbt_node_config_t    cfg;
    output_if_backend_t  out;
    gbt_evlog_t          p1log;           /* Project 1 TP / step log (unchanged format)      */
    p3_evlog_t           log;             /* Project 3 system events (ring, latest 64)        */
    p3_freeze_t          ff;
    p3_diag_t            diag;
    uint32_t             now_ms;
    uint32_t             init_status;     /* gbt_hal_status_t of the attach                   */
    /* change detection */
    uint8_t              prev_step, prev_phase, prev_can_state;
    uint32_t             prev_conv_state, prev_conv_latched, prev_ad_faults, prev_ovf;
    uint32_t             prev_to14_start;
    uint8_t              bcl_seen;
    uint32_t             last_bcl_ms;
    uint32_t             p1_stop_requests;
    uint32_t             restarts;
    uint8_t              ff_clear_pending;  /* CLEAR issued: reset the freeze frame on success  */
    gbt_output_cmd_t     last_cmd;        /* last command delivered by Project 1              */
    gbt_output_cmd_t     last_en_cmd;     /* last enabled command delivered by Project 1      */
} p3_app_t;

/* Attaches the charger node (bench profile) to hal with the Project 3 backend. The hal instance
 * must be READY (port init done). vmask = enabled operating points (P3_VMASK_BUILD in the
 * firmware). Returns the gbt_integ_attach() status. */
gbt_hal_status_t p3_app_init(p3_app_t *app, gbt_hal_t *hal, const p3_platform_t *plat,
                             uint32_t vmask, uint32_t now_ms, uint32_t reset_flags);
/* One foreground pass: set the latest measurement first (p3_app_set_meas). */
void p3_app_set_meas(p3_app_t *app, const p3_meas_t *m);
void p3_app_step(p3_app_t *app, uint32_t now_ms);
/* Diagnostic interface byte input (foreground; bytes come from the UART RX ring). */
void p3_app_uart_rx(p3_app_t *app, uint8_t c);
/* Operator stop from B1 / debugger stop word (P3_SRC_*). */
void p3_app_operator_stop(p3_app_t *app, uint32_t source);
/* RESTART: new Project 1 session after END / EXIT. */
bool p3_app_restart(p3_app_t *app);

/* Diagnostic interpreter (p3_diag.c). */
void p3_diag_init(p3_diag_t *d);
void p3_diag_rx(p3_app_t *app, uint8_t c);
void p3_diag_poll(p3_app_t *app);

/* Internal, shared by p3_app.c and p3_diag.c */
void p3_app_event(void *ctx, uint16_t type, uint16_t prev, uint16_t next, uint32_t arg);
void p3_app_freeze(p3_app_t *app, uint32_t trigger);

#endif /* P3_APP_H */
