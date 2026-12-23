/*
 * p3_rig.h - host SIL rig: the REAL Project 3 application (p3_app: Project 1 charger node +
 * gbt_integ_step + output_p2 + diagnostics) on the Project 1 fake HAL, with the SIMULATED
 * converter (p3_simconv) and a virtual 1 ms clock. SIMULATION ONLY.
 *
 * The peer side of the simulated CAN bus is either raw (frames exchanged with the Python vehicle
 * simulator through tests/sil/p3_sil.c) or a Project 1 vehicle node (tests/p3_host/test_p3_session.c).
 */
#ifndef P3_RIG_H
#define P3_RIG_H

#include <stdbool.h>
#include <stdint.h>

#include "tests/support/fake_hal.h"
#include "p3_app.h"
#include "p3_simconv.h"

#define P3_RIG_UART_LINES 256u

typedef struct {
    uint32_t       now_ms;
    gbt_sim_bus_t  bus;
    gbt_hal_t      hal_chg;
    gbt_hal_t      hal_peer;
    p3_simconv_t   conv;
    p3_app_t       app;
    p3_meas_t      meas;
    bool           uart_full;              /* injection: UART TX refuses lines */
    char           uart[P3_RIG_UART_LINES][P3_DIAG_OUT_MAX + 4u];
    uint32_t       uart_n;                 /* lines captured (wraps)            */
    void         (*uart_sink)(void *ctx, const char *line);
    void          *uart_ctx;
    p3_plat_status_t ps;
} p3_rig_t;

/* vmask: enabled operating points (P3_VMASK_*). Returns false if the attach failed. */
bool p3_rig_init(p3_rig_t *r, uint32_t vmask);
/* Advance 1 ms: 10 control ticks, snapshot, one application pass. */
void p3_rig_ms(p3_rig_t *r);
void p3_rig_run(p3_rig_t *r, uint32_t ms);
/* Frames sent by the charger (raw peer mode). */
bool p3_rig_peer_rx(p3_rig_t *r, gbt_can_frame_t *f);
bool p3_rig_peer_tx(p3_rig_t *r, const gbt_can_frame_t *f);
/* Diagnostic line in (without line end). */
void p3_rig_uart_in(p3_rig_t *r, const char *line);
/* Last captured UART line starting with prefix (NULL if none). */
const char *p3_rig_uart_find(const p3_rig_t *r, const char *prefix);
void p3_rig_uart_clear(p3_rig_t *r);

#endif /* P3_RIG_H */
