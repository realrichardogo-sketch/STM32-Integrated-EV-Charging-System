/* p3_rig.c - see p3_rig.h (SIMULATION ONLY) */
#include "p3_rig.h"

#include <stdio.h>
#include <string.h>

static bool uart_write_(void *ctx, const char *s, uint32_t len)
{
    p3_rig_t *r = (p3_rig_t *)ctx;
    if (r->uart_full) {
        return false;
    }
    char *dst = r->uart[r->uart_n % P3_RIG_UART_LINES];
    uint32_t n = len;
    while ((n > 0u) && ((s[n - 1u] == '\n') || (s[n - 1u] == '\r'))) {
        --n;
    }
    if (n > P3_DIAG_OUT_MAX + 2u) {
        n = P3_DIAG_OUT_MAX + 2u;
    }
    memcpy(dst, s, n);
    dst[n] = '\0';
    r->uart_n++;
    if (r->uart_sink != NULL) {
        r->uart_sink(r->uart_ctx, dst);
    }
    return true;
}

static void plat_status_(void *ctx, p3_plat_status_t *ps)
{
    const p3_rig_t *r = (const p3_rig_t *)ctx;
    *ps = r->ps;
    ps->isr_count = r->conv.ticks;
    ps->nvic_adc = 0u;
    ps->nvic_systick = 4u;
    ps->nvic_fdcan = 5u;
    ps->nvic_usart = 6u;
    ps->nvic_ok = 1u;           /* SIL: no NVIC; the firmware reads the real registers */
}

bool p3_rig_init(p3_rig_t *r, uint32_t vmask)
{
    memset(r, 0, sizeof *r);
    r->now_ms = 100000u;
    p3_simconv_init(&r->conv, 12.0, 10.1);
    if (gbt_fake_hal_init(&r->hal_chg, &r->bus, 0u, &r->now_ms) != GBT_HAL_OK ||
        gbt_fake_hal_init(&r->hal_peer, &r->bus, 1u, &r->now_ms) != GBT_HAL_OK) {
        return false;
    }
    /* Let the converter produce a first coherent sample before the application starts. */
    for (int i = 0; i < 10; ++i) {
        p3_simconv_tick(&r->conv, r->now_ms);
    }
    p3_simconv_snapshot(&r->conv, r->now_ms, &r->meas);
    const p3_platform_t plat = {
        .conv = p3_simconv_ops(&r->conv),
        .uart_write = uart_write_,
        .plat_status = plat_status_,
        .ctx = r,
        .build_id = "P3-SIL host build (simulated converter)",
    };
    if (p3_app_init(&r->app, &r->hal_chg, &plat, vmask, r->now_ms, 0x0C000000u) != GBT_HAL_OK) {
        return false;
    }
    /* uart_write / plat_status take the rig as context; the converter ops keep the simconv. */
    r->app.plat.ctx = r;
    p3_app_set_meas(&r->app, &r->meas);
    return true;
}

void p3_rig_ms(p3_rig_t *r)
{
    r->now_ms++;
    for (int i = 0; i < 10; ++i) {
        p3_simconv_tick(&r->conv, r->now_ms);
    }
    p3_simconv_snapshot(&r->conv, r->now_ms, &r->meas);
    p3_app_set_meas(&r->app, &r->meas);
    p3_app_step(&r->app, r->now_ms);
}

void p3_rig_run(p3_rig_t *r, uint32_t ms)
{
    for (uint32_t i = 0u; i < ms; ++i) {
        p3_rig_ms(r);
    }
}

bool p3_rig_peer_rx(p3_rig_t *r, gbt_can_frame_t *f)
{
    return gbt_hal_can_receive(&r->hal_peer, f) == GBT_HAL_OK;
}

bool p3_rig_peer_tx(p3_rig_t *r, const gbt_can_frame_t *f)
{
    return gbt_hal_can_send(&r->hal_peer, f) == GBT_HAL_OK;
}

void p3_rig_uart_in(p3_rig_t *r, const char *line)
{
    r->app.now_ms = r->now_ms;
    for (const char *p = line; *p != '\0'; ++p) {
        p3_app_uart_rx(&r->app, (uint8_t)*p);
    }
    p3_app_uart_rx(&r->app, (uint8_t)'\n');
}

const char *p3_rig_uart_find(const p3_rig_t *r, const char *prefix)
{
    const uint32_t n = (r->uart_n < P3_RIG_UART_LINES) ? r->uart_n : P3_RIG_UART_LINES;
    for (uint32_t k = 0u; k < n; ++k) {
        const char *l = r->uart[(r->uart_n - 1u - k) % P3_RIG_UART_LINES];
        if (strncmp(l, prefix, strlen(prefix)) == 0) {
            return l;
        }
    }
    return NULL;
}

void p3_rig_uart_clear(p3_rig_t *r)
{
    r->uart_n = 0u;
}
