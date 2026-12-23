/*
 * p3_sil.c - lockstep SOFTWARE-IN-THE-LOOP process for the Python vehicle simulator.
 *
 * Charger side: the real Project 3 application on the Project 1 fake HAL with the simulated
 * converter (p3_rig). The vehicle is the Python process on the other end of stdin / stdout.
 * Virtual time advances only on STEP, so runs are deterministic and fast. SIMULATION ONLY.
 *
 * stdin (one command per line):
 *   STEP <ms>                    advance <ms> milliseconds (1 ms application passes)
 *   RX <id-hex> <dlc> <b0..b7>   a frame from the vehicle, delivered to the charger now
 *   U <text>                     a line on the diagnostic interface
 *   INJ <name> <value>           fault injection: VIN_MV, RLOAD_MOHM, COMP1, STALL, MEASBAD,
 *                                BUSOFF, RXOVF, REJECT, IOFFSET_MA, UARTFULL
 *   GET                          simulator state line (S ...)
 *   QUIT
 * stdout:
 *   TX <t_ms> <id-hex> <dlc> <b0..b7>   frame sent by the charger
 *   U <text>                            diagnostic interface output line
 *   S key=value ...                     simulator state (GET)
 *   OK <cmd> [t=<ms>] / ERR <reason>    end of every command
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "p3_rig.h"
#include "p3_config.h"

static p3_rig_t g_r;

static void uart_sink_(void *ctx, const char *line)
{
    (void)ctx;
    printf("U %s\n", line);
}

static void drain_tx_(void)
{
    gbt_can_frame_t f;
    while (p3_rig_peer_rx(&g_r, &f)) {
        printf("TX %u %08X %u", (unsigned)g_r.now_ms, (unsigned)f.id, (unsigned)f.dlc);
        for (unsigned i = 0u; i < 8u; ++i) {
            printf(" %02X", (unsigned)f.data[i]);
        }
        printf("\n");
    }
}

static void get_(void)
{
    const p3_simconv_t *c = &g_r.conv;
    const output_if_backend_t *a = &g_r.app.out;
    gbt_node_status_t ns;
    gbt_node_get_status(&g_r.app.node, &ns);
    printf("S t=%u moe=%u enables=%u vload_mv=%d conv=%u fault=0x%X ad_state=%s ad_faults=0x%X ref=%s "
           "armed=%u p1_phase=%u p1_step=%u stop=%u freeze=%u freeze_ok=%u freeze_trigger=%u\n",
           (unsigned)g_r.now_ms, c->moe ? 1u : 0u, (unsigned)c->enables,
           (int)(p3_simconv_vload(c) * 1000.0f), (unsigned)c->o.conv.state, (unsigned)c->o.fault_latched,
           p3_ad_state_name(a->state), (unsigned)a->faults, p3_ref_name(a->last_refusal), (unsigned)a->armed,
           (unsigned)ns.phase, (unsigned)ns.step, (unsigned)ns.stop_reason, (unsigned)g_r.app.ff.valid,
           p3_freeze_check(&g_r.app.ff) ? 1u : 0u, (unsigned)g_r.app.ff.trigger);
}

static int inj_(const char *name, long v)
{
    p3_simconv_t *c = &g_r.conv;
    if (strcmp(name, "VIN_MV") == 0) { c->vin_v = (double)v / 1000.0; }
    else if (strcmp(name, "RLOAD_MOHM") == 0) { p3_simconv_set_load(c, (double)v / 1000.0); }
    else if (strcmp(name, "COMP1") == 0) { c->comp_force = (v != 0); }
    else if (strcmp(name, "STALL") == 0) { c->stalled = (v != 0); c->stall_t_ms = g_r.now_ms; }
    else if (strcmp(name, "MEASBAD") == 0) { c->meas_bad = (v != 0); }
    else if (strcmp(name, "REJECT") == 0) { c->reject_all = (v != 0); }
    else if (strcmp(name, "IOFFSET_MA") == 0) { c->i_offset_a = (double)v / 1000.0; }
    else if (strcmp(name, "UARTFULL") == 0) { g_r.uart_full = (v != 0); }
    else if (strcmp(name, "BUSOFF") == 0) {
        g_r.hal_chg.status.state = (uint8_t)((v != 0) ? GBT_CAN_STATE_BUS_OFF : GBT_CAN_STATE_ERROR_ACTIVE);
        (void)gbt_fake_hal_set_tx_status(&g_r.hal_chg, (v != 0) ? GBT_HAL_E_BUS_OFF : GBT_HAL_OK);
    } else if (strcmp(name, "RXOVF") == 0) { (void)gbt_fake_hal_inject_overflow(&g_r.hal_chg, (uint8_t)(v != 0)); }
    else { return 0; }
    return 1;
}

int main(int argc, char **argv)
{
    uint32_t vmask = P3_VMASK_BUILD;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--enable-5v") == 0) {
            vmask |= P3_VMASK_5V;               /* host-only profile for TC06 */
        }
    }
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (!p3_rig_init(&g_r, vmask)) {
        printf("ERR init\n");
        return 1;
    }
    if ((vmask & P3_VMASK_5V) != 0u) {
        g_r.app.cp.max_voltage_mv = 5000u;
    }
    g_r.uart_sink = uart_sink_;
    printf("OK READY t=%u vmask=0x%X\n", (unsigned)g_r.now_ms, (unsigned)vmask);
    char line[512];
    while (fgets(line, sizeof line, stdin) != NULL) {
        line[strcspn(line, "\r\n")] = '\0';
        if (strncmp(line, "STEP ", 5) == 0) {
            const long n = strtol(line + 5, NULL, 10);
            for (long k = 0; k < n; ++k) {
                p3_rig_ms(&g_r);
                drain_tx_();
            }
            printf("OK STEP t=%u\n", (unsigned)g_r.now_ms);
        } else if (strncmp(line, "RX ", 3) == 0) {
            gbt_can_frame_t f;
            memset(&f, 0, sizeof f);
            char *p = line + 3;
            f.id = (uint32_t)strtoul(p, &p, 16);
            f.dlc = (uint8_t)strtoul(p, &p, 10);
            for (unsigned i = 0u; i < 8u; ++i) {
                f.data[i] = (uint8_t)strtoul(p, &p, 16);
            }
            f.flags = GBT_CAN_FLAG_EXT;
            printf(p3_rig_peer_tx(&g_r, &f) ? "OK RX\n" : "ERR RX\n");
        } else if (strncmp(line, "U ", 2) == 0) {
            p3_rig_uart_in(&g_r, line + 2);
            printf("OK U\n");
        } else if (strncmp(line, "INJ ", 4) == 0) {
            char name[32];
            long v = 0;
            if (sscanf(line + 4, "%31s %ld", name, &v) == 2 && inj_(name, v)) {
                printf("OK INJ\n");
            } else {
                printf("ERR INJ\n");
            }
        } else if (strcmp(line, "GET") == 0) {
            get_();
            printf("OK GET\n");
        } else if (strcmp(line, "QUIT") == 0) {
            printf("OK QUIT\n");
            break;
        } else {
            printf("ERR unknown\n");
        }
    }
    return 0;
}
