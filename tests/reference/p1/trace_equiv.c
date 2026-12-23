/*
 * tools/trace_equiv.c - STEP 07-C2 behaviour-equivalence evidence (host only).
 *
 * Runs the dual-node SIL (charger node 0, vehicle node 1, fake HAL bus, 1 ms clock) through
 * several scenarios and prints EVERY frame delivered on the bus (time, sender, id, dlc, data)
 * plus the final phase/step of both nodes. Uses only the public node/integration/SIL API, so
 * the same file compiles against the ORIGINAL sim-lean sources and against the INSTRUMENTED
 * staging sources. Identical output proves the instrumentation did not change any frame,
 * its content or its timing in these scenarios.
 */
#include "app/battery_model.h"
#include "app/gbt_integration.h"
#include "app/sim_plant.h"
#include "tests/sil/gbt_sil.h"

#include <stdio.h>
#include <string.h>

typedef struct {
    gbt_sil_t            sil;
    gbt_integ_t          ig[2];
    output_if_backend_t  plant[2];
    battery_model_t      batt;
    gbt_charger_params_t cp;
    gbt_vehicle_params_t vp;
    gbt_node_config_t    cfg[2];
    uint8_t              soc_stop_sent;
    uint8_t              drop_dt2_once;
    uint8_t              dt_dropped;
    uint32_t             block_cts_from;
    uint32_t             block_cts_until;
    unsigned long        frames;
} world_t;

static world_t W;

static uint8_t monitor(void *ctx, uint8_t from, const gbt_can_frame_t *f)
{
    world_t *w = (world_t *)ctx;
    uint32_t now = w->sil.now_ms;
    unsigned i;
    if (f->id == 0x1CEB56F4u && f->data[0] == 2U && w->drop_dt2_once != 0U && w->dt_dropped == 0U) {
        w->dt_dropped = 1U;
        printf("%lu DROP %u %08lX\n", (unsigned long)now, (unsigned)from, (unsigned long)f->id);
        return 0U;
    }
    if (f->id == 0x1CECF456u && f->data[0] == 17U && now >= w->block_cts_from && now < w->block_cts_until) {
        printf("%lu DROP %u %08lX\n", (unsigned long)now, (unsigned)from, (unsigned long)f->id);
        return 0U;
    }
    printf("%lu %u %08lX %u", (unsigned long)now, (unsigned)from, (unsigned long)f->id, (unsigned)f->dlc);
    for (i = 0U; i < 8U; i++) {
        printf(" %02X", (unsigned)f->data[i]);
    }
    printf("\n");
    w->frames++;
    return 1U;
}

static void step(void *ctx, uint8_t idx, uint32_t now)
{
    world_t *w = (world_t *)ctx;
    if (idx == 1U) {
        gbt_vehicle_demand_t d;
        gbt_node_status_t st;
        gbt_node_get_status(&w->sil.node[1], &st);
        if (battery_model_step(&w->batt, now, (uint8_t)(st.phase == GBT_NODE_PHASE_CHARGING), &d) != 0U
            && st.phase == GBT_NODE_PHASE_CHARGING && w->soc_stop_sent == 0U) {
            w->soc_stop_sent = 1U;
            gbt_node_request_stop(&w->sil.node[1], GBT_STOP_REASON_SOC_TARGET, now);
        }
        gbt_node_set_vehicle_demand(&w->sil.node[1], &d);
    }
    gbt_integ_step(&w->ig[idx]);
}

static void world_init(world_t *w, uint16_t soc_target, uint8_t first)
{
    gbt_output_sink_t sink[2];
    unsigned i;
    gbt_vehicle_demand_t d;
    memset(w, 0, sizeof *w);
    (void)gbt_sil_init(&w->sil, 100000U, step, w);
    (void)gbt_sil_set_order(&w->sil, first);
    w->sil.bus.filter = monitor;
    w->sil.bus.filter_ctx = w;
    w->cp.max_voltage_mv = 750000U;     /* same values as both board main.c files */
    w->cp.min_voltage_mv = 200000U;
    w->cp.max_current_ma = 250000U;
    w->cp.min_current_ma = 1000U;
    w->cp.charger_number = 0x01020304u;
    w->vp.battery_type = 0x03U;
    w->vp.rated_capacity_mah = 150000U;
    w->vp.rated_voltage_mv = 350000U;
    w->vp.max_cell_voltage_mv = 3650U;
    w->vp.max_charge_current_ma = 200000U;
    w->vp.nominal_energy_wh = 60000U;
    w->vp.max_charge_voltage_mv = 420000U;
    w->vp.max_cell_temp_c = 55;
    w->vp.initial_soc_permille = 500U;
    battery_model_init(&w->batt, 500U, soc_target, 10U, 400000U, 100000U, 0x02U);
    for (i = 0U; i < 2U; i++) {
        w->cfg[i].t_handle_ms = 1000U;
        w->cfg[i].selfcheck_delay_ms = 0U;
        w->cfg[i].apply_fail_tx_policy = GBT_NODE_FAILTX_OPTION_A;
        sim_plant_init(&w->plant[i], &w->sil.now_ms);
        (void)output_if_make_sink(&w->plant[i], &sink[i]);
    }
    w->cfg[0].role = GBT_NODE_ROLE_CHARGER;
    w->cfg[0].charger = &w->cp;
    w->cfg[1].role = GBT_NODE_ROLE_VEHICLE;
    w->cfg[1].vehicle = &w->vp;
    for (i = 0U; i < 2U; i++) {
        (void)gbt_integ_attach(&w->ig[i], &w->sil.node[i], &w->sil.hal[i], &w->cfg[i], &sink[i]);
    }
    (void)battery_model_step(&w->batt, w->sil.now_ms, 0U, &d);
    gbt_node_set_vehicle_demand(&w->sil.node[1], &d);
    gbt_node_set_connected(&w->sil.node[1], 1U, w->sil.now_ms);
    gbt_node_set_connected(&w->sil.node[0], 1U, w->sil.now_ms);
}

static void finish(world_t *w, const char *name)
{
    unsigned i;
    for (i = 0U; i < 2U; i++) {
        gbt_node_status_t st;
        gbt_node_get_status(&w->sil.node[i], &st);
        printf("END %s node%u phase %u step %u out_state %u inhibit %u diag %lu %lu %lu %lu %lu %lu %lu %lu\n",
               name, i, (unsigned)st.phase, (unsigned)st.step, (unsigned)st.output_state,
               (unsigned)st.inhibit_latched, (unsigned long)st.diag.rx_frames,
               (unsigned long)st.diag.rx_ignored, (unsigned long)st.diag.rx_invalid,
               (unsigned long)st.diag.tx_frames, (unsigned long)st.diag.timeouts,
               (unsigned long)st.diag.transport_failures, (unsigned long)st.diag.tx_discarded,
               (unsigned long)st.diag.outbox_overflow);
        printf("END %s plant%u enabled %u mv %lu ma %lu accepted %lu\n", name, i,
               (unsigned)w->plant[i].last.enabled, (unsigned long)w->plant[i].last.voltage_mv,
               (unsigned long)w->plant[i].last.current_ma, (unsigned long)w->plant[i].accepted);
    }
    printf("END %s frames %lu\n", name, w->frames);
}

int main(void)
{
    world_t *w = &W;

    printf("=== normal order 0\n");
    world_init(w, 520U, 0U);
    gbt_sil_run(&w->sil, 20000U);
    finish(w, "normal0");

    printf("=== normal order 1\n");
    world_init(w, 520U, 1U);
    gbt_sil_run(&w->sil, 20000U);
    finish(w, "normal1");

    printf("=== lost DT2 of the first BRM (sequence-gap abort, BRM resent)\n");
    world_init(w, 520U, 0U);
    w->drop_dt2_once = 1U;
    gbt_sil_run(&w->sil, 20000U);
    finish(w, "lostdt");

    printf("=== all CTS lost for 3 s from start (sender T3 timeouts, receiver T2 timeouts)\n");
    world_init(w, 520U, 0U);
    w->block_cts_from = 0U;
    w->block_cts_until = w->sil.now_ms + 3000U;
    gbt_sil_run(&w->sil, 20000U);
    finish(w, "lostcts");

    printf("=== charger-initiated stop while charging\n");
    world_init(w, 1000U, 0U);
    gbt_sil_run(&w->sil, 2500U);
    gbt_node_request_stop(&w->sil.node[0], GBT_STOP_REASON_REQUEST, w->sil.now_ms);
    gbt_sil_run(&w->sil, 15000U);
    finish(w, "chgstop");
    return 0;
}
