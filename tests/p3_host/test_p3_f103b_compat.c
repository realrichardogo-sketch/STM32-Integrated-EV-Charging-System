/*
 * test_p3_f103b_compat.c - host compatibility of the Project 3 F103 B vehicle firmware logic with
 * the actual Project 3 charger configuration (SIL: simulated converter, simulated CAN bus).
 *
 *   charger: p3_app (bench profile as built into p3_fw) on the Project 1 fake HAL + p3_simconv
 *   vehicle: the unchanged Project 1 vehicle node + firmware/f103b/p3v_scenario.c (the exact code
 *            and parameters of the F103 B image), its tx_filter installed as in main_f103b.c
 * Every scenario TC01..TC06 (TC05 in three variants) is run against the default charger build.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "p3_test.h"
#include "p3_rig.h"
#include "p3v_config.h"
#include "p3v_scenario.h"
#include "protocol/gbt_codec.h"
#include "protocol/gbt_codec_ext.h"
#include "protocol/gbt_id.h"

typedef struct {
    p3_rig_t r;
    gbt_node_t veh;
    gbt_integ_t vint;
    gbt_vehicle_params_t vp;
    gbt_node_config_t vcfg;
    p3v_t sc;
    uint32_t ccs_n, cst_n, cem_n, csd_n, bst_n, bcl_n;
    gbt_ccs_t ccs;
    gbt_stop_t cst, bst;
    gbt_cem_t cem;
    gbt_bhm_t bhm;
    gbt_bcl_t bcl;
    uint32_t t_last_bcl;
} vs_t;

static gbt_hal_status_t vs_apply_(void *c, const gbt_output_cmd_t *o) { (void)c; (void)o; return GBT_HAL_OK; }
static gbt_hal_status_t vs_fb_(void *c, gbt_output_fb_t *fb) { (void)c; memset(fb, 0, sizeof *fb); return GBT_HAL_OK; }

static uint8_t bus_(void *ctx, uint8_t from, const gbt_can_frame_t *f)
{
    vs_t *s = ctx;
    gbt_msg_t m;
    if (gbt_id_classify(f->id, &m) != GBT_ID_OK) {
        return 1u;
    }
    if (from == 0u) {
        if (m == GBT_MSG_CCS) { s->ccs_n++; (void)gbt_decode_ccs(f, &s->ccs); }
        if (m == GBT_MSG_CST) { s->cst_n++; (void)gbt_decode_cst(f, &s->cst); }
        if (m == GBT_MSG_CEM) { s->cem_n++; (void)gbt_decode_cem(f, &s->cem); }
        if (m == GBT_MSG_CSD) { s->csd_n++; }
    } else {
        if (m == GBT_MSG_BST) { s->bst_n++; (void)gbt_decode_bst(f, &s->bst); }
        if (m == GBT_MSG_BHM) { (void)gbt_decode_bhm(f, &s->bhm); }
        if (m == GBT_MSG_BCL) { s->bcl_n++; s->t_last_bcl = s->r.now_ms; (void)gbt_decode_bcl(f, &s->bcl); }
    }
    return 1u;
}

static void init_(vs_t *s, uint32_t scenario, int arm)
{
    memset(s, 0, sizeof *s);
    CHECK(p3_rig_init(&s->r, P3_VMASK_BUILD));             /* the default (2 V only) charger build */
    s->r.bus.filter = bus_;
    s->r.bus.filter_ctx = s;
    p3v_vehicle_params(&s->vp);
    s->vcfg.role = GBT_NODE_ROLE_VEHICLE;
    s->vcfg.vehicle = &s->vp;
    s->vcfg.t_handle_ms = 1000u;                           /* as Project 1 F103 B main.c */
    s->vcfg.apply_fail_tx_policy = GBT_NODE_FAILTX_OPTION_A;
    const gbt_output_sink_t vs = { vs_apply_, vs_fb_, NULL };
    CHECK_EQ(GBT_HAL_OK, gbt_integ_attach(&s->vint, &s->veh, &s->r.hal_peer, &s->vcfg, &vs));
    CHECK(p3v_init(&s->sc, scenario, s->r.now_ms));
    s->vint.tx_filter = p3v_tx_filter;
    s->vint.tx_filter_ctx = &s->sc;
    gbt_node_set_vehicle_demand(&s->veh, &s->sc.demand);
    gbt_node_set_connected(&s->veh, 1u, s->r.now_ms);
    if (arm) {
        p3_rig_uart_in(&s->r, "ARM 2000");                  /* operator action on the bench */
    }
}

static void run_(vs_t *s, uint32_t ms)
{
    for (uint32_t i = 0u; i < ms; ++i) {
        p3_rig_ms(&s->r);
        p3v_step(&s->sc, &s->veh, s->r.now_ms);
        gbt_integ_step(&s->vint);
    }
}

static uint8_t phase_(const gbt_node_t *n)
{
    gbt_node_status_t st;
    gbt_node_get_status(n, &st);
    return st.phase;
}

static void expect_charging_(vs_t *s)
{
    for (uint32_t i = 0u; i < 5000u && s->r.app.out.state != P3_AD_RUNNING; ++i) {
        run_(s, 1u);
    }
    CHECK_EQ(P3_AD_RUNNING, s->r.app.out.state);
    CHECK_EQ(GBT_NODE_PHASE_CHARGING, phase_(&s->r.app.node));
}

static void test_static_profile(void)
{
    gbt_vehicle_params_t vp;
    p3v_vehicle_params(&vp);
    CHECK_EQ(2500, vp.max_charge_voltage_mv);
    CHECK_EQ(500, vp.max_charge_current_ma);
    vs_t *s = calloc(1, sizeof *s);
    init_(s, P3V_TC01_NORMAL, 1);
    run_(s, 600u);
    CHECK_EQ(25, s->bhm.insulation_voltage_raw);           /* BHM 2.5 V on the wire */
    free(s);
}

static void test_tc01_normal(void)
{
    vs_t *s = calloc(1, sizeof *s);
    init_(s, P3V_TC01_NORMAL, 1);
    expect_charging_(s);
    run_(s, 500u);
    CHECK_EQ(20, s->bcl.voltage_demand_raw);
    CHECK_EQ(GBT_CURRENT_RAW_AT_0A - 5u, s->bcl.current_demand_raw);
    CHECK_EQ(GBT_BCL_MODE_CV, s->bcl.mode);
    CHECK_EQ(20, s->ccs.voltage_raw);                      /* CCS: measured 2.0 V */
    CHECK_EQ(2, GBT_CURRENT_RAW_AT_0A - s->ccs.current_raw);   /* 0.2 A */
    run_(s, 6000u);
    CHECK(s->bst_n >= 1u);
    CHECK_EQ(1u, s->bst.reason[0]);                        /* SOC target reached */
    CHECK_EQ(GBT_NODE_PHASE_END, phase_(&s->r.app.node));
    CHECK_EQ(GBT_NODE_PHASE_END, phase_(&s->veh));
    CHECK_EQ(1, s->r.conv.enables);
    CHECK(!s->r.conv.moe);
    CHECK_EQ(0u, s->r.app.out.faults);
    printf("  TC01: CCS %u x0.1 V / %u x0.1 A, BCL %u frames, END on both nodes\n", s->ccs.voltage_raw,
           GBT_CURRENT_RAW_AT_0A - s->ccs.current_raw, (unsigned)s->bcl_n);
    free(s);
}

static void test_tc02_vehicle_stop(void)
{
    vs_t *s = calloc(1, sizeof *s);
    init_(s, P3V_TC02_VEHICLE_STOP, 1);
    expect_charging_(s);
    uint32_t t = 0u;
    for (uint32_t i = 0u; i < 4000u && s->bst_n == 0u; ++i) { run_(s, 1u); t++; }
    CHECK(s->bst_n >= 1u);
    CHECK(t >= 1500u && t <= 2600u);
    run_(s, 20u);
    CHECK(!s->r.conv.moe);
    run_(s, 4000u);
    CHECK(s->cst_n >= 1u);
    CHECK_EQ(1u, s->cst.reason[3]);                        /* CST: stopped because of the vehicle */
    CHECK_EQ(GBT_NODE_PHASE_END, phase_(&s->r.app.node));
    CHECK_EQ(0u, s->r.app.out.faults);
    free(s);
}

static void test_tc03_charger_stop(void)
{
    vs_t *s = calloc(1, sizeof *s);
    init_(s, P3V_TC03_CHARGER_STOP, 1);
    expect_charging_(s);
    run_(s, 5000u);
    CHECK_EQ(P3_AD_RUNNING, s->r.app.out.state);           /* vehicle does not stop by itself */
    CHECK_EQ(0u, s->bst_n);
    p3_rig_uart_in(&s->r, "STOP");                         /* operator STOP on the G474 */
    CHECK(!s->r.conv.moe);
    run_(s, 5000u);
    CHECK(s->cst_n >= 1u);
    CHECK_EQ(1u, s->cst.reason[1]);                        /* manual stop */
    CHECK(s->bst_n >= 1u);
    CHECK_EQ(1u, s->bst.reason[3]);                        /* vehicle answers the CST */
    CHECK_EQ(GBT_NODE_PHASE_END, phase_(&s->r.app.node));
    CHECK_EQ(0u, s->r.app.out.faults);
    free(s);
}

static void test_tc04_bcl_dropout(void)
{
    vs_t *s = calloc(1, sizeof *s);
    init_(s, P3V_TC04_BCL_DROPOUT, 1);
    expect_charging_(s);
    for (uint32_t i = 0u; i < 4000u && s->sc.bcl_drop == 0u; ++i) { run_(s, 1u); }
    CHECK_EQ(1, s->sc.bcl_drop);
    const uint32_t t_last = s->t_last_bcl;
    uint32_t t_off = 0u;
    for (uint32_t i = 0u; i < 2000u && t_off == 0u; ++i) {
        run_(s, 1u);
        if (!s->r.conv.moe) { t_off = s->r.now_ms - t_last; }
    }
    CHECK(t_off >= 900u && t_off <= 1100u);
    run_(s, 100u);
    CHECK(s->cem_n >= 1u);
    CHECK_EQ(1u, s->cem.code[GBT_CEM_BCL]);
    CHECK(s->sc.bcl_dropped > 0u);
    CHECK_EQ(P3_FREEZE_P1_TIMEOUT, s->r.app.ff.trigger);
    printf("  TC04: output off %u ms after the last BCL; %u BCL frames dropped by the vehicle\n",
           (unsigned)t_off, (unsigned)s->sc.bcl_dropped);
    free(s);
}

static void test_tc05_unsupported(void)
{
    static const uint32_t sc[] = { P3V_TC05_DEMAND_5V, P3V_TC05_DEMAND_LOW_I, P3V_TC05_DEMAND_CC };
    static const uint8_t ref[] = { P3_REF_CLAMPED, P3_REF_CURRENT, P3_REF_MODE_CC };
    for (unsigned i = 0u; i < 3u; ++i) {
        vs_t *s = calloc(1, sizeof *s);
        init_(s, sc[i], 1);
        run_(s, 5000u);
        CHECK_EQ(0, s->r.conv.enables);
        CHECK(s->cst_n >= 1u);
        CHECK_EQ(ref[i], s->r.app.out.last_refusal);
        printf("  %s: refused %s, CST %u, converter starts %u\n", p3v_scenario_name(sc[i]),
               p3_ref_name(s->r.app.out.last_refusal), (unsigned)s->cst_n, (unsigned)s->r.conv.enables);
        free(s);
    }
}

static void test_tc06_demand_change_default_profile(void)
{
    vs_t *s = calloc(1, sizeof *s);
    init_(s, P3V_TC06_DEMAND_CHANGE, 1);
    expect_charging_(s);
    for (uint32_t i = 0u; i < 4000u && s->sc.changed == 0u; ++i) { run_(s, 1u); }
    run_(s, 50u);
    CHECK(!s->r.conv.moe);                                 /* 5 V not approved: stop, never 5 V */
    CHECK_EQ(P3_REF_CLAMPED, s->r.app.out.last_refusal);
    run_(s, 500u);
    CHECK(s->cst_n >= 1u);
    CHECK(p3_simconv_vload(&s->r.conv) < 2.1f);
    free(s);
}

static void test_unarmed_and_unknown(void)
{
    vs_t *s = calloc(1, sizeof *s);
    init_(s, P3V_TC01_NORMAL, 0);                          /* no ARM */
    run_(s, 5000u);
    CHECK_EQ(0, s->r.conv.enables);
    CHECK_EQ(P3_REF_NOT_ARMED, s->r.app.out.last_refusal);
    p3v_t v;
    CHECK(!p3v_init(&v, 99u, 0u));
    CHECK_EQ(P3V_TC01_NORMAL, v.scenario);
    free(s);
}

int main(void)
{
    RUN(test_static_profile);
    RUN(test_tc01_normal);
    RUN(test_tc02_vehicle_stop);
    RUN(test_tc03_charger_stop);
    RUN(test_tc04_bcl_dropout);
    RUN(test_tc05_unsupported);
    RUN(test_tc06_demand_change_default_profile);
    RUN(test_unarmed_and_unknown);
    DONE("test_p3_f103b_compat");
}
