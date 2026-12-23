/*
 * test_p3_session.c - SOFTWARE-IN-THE-LOOP (host, simulated converter, simulated CAN bus).
 *
 *   charger : the Project 3 application (p3_app: unchanged Project 1 charger node + integration
 *             loop + output_p2 backend + diagnostics), as in the firmware
 *   vehicle : the unchanged Project 1 VEHICLE state machine (gbt_vehicle_sm.c) with its own
 *             integration loop, on the Project 1 fake HAL / simulated bus
 *   converter: the unchanged Project 2 supervisor (s4_ctrl, cl_ctrl, Stage 1 converter/PI/fault)
 *             on the frozen Stage 1 averaged plant (10.1 ohm, 12 V)
 * Nothing here is a hardware result.
 */
#include <stdio.h>
#include <string.h>

#include "p3_test.h"
#include "p3_rig.h"
#include "protocol/gbt_codec.h"
#include "protocol/gbt_codec_ext.h"
#include "protocol/gbt_id.h"
#include "s4_config.h"

typedef struct {
    p3_rig_t       r;
    gbt_node_t     veh;
    gbt_integ_t    vint;
    gbt_vehicle_params_t vp;
    gbt_node_config_t vcfg;
    gbt_vehicle_demand_t dem;
    uint32_t       ccs_n;
    gbt_ccs_t      ccs_last;
    uint32_t       cst_n, cem_n, csd_n;
    uint32_t       chm_n;        /* CHM frames sent by the charger */
    gbt_stop_t     cst_last;
    int            drop_bcl;     /* vehicle -> charger BCL frames dropped */
} sess_t;

static gbt_hal_status_t vsink_apply_(void *ctx, const gbt_output_cmd_t *c) { (void)ctx; (void)c; return GBT_HAL_OK; }
static gbt_hal_status_t vsink_fb_(void *ctx, gbt_output_fb_t *fb) { (void)ctx; memset(fb, 0, sizeof *fb); return GBT_HAL_OK; }

static uint8_t bus_filter_(void *ctx, uint8_t from, const gbt_can_frame_t *f)
{
    sess_t *s = ctx;
    gbt_msg_t m;
    if (from == 0u && gbt_id_classify(f->id, &m) == GBT_ID_OK) {
        if (m == GBT_MSG_CHM) {
            s->chm_n++;
        } else if (m == GBT_MSG_CCS) {
            s->ccs_n++;
            (void)gbt_decode_ccs(f, &s->ccs_last);
        } else if (m == GBT_MSG_CST) {
            s->cst_n++;
            (void)gbt_decode_cst(f, &s->cst_last);
        } else if (m == GBT_MSG_CEM) {
            s->cem_n++;
        } else if (m == GBT_MSG_CSD) {
            s->csd_n++;
        }
    }
    if (from == 1u && s->drop_bcl && gbt_id_classify(f->id, &m) == GBT_ID_OK && m == GBT_MSG_BCL) {
        return 0u;
    }
    return 1u;
}

static void sess_init_(sess_t *s, uint32_t vmask, uint32_t dem_mv, uint32_t dem_ma, uint8_t mode)
{
    memset(s, 0, sizeof *s);
    CHECK(p3_rig_init(&s->r, vmask));
    s->r.bus.filter = bus_filter_;
    s->r.bus.filter_ctx = s;
    /* Bench vehicle: 2.0 V "battery", within the bench charger window (docs/ARCHITECTURE.md). */
    s->vp.battery_type = 0x03u;
    s->vp.rated_capacity_mah = 1000u;
    s->vp.rated_voltage_mv = 2000u;
    s->vp.max_cell_voltage_mv = 2500u;
    s->vp.max_charge_current_ma = 500u;
    s->vp.nominal_energy_wh = 100u;
    s->vp.max_charge_voltage_mv = 2500u;
    s->vp.max_cell_temp_c = 50;
    s->vp.initial_soc_permille = 500u;
    s->vcfg.role = GBT_NODE_ROLE_VEHICLE;
    s->vcfg.vehicle = &s->vp;
    s->vcfg.t_handle_ms = 1000u;
    s->vcfg.apply_fail_tx_policy = GBT_NODE_FAILTX_OPTION_A;
    const gbt_output_sink_t vs = { vsink_apply_, vsink_fb_, NULL };
    CHECK_EQ(GBT_HAL_OK, gbt_integ_attach(&s->vint, &s->veh, &s->r.hal_peer, &s->vcfg, &vs));
    s->dem.voltage_mv = dem_mv;
    s->dem.current_ma = dem_ma;
    s->dem.mode = mode;
    s->dem.soc_permille = 500u;
    gbt_node_set_vehicle_demand(&s->veh, &s->dem);
    gbt_node_set_connected(&s->veh, 1u, s->r.now_ms);
}

static void run_(sess_t *s, uint32_t ms)
{
    for (uint32_t i = 0u; i < ms; ++i) {
        p3_rig_ms(&s->r);
        gbt_integ_step(&s->vint);
    }
}

static uint8_t phase_(const gbt_node_t *n)
{
    gbt_node_status_t st;
    gbt_node_get_status(n, &st);
    return st.phase;
}

static bool run_until_(sess_t *s, uint32_t max_ms, uint8_t ad_state)
{
    for (uint32_t i = 0u; i < max_ms; ++i) {
        run_(s, 1u);
        if (s->r.app.out.state == ad_state) {
            return true;
        }
    }
    return false;
}

/* RESTART regression (HW3-P2): after a session reached END, RESTART must start a NEW session
 * (HANDSHAKE, CHM transmitted again), not leave the node in IDLE. The new session is unarmed: the
 * adapter refuses the first enable command (built from the valid 2.0 V CV BCL) with NOT_ARMED, the
 * converter is never started and MOE stays 0 throughout. Unchanged Project 1 behaviour for a
 * refused command, identical to a boot-time unarmed session: the refusal happens in C09 on the
 * first BCL, the charger sends CST (STOPPING, never CHARGING) and both nodes end in EXIT.
 * Caller: the charger node is right after an accepted RESTART; the vehicle node is in END/EXIT. */
static void second_unarmed_session_(sess_t *s)
{
    const uint32_t enables0 = s->r.conv.enables;
    const uint32_t refusals0 = s->r.app.out.refusals;
    const uint32_t chm0 = s->chm_n;
    const uint32_t cst0 = s->cst_n;
    CHECK_EQ(GBT_NODE_PHASE_HANDSHAKE, phase_(&s->r.app.node));   /* not IDLE */
    CHECK_EQ(0, s->r.app.out.armed);                               /* RESTART never arms */
    CHECK_EQ(P3_AD_OFF, s->r.app.out.state);
    /* a second RESTART is rejected while the new session runs (eligibility unchanged) */
    p3_rig_uart_clear(&s->r);
    p3_rig_uart_in(&s->r, "RESTART");
    run_(s, 2u);
    CHECK(p3_rig_uart_find(&s->r, "ERR RESTART") != NULL);
    CHECK_EQ(GBT_NODE_PHASE_HANDSHAKE, phase_(&s->r.app.node));
    /* vehicle reset (F103 B): fresh vehicle session waiting for CHM; demand re-applied before the
     * connection, as main_f103b.c does at boot (gbt_node_restart_session() clears it) */
    CHECK(gbt_node_restart_session(&s->veh, s->r.now_ms));
    gbt_node_set_vehicle_demand(&s->veh, &s->dem);
    gbt_node_set_connected(&s->veh, 1u, s->r.now_ms);
    bool seen_stopping = false;
    bool seen_charging = false;
    bool running = false;
    bool moe = false;
    for (uint32_t i = 0u; i < 8000u; ++i) {
        run_(s, 1u);
        seen_stopping = seen_stopping || (phase_(&s->r.app.node) == GBT_NODE_PHASE_STOPPING);
        seen_charging = seen_charging || (phase_(&s->r.app.node) == GBT_NODE_PHASE_CHARGING);
        running = running || (s->r.app.out.state == P3_AD_RUNNING);
        moe = moe || s->r.conv.moe || (s->r.app.out.meas.moe != 0u);
    }
    CHECK(s->chm_n > chm0);                                        /* CHM transmission resumed */
    CHECK_EQ(20, s->r.app.node.s.bcl.voltage_demand_raw);         /* valid BCL demand: 2.0 V CV */
    CHECK_EQ(GBT_BCL_MODE_CV, s->r.app.node.s.bcl.mode);
    CHECK(s->r.app.out.refusals > refusals0);
    CHECK_EQ(P3_REF_NOT_ARMED, s->r.app.out.last_refusal);
    CHECK(!running);
    CHECK(!moe);
    CHECK_EQ(enables0, s->r.conv.enables);                         /* converter never started */
    CHECK_EQ(0, s->r.app.out.armed);
    CHECK_EQ(P3_AD_OFF, s->r.app.out.state);
    CHECK_EQ(0u, s->r.app.out.faults);
    CHECK(s->r.app.node.diag.output_failures >= 1u);               /* refusal reported to P1 */
    CHECK(seen_stopping);                                          /* CST path */
    CHECK(!seen_charging);
    CHECK(s->cst_n > cst0);
    CHECK_EQ(GBT_NODE_PHASE_EXIT, phase_(&s->r.app.node));        /* terminal: RESTART-eligible */
    printf("  restart: second session CHM %u, refusals %u (NOT_ARMED), final phase %u\n",
           (unsigned)(s->chm_n - chm0), (unsigned)(s->r.app.out.refusals - refusals0),
           (unsigned)phase_(&s->r.app.node));
}

/* TC01 equivalent with the Project 1 vehicle: full session at 2.0 V, measured CCS, normal end. */
static void test_normal_session(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    p3_rig_uart_in(&s.r, "ARM 2000");
    run_(&s, 1u);
    CHECK(p3_rig_uart_find(&s.r, "OK ARM") != NULL);
    CHECK(run_until_(&s, 5000u, P3_AD_RUNNING));
    CHECK_EQ(GBT_NODE_PHASE_CHARGING, phase_(&s.r.app.node));
    run_(&s, 500u);
    CHECK_EQ(P3_AD_RUNNING, s.r.app.out.state);
    CHECK_EQ(1, s.r.conv.enables);
    const float vl = p3_simconv_vload(&s.r.conv);
    CHECK(vl > 1.95f && vl < 2.05f);
    CHECK(s.ccs_n > 3u);
    CHECK_EQ(20, s.ccs_last.voltage_raw);                       /* 2.0 V measured */
    CHECK_EQ(2, GBT_CURRENT_RAW_AT_0A - s.ccs_last.current_raw); /* 0.2 A measured (2 V / 10.1 ohm) */
    CHECK(s.r.app.out.meas.iout_ma > 180 && s.r.app.out.meas.iout_ma < 215);
    /* vehicle stop (BST) */
    gbt_node_request_stop(&s.veh, GBT_STOP_REASON_REQUEST, s.r.now_ms);
    uint32_t t_off = 0u;
    for (uint32_t i = 0u; i < 200u && t_off == 0u; ++i) {
        run_(&s, 1u);
        if (!s.r.conv.moe) { t_off = i + 1u; }
    }
    CHECK(t_off > 0u && t_off <= 20u);
    run_(&s, 3000u);
    CHECK_EQ(GBT_NODE_PHASE_END, phase_(&s.r.app.node));
    CHECK_EQ(P3_AD_OFF, s.r.app.out.state);
    CHECK_EQ(0u, s.r.app.out.faults);
    CHECK_EQ(0, s.r.app.out.armed);
    CHECK_EQ(1, s.r.conv.enables);
    CHECK(s.csd_n >= 1u);
    printf("  normal: CCS frames %u, off %u ms after BST, vload %.3f V, iout %d mA\n",
           (unsigned)s.ccs_n, (unsigned)t_off, (double)vl, (int)s.r.app.out.meas.iout_ma);
    /* RESTART needs END/EXIT; the new session does not start the converter without ARM */
    p3_rig_uart_clear(&s.r);
    p3_rig_uart_in(&s.r, "RESTART");
    run_(&s, 2u);
    CHECK(p3_rig_uart_find(&s.r, "OK RESTART") != NULL);
    second_unarmed_session_(&s);
    /* Demo order HW3-P2 -> TC01: RESTART from EXIT, operator ARM, vehicle reset -> 2.0 V again */
    p3_rig_uart_clear(&s.r);
    p3_rig_uart_in(&s.r, "RESTART");
    run_(&s, 2u);
    CHECK(p3_rig_uart_find(&s.r, "OK RESTART") != NULL);
    CHECK_EQ(GBT_NODE_PHASE_HANDSHAKE, phase_(&s.r.app.node));
    CHECK_EQ(0, s.r.app.out.armed);
    p3_rig_uart_in(&s.r, "ARM 2000");
    run_(&s, 1u);
    CHECK(p3_rig_uart_find(&s.r, "OK ARM") != NULL);
    CHECK(gbt_node_restart_session(&s.veh, s.r.now_ms));
    gbt_node_set_vehicle_demand(&s.veh, &s.dem);
    gbt_node_set_connected(&s.veh, 1u, s.r.now_ms);
    CHECK(run_until_(&s, 5000u, P3_AD_RUNNING));
    CHECK_EQ(GBT_NODE_PHASE_CHARGING, phase_(&s.r.app.node));
    run_(&s, 500u);
    CHECK_EQ(2, s.r.conv.enables);
    const float vl3 = p3_simconv_vload(&s.r.conv);
    CHECK(vl3 > 1.95f && vl3 < 2.05f);
    gbt_node_request_stop(&s.veh, GBT_STOP_REASON_REQUEST, s.r.now_ms);
    run_(&s, 3000u);
    CHECK(!s.r.conv.moe);
    CHECK_EQ(GBT_NODE_PHASE_END, phase_(&s.r.app.node));
    CHECK_EQ(P3_AD_OFF, s.r.app.out.state);
    CHECK_EQ(0u, s.r.app.out.faults);
    CHECK_EQ(0, s.r.app.out.armed);
    printf("  restart: third (armed) session vload %.3f V, END\n", (double)vl3);
}

/* A valid session without ARM must not start the converter. */
static void test_unarmed_session(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    run_(&s, 5000u);
    CHECK_EQ(0, s.r.conv.enables);
    CHECK_EQ(P3_REF_NOT_ARMED, s.r.app.out.last_refusal);
    CHECK(s.cst_n >= 1u);                                       /* charger stop (output failure) */
    CHECK(!s.r.conv.moe);
}

/* RESTART is rejected while a session is in progress (not END/EXIT): no state change. */
static void test_restart_rejected(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    run_(&s, 1u);
    CHECK_EQ(GBT_NODE_PHASE_HANDSHAKE, phase_(&s.r.app.node));
    p3_rig_uart_in(&s.r, "RESTART");
    run_(&s, 2u);
    CHECK(p3_rig_uart_find(&s.r, "ERR RESTART") != NULL);
    CHECK_EQ(0u, s.r.app.restarts);
    run_(&s, 5000u);                                            /* the session continues as before */
    CHECK_EQ(P3_REF_NOT_ARMED, s.r.app.out.last_refusal);
    CHECK_EQ(0, s.r.conv.enables);
}

/* TC04 equivalent: BCL lost -> TO-14 (1 s) -> CEM, converter off, freeze frame. */
static void test_bcl_timeout(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    p3_rig_uart_in(&s.r, "ARM 2000");
    CHECK(run_until_(&s, 5000u, P3_AD_RUNNING));
    run_(&s, 200u);
    s.drop_bcl = 1;
    const uint32_t t0 = s.r.now_ms;
    uint32_t t_off = 0u;
    for (uint32_t i = 0u; i < 2000u && t_off == 0u; ++i) {
        run_(&s, 1u);
        if (!s.r.conv.moe) { t_off = s.r.now_ms - t0; }
    }
    CHECK(t_off >= 900u && t_off <= 1100u);
    run_(&s, 50u);
    CHECK(s.cem_n >= 1u);
    CHECK_EQ(GBT_NODE_PHASE_TIMEOUT, phase_(&s.r.app.node));
    CHECK(s.r.app.ff.valid == 1u);
    CHECK_EQ(P3_FREEZE_P1_TIMEOUT, s.r.app.ff.trigger);
    CHECK(p3_freeze_check(&s.r.app.ff));
    CHECK_EQ(0u, s.r.app.out.faults & P3_FLT_COMM_LOSS);        /* P1 TO-14 acted first */
    printf("  BCL timeout: output off %u ms after the last BCL\n", (unsigned)t_off);
}

/* P2 -> P1: hardware overcurrent (COMP1 -> break) while charging -> CST (fault), latched. */
static void test_hw_overcurrent(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    p3_rig_uart_in(&s.r, "ARM 2000");
    CHECK(run_until_(&s, 5000u, P3_AD_RUNNING));
    s.r.conv.comp_force = true;                                 /* COMP1 high */
    run_(&s, 5u);
    CHECK(!s.r.conv.moe);
    CHECK(s.r.app.out.faults & P3_FLT_CONV_FAULT);
    CHECK(s.r.app.out.meas.fault_latched & (1u << 3));          /* FAULT_HW_OC */
    run_(&s, 200u);
    CHECK(s.cst_n >= 1u);
    CHECK_EQ(1u, s.cst_last.reason[2]);                         /* SPN3521 fault stop */
    CHECK(s.r.app.ff.valid == 1u);
    /* CLEAR refused while COMP1 is still high (Project 2 blockers) */
    s.r.conv.comp_force = false;
    p3_rig_uart_clear(&s.r);
    p3_rig_uart_in(&s.r, "CLEAR");
    run_(&s, 5u);
    CHECK(p3_rig_uart_find(&s.r, "OK CLEAR result=PENDING") != NULL);
    CHECK_EQ(P3_RES_OK, s.r.app.out.clear_result);
    CHECK_EQ(P3_AD_OFF, s.r.app.out.state);
    CHECK_EQ(0u, s.r.app.out.meas.fault_latched);
    CHECK_EQ(0u, s.r.app.ff.valid);                             /* freeze frame reset by CLEAR */
    run_(&s, 500u);
    CHECK_EQ(1, s.r.conv.enables);                              /* no restart after CLEAR */
}

/* P2 software overcurrent: load short (1 ohm at 2 V -> 2 A average) -> OUT_OC or HW_OC. */
static void test_load_overcurrent(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    p3_rig_uart_in(&s.r, "ARM 2000");
    CHECK(run_until_(&s, 5000u, P3_AD_RUNNING));
    p3_simconv_set_load(&s.r.conv, 1.0);
    run_(&s, 20u);
    CHECK(!s.r.conv.moe);
    CHECK(s.r.app.out.faults != 0u);
    CHECK(s.r.app.out.meas.fault_latched != 0u || (s.r.app.out.faults & P3_FLT_CURRENT_LIMIT));
    printf("  load short: adapter faults 0x%x, converter latched 0x%x\n",
           (unsigned)s.r.app.out.faults, (unsigned)s.r.app.out.meas.fault_latched);
}

/* Charger-initiated stop from the diagnostic interface (TC03 equivalent). */
static void test_uart_stop(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    p3_rig_uart_in(&s.r, "ARM 2000");
    CHECK(run_until_(&s, 5000u, P3_AD_RUNNING));
    p3_rig_uart_in(&s.r, "STOP");
    CHECK(!s.r.conv.moe);                                        /* immediate */
    run_(&s, 300u);
    CHECK(s.cst_n >= 1u);
    CHECK_EQ(1u, s.cst_last.reason[1]);                          /* SPN3521 manual stop */
    CHECK_EQ(0u, s.r.app.out.faults);
    run_(&s, 3000u);
    CHECK_EQ(GBT_NODE_PHASE_END, phase_(&s.r.app.node));
}

/* CAN RX overflow while charging: Project 1 T-5 stop; bus-off: adapter BUS_OFF fault. */
static void test_can_failures(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    p3_rig_uart_in(&s.r, "ARM 2000");
    CHECK(run_until_(&s, 5000u, P3_AD_RUNNING));
    CHECK_EQ(GBT_HAL_OK, gbt_fake_hal_inject_overflow(&s.r.hal_chg, 1u));
    run_(&s, 20u);
    CHECK(!s.r.conv.moe);
    CHECK(s.cst_n >= 1u);

    static sess_t b;
    sess_init_(&b, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    p3_rig_uart_in(&b.r, "ARM 2000");
    CHECK(run_until_(&b, 5000u, P3_AD_RUNNING));
    b.r.hal_chg.status.state = GBT_CAN_STATE_BUS_OFF;
    (void)gbt_fake_hal_set_tx_status(&b.r.hal_chg, GBT_HAL_E_BUS_OFF);
    run_(&b, 3u);
    CHECK(!b.r.conv.moe);
    CHECK(b.r.app.out.faults & P3_FLT_BUS_OFF);
}

/* Control ISR stall and invalid measurement while charging. */
static void test_isr_stall_and_meas(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    p3_rig_uart_in(&s.r, "ARM 2000");
    CHECK(run_until_(&s, 5000u, P3_AD_RUNNING));
    s.r.conv.stalled = true;
    s.r.conv.stall_t_ms = s.r.now_ms;
    run_(&s, 30u);
    CHECK(!s.r.conv.moe);
    CHECK(s.r.app.out.faults & (P3_FLT_ISR_STALL | P3_FLT_MEAS_STALE));

    static sess_t m;
    sess_init_(&m, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    p3_rig_uart_in(&m.r, "ARM 2000");
    CHECK(run_until_(&m, 5000u, P3_AD_RUNNING));
    m.r.conv.meas_bad = true;
    run_(&m, 5u);
    CHECK(!m.r.conv.moe);
    CHECK(m.r.app.out.faults != 0u);
}

/* TC05 equivalent: unsupported demands are refused, nothing is enabled. */
static void test_out_of_range(void)
{
    static const uint32_t mv[] = { 5000u, 2100u, 1900u, 2000u };
    static const uint32_t ma[] = { 500u, 500u, 500u, 200u };
    for (unsigned i = 0u; i < 4u; ++i) {
        static sess_t s;
        sess_init_(&s, P3_VMASK_2V, mv[i], ma[i], GBT_BCL_MODE_CV);
        p3_rig_uart_in(&s.r, "ARM 2000");
        run_(&s, 5000u);
        CHECK_EQ(0, s.r.conv.enables);
        CHECK(s.cst_n >= 1u);
        printf("  demand %u mV / %u mA: refusal %s, CST %u\n", (unsigned)mv[i], (unsigned)ma[i],
               p3_ref_name(s.r.app.out.last_refusal), (unsigned)s.cst_n);
    }
    static sess_t c;
    sess_init_(&c, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CC);
    p3_rig_uart_in(&c.r, "ARM 2000");
    run_(&c, 5000u);
    CHECK_EQ(0, c.r.conv.enables);
    CHECK_EQ(P3_REF_MODE_CC, c.r.app.out.last_refusal);
}

/* TC06 equivalent (SIMULATION ONLY, 5 V point enabled in this host profile): 2 V -> 5 V
 * tracking without a restart; the default firmware build refuses 5 V. */
static void test_demand_change(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V | P3_VMASK_5V, 2000u, 700u, GBT_BCL_MODE_CV);
    s.r.app.cp.max_voltage_mv = 5000u;                          /* host profile with 5 V */
    s.vp.max_charge_voltage_mv = 6000u;
    s.vp.max_charge_current_ma = 800u;                          /* BCP clamp above the 5 V envelope */
    p3_rig_uart_in(&s.r, "ARM 5000");
    CHECK(run_until_(&s, 5000u, P3_AD_RUNNING));
    run_(&s, 300u);
    s.dem.voltage_mv = 5000u;
    gbt_node_set_vehicle_demand(&s.veh, &s.dem);
    run_(&s, 800u);
    const float vl = p3_simconv_vload(&s.r.conv);
    CHECK(vl > 4.9f && vl < 5.1f);
    CHECK_EQ(1, s.r.conv.enables);                              /* no restart */
    CHECK_EQ(P3_AD_RUNNING, s.r.app.out.state);
    CHECK_EQ(50, s.ccs_last.voltage_raw);
    printf("  demand change 2 V -> 5 V (sim): vload %.3f V, CCS %u x0.1 V\n", (double)vl,
           (unsigned)s.ccs_last.voltage_raw);
    /* an unsupported change (2.5 V) stops the session; never rounded */
    s.dem.voltage_mv = 2500u;
    gbt_node_set_vehicle_demand(&s.veh, &s.dem);
    run_(&s, 300u);
    CHECK(!s.r.conv.moe);
    CHECK_EQ(P3_REF_VOLTAGE, s.r.app.out.last_refusal);
}

/* Diagnostic parser. */
static void test_diag(void)
{
    static sess_t s;
    sess_init_(&s, P3_VMASK_2V, 2000u, 500u, GBT_BCL_MODE_CV);
    p3_rig_t *r = &s.r;
    p3_rig_uart_in(r, "PING");
    run_(&s, 1u);
    CHECK(p3_rig_uart_find(r, "OK PING") != NULL);
    p3_rig_uart_in(r, "BOGUS");
    run_(&s, 1u);
    CHECK(p3_rig_uart_find(r, "ERR UNKNOWN") != NULL);
    p3_rig_uart_in(r, "PING 1");
    run_(&s, 1u);
    CHECK(p3_rig_uart_find(r, "ERR PARAM") != NULL);
    p3_rig_uart_in(r, "ARM x");
    run_(&s, 1u);
    p3_rig_uart_in(r, "ARM 1234");
    run_(&s, 1u);
    CHECK(p3_rig_uart_find(r, "ERR ARM result=PARAM") != NULL);
    char longl[200];
    memset(longl, 'A', sizeof longl - 1u);
    longl[sizeof longl - 1u] = '\0';
    p3_rig_uart_in(r, longl);
    run_(&s, 1u);
    CHECK(p3_rig_uart_find(r, "ERR TOOLONG") != NULL);
    p3_rig_uart_in(r, "PI\x01NG");
    run_(&s, 1u);
    p3_rig_uart_clear(r);
    p3_rig_uart_in(r, "STATUS");
    run_(&s, 3u);
    CHECK(p3_rig_uart_find(r, "D P1 ") != NULL);
    CHECK(p3_rig_uart_find(r, "D CONV ") != NULL);
    CHECK(p3_rig_uart_find(r, "D CAN ") != NULL);
    CHECK(p3_rig_uart_find(r, "D SYS ") != NULL);
    CHECK(p3_rig_uart_find(r, "OK STATUS") != NULL);
    /* busy + STOP priority: STOP while EVENTS streams */
    p3_rig_uart_clear(r);
    r->uart_full = true;
    p3_rig_uart_in(r, "EVENTS");
    p3_rig_uart_in(r, "VERSION");
    p3_rig_uart_in(r, "STOP");
    CHECK_EQ(1u, s.r.app.out.stops);                            /* executed immediately */
    run_(&s, 2u);
    r->uart_full = false;
    run_(&s, 40u);
    CHECK(p3_rig_uart_find(r, "OK EVENTS") != NULL);
    CHECK(p3_rig_uart_find(r, "ERR BUSY") != NULL);
    CHECK(p3_rig_uart_find(r, "OK STOP") != NULL);
    p3_rig_uart_in(r, "VERSION");
    run_(&s, 3u);
    CHECK(p3_rig_uart_find(r, "D VERSION fw=0.1.0") != NULL);
    p3_rig_uart_in(r, "FREEZE");
    run_(&s, 3u);
    CHECK(p3_rig_uart_find(r, "OK FREEZE valid=0") != NULL);
    p3_rig_uart_in(r, "FAULT");
    p3_rig_uart_in(r, "ADC");
    p3_rig_uart_in(r, "NVIC");
    run_(&s, 5u);
    CHECK(p3_rig_uart_find(r, "OK FAULT") != NULL);
    CHECK(p3_rig_uart_find(r, "ERR BUSY") != NULL);             /* ADC arrived while FAULT busy */
    p3_rig_uart_in(r, "NVIC");
    run_(&s, 3u);
    CHECK(p3_rig_uart_find(r, "OK NVIC") != NULL);
    CHECK(s.r.app.diag.tx_retries > 0u);
}

int main(void)
{
    RUN(test_normal_session);
    RUN(test_unarmed_session);
    RUN(test_restart_rejected);
    RUN(test_bcl_timeout);
    RUN(test_hw_overcurrent);
    RUN(test_load_overcurrent);
    RUN(test_uart_stop);
    RUN(test_can_failures);
    RUN(test_isr_stall_and_meas);
    RUN(test_out_of_range);
    RUN(test_demand_change);
    RUN(test_diag);
    DONE("test_p3_session");
}
