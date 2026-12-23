/*
 * test_p3_unit.c - host unit tests of the Project 3 integration modules (pure C, no hardware):
 *   output_p2.c (converter backend / adapter state machine), p3_meas.c, p3_evlog.c (ring,
 *   freeze frame, persistence record), CCS current/voltage encoding through the UNCHANGED
 *   Project 1 charger encoder (gbt_csm_build).
 * The converter is a scripted fake (p3_conv_ops_t); see test_p3_session.c for the SIL with the
 * real Project 2 supervisor and plant.
 */
#include <stdint.h>
#include <string.h>

#include "p3_test.h"
#include "output_p2.h"
#include "p3_evlog.h"
#include "p3_meas.h"
#include "protocol/gbt_codec.h"
#include "protocol/gbt_codec_ext.h"
#include "protocol/gbt_node_internal.h"
#include "s4_config.h"

/* ---- scripted converter --------------------------------------------------------------------- */
typedef struct {
    int      posts, stops;
    uint32_t last_type, last_arg;
    int      pending;
    int      busy;          /* post refused */
    uint32_t answer;        /* result to give on poll */
    int      auto_answer;   /* answer immediately on the next poll */
    uint32_t types[32];
} fake_t;

static bool f_post(void *ctx, uint32_t type, uint32_t arg)
{
    fake_t *f = ctx;
    if (f->busy || f->pending) { return false; }
    f->pending = 1;
    f->last_type = type;
    f->last_arg = arg;
    if (f->posts < 32) { f->types[f->posts] = type; }
    f->posts++;
    return true;
}
static bool f_poll(void *ctx, uint32_t *r, uint32_t *d)
{
    fake_t *f = ctx;
    if (!f->pending || !f->auto_answer) { return false; }
    f->pending = 0;
    *r = f->answer;
    *d = 0u;
    return true;
}
static void f_stop(void *ctx) { ((fake_t *)ctx)->stops++; }

typedef struct {
    output_if_backend_t a;
    gbt_output_sink_t   sink;
    fake_t              f;
    gbt_node_t          node;
    uint32_t            now;
    p3_link_t           link;
} rig_t;

static p3_meas_t meas_ok_(uint32_t t, uint32_t conv, uint32_t run, uint32_t moe, int32_t vout, int32_t iout)
{
    p3_meas_t m;
    memset(&m, 0, sizeof m);
    m.seq = t;
    m.t_ms = t;
    m.vin_mv = 12000;
    m.vout_mv = vout;
    m.iout_ma = iout;
    m.conv_state = conv;
    m.run = run;
    m.moe = moe;
    m.mode = (conv == 0u) ? S4_MODE_OFF : S4_MODE_CLOSED_LOOP;
    m.valid = 1u;
    return m;
}

static void rig_init_(rig_t *r)
{
    memset(r, 0, sizeof *r);
    const p3_conv_ops_t ops = { f_post, f_poll, f_stop, &r->f };
    p3_out_init(&r->a, &ops, P3_VMASK_2V, NULL, NULL);
    p3_out_set_node(&r->a, &r->node);
    CHECK_EQ(GBT_HAL_OK, output_if_make_sink(&r->a, &r->sink));
    r->now = 1000u;
    p3_out_set_now(&r->a, r->now);
    const p3_meas_t m = meas_ok_(r->now, 0u, S4_RUN_IDLE, 0u, 0, 0);
    p3_out_set_meas(&r->a, &m);
    r->f.answer = S4_RES_ACCEPTED;
    r->f.auto_answer = 1;
}

static void bcl_(rig_t *r, uint32_t mv, uint32_t ma, uint8_t mode)
{
    r->node.s.bcl.voltage_demand_raw = (uint16_t)(mv / 100u);
    r->node.s.bcl.current_demand_raw = (uint16_t)(GBT_CURRENT_RAW_AT_0A - ma / 100u);
    r->node.s.bcl.mode = mode;
}

static gbt_hal_status_t apply_(rig_t *r, uint8_t en, uint32_t mv, uint32_t ma)
{
    gbt_output_cmd_t c = { 0u, en, mv, ma };
    return r->sink.apply(r->sink.ctx, &c);
}

static void tick_(rig_t *r, uint32_t ms, uint32_t conv, uint32_t run, uint32_t moe, int32_t vout, int32_t iout)
{
    for (uint32_t i = 0u; i < ms; ++i) {
        r->now++;
        const p3_meas_t m = meas_ok_(r->now, conv, run, moe, vout, iout);
        p3_out_set_meas(&r->a, &m);
        p3_out_poll(&r->a, r->now, &r->link);
    }
}

/* Drives a full start: arm, BCL 2000 mV / 500 mA CV, MODE / SET_VREF / START, RUN. */
static void start_(rig_t *r)
{
    CHECK_EQ(P3_RES_OK, p3_out_arm(&r->a, 2000u, r->now));
    bcl_(r, 2000u, 500u, GBT_BCL_MODE_CV);
    CHECK_EQ(GBT_HAL_OK, apply_(r, 1u, 2000u, 500u));
    CHECK_EQ(P3_AD_REQUESTED, r->a.state);
    tick_(r, 4, 0u, S4_RUN_IDLE, 0u, 0, 0);          /* MODE, VREF, START answered */
    CHECK_EQ(P3_AD_STARTING, r->a.state);
    tick_(r, 5, 1u, S4_RUN_RAMP, 1u, 1000, 100);
    CHECK_EQ(P3_AD_STARTING, r->a.state);
    tick_(r, 2, 2u, S4_RUN_STEADY, 1u, 2000, 198);
    CHECK_EQ(P3_AD_RUNNING, r->a.state);
}

/* ---- tests ---------------------------------------------------------------------------------- */
static void test_rounding(void)
{
    CHECK_EQ(0, p3_round_to_100(-50));
    CHECK_EQ(0, p3_round_to_100(0));
    CHECK_EQ(0, p3_round_to_100(49));
    CHECK_EQ(100, p3_round_to_100(50));
    CHECK_EQ(100, p3_round_to_100(99));
    CHECK_EQ(100, p3_round_to_100(100));
    CHECK_EQ(200, p3_round_to_100(150));
    CHECK_EQ(200, p3_round_to_100(191));
    CHECK_EQ(200, p3_round_to_100(200));
    CHECK_EQ(300, p3_round_to_100(250));
    CHECK_EQ(2000, p3_round_to_100(2014));
    CHECK_EQ(2147483600LL, p3_round_to_100(2147483647));
}

/* CCS through the unchanged Project 1 encoder: P1 truncates (mA / 100); the Project 3 feedback
 * pre-rounds to the nearest 100 mA, so the wire value is the nearest 0.1 A step. */
static void test_ccs_current_encoding(void)
{
    static const int32_t in_ma[] = { 0, 49, 50, 99, 100, 150, 191, 200, 250 };
    static const uint32_t want_dA[] = { 0, 0, 1, 1, 1, 2, 2, 2, 3 };     /* 0.1 A steps, nearest */
    static const uint32_t p1_dA[] = { 0, 0, 0, 0, 1, 1, 1, 2, 2 };       /* P1 truncation alone */
    gbt_charger_params_t cp = { 2000u, 2000u, 800u, 100u, 0x01020304u };
    gbt_node_config_t cfg = { GBT_NODE_ROLE_CHARGER, &cp, NULL, 1000u, 0u, GBT_NODE_FAILTX_OPTION_A };
    static gbt_node_t n;
    for (unsigned i = 0u; i < sizeof in_ma / sizeof in_ma[0]; ++i) {
        for (int mode = 0; mode < 2; ++mode) {
            gbt_node_init(&n, &cfg);
            n.now_ms = 5000u;
            gbt_output_fb_t fb = { 1u, 2014u, 0u, 4990u };
            fb.current_ma = (mode == 0) ? p3_round_to_100(in_ma[i]) : (uint32_t)in_ma[i];
            fb.voltage_mv = (mode == 0) ? p3_round_to_100(2014) : 2014u;
            gbt_node_set_feedback(&n, &fb);
            gbt_can_frame_t f;
            CHECK(gbt_csm_build(&n, GBT_MSG_CCS, &f) == 1u);
            gbt_ccs_t c;
            CHECK_EQ(GBT_CODEC_OK, gbt_decode_ccs(&f, &c));
            CHECK_EQ((mode == 0) ? want_dA[i] : p1_dA[i], GBT_CURRENT_RAW_AT_0A - c.current_raw);
            CHECK_EQ(20, c.voltage_raw);
            /* raw bytes: current is little-endian bytes 2..3 = 4000 - dA (direction: magnitude) */
            CHECK_EQ(c.current_raw, (uint32_t)f.data[2] | ((uint32_t)f.data[3] << 8));
        }
    }
    /* stale feedback (> 100 ms, P1 SAF-5) -> 0 V / 0 A on the wire */
    gbt_node_init(&n, &cfg);
    n.now_ms = 5000u;
    gbt_output_fb_t fb = { 1u, 2000u, 200u, 4800u };
    gbt_node_set_feedback(&n, &fb);
    gbt_can_frame_t f;
    CHECK(gbt_csm_build(&n, GBT_MSG_CCS, &f) == 1u);
    gbt_ccs_t c;
    (void)gbt_decode_ccs(&f, &c);
    CHECK_EQ(0, c.voltage_raw);
    CHECK_EQ(GBT_CURRENT_RAW_AT_0A, c.current_raw);
}

static void test_allowlist_and_envelope(void)
{
    CHECK(p3_voltage_allowed(P3_VMASK_2V, 2000u));
    CHECK(!p3_voltage_allowed(P3_VMASK_2V, 1999u));
    CHECK(!p3_voltage_allowed(P3_VMASK_2V, 2001u));
    CHECK(!p3_voltage_allowed(P3_VMASK_2V, 2100u));
    CHECK(!p3_voltage_allowed(P3_VMASK_2V, 5000u));
    CHECK(!p3_voltage_allowed(P3_VMASK_2V, 8000u));
    CHECK(p3_voltage_allowed(P3_VMASK_2V | P3_VMASK_5V, 5000u));
    CHECK(!p3_voltage_allowed(P3_VMASK_BUILD, 5000u));          /* default build */
    CHECK_EQ(300, p3_ilim_min_ma(2000u));
    CHECK_EQ(0, p3_ilim_min_ma(3000u));
    CHECK_EQ(P3_VMASK_2V, P3_VMASK_BUILD);
    CHECK_EQ(2000, P3_CHG_MAX_VOLTAGE_MV);
    CHECK_EQ(2000, P3_CHG_MIN_VOLTAGE_MV);
}

static void test_refusals(void)
{
    rig_t r;
    rig_init_(&r);
    bcl_(&r, 2000u, 500u, GBT_BCL_MODE_CV);
    CHECK_EQ(GBT_HAL_E_STATE, apply_(&r, 1u, 2000u, 500u));     /* not armed */
    CHECK_EQ(P3_REF_NOT_ARMED, r.a.last_refusal);
    CHECK_EQ(0, r.f.posts);
    CHECK_EQ(P3_RES_PARAM, p3_out_arm(&r.a, 5000u, r.now));      /* not allowlisted */
    CHECK_EQ(P3_RES_PARAM, p3_out_arm(&r.a, 2001u, r.now));
    CHECK_EQ(P3_RES_OK, p3_out_arm(&r.a, 2000u, r.now));
    bcl_(&r, 5000u, 500u, GBT_BCL_MODE_CV);
    CHECK_EQ(GBT_HAL_E_PARAM, apply_(&r, 1u, 5000u, 500u));
    CHECK_EQ(P3_REF_VOLTAGE, r.a.last_refusal);
    bcl_(&r, 2100u, 500u, GBT_BCL_MODE_CV);
    CHECK_EQ(GBT_HAL_E_PARAM, apply_(&r, 1u, 2100u, 500u));    /* never rounded to 2000 */
    CHECK_EQ(P3_REF_VOLTAGE, r.a.last_refusal);
    bcl_(&r, 5000u, 500u, GBT_BCL_MODE_CV);
    CHECK_EQ(GBT_HAL_E_PARAM, apply_(&r, 1u, 2000u, 500u));    /* P1 clamped 5000 -> 2000 */
    CHECK_EQ(P3_REF_CLAMPED, r.a.last_refusal);
    bcl_(&r, 2000u, 500u, GBT_BCL_MODE_CC);
    CHECK_EQ(GBT_HAL_E_PARAM, apply_(&r, 1u, 2000u, 500u));
    CHECK_EQ(P3_REF_MODE_CC, r.a.last_refusal);
    bcl_(&r, 2000u, 200u, GBT_BCL_MODE_CV);
    CHECK_EQ(GBT_HAL_E_PARAM, apply_(&r, 1u, 2000u, 200u));    /* below the 300 mA envelope */
    CHECK_EQ(P3_REF_CURRENT, r.a.last_refusal);
    bcl_(&r, 2000u, 0u, GBT_BCL_MODE_CV);
    CHECK_EQ(GBT_HAL_E_PARAM, apply_(&r, 1u, 2000u, 0u));      /* ZERO_CURRENT: cannot be met */
    bcl_(&r, 2000u, 300u, GBT_BCL_MODE_CV);
    CHECK_EQ(GBT_HAL_E_PARAM, apply_(&r, 1u, 2000u, 400u));    /* raised above request */
    CHECK_EQ(P3_REF_CLAMPED, r.a.last_refusal);
    /* invalid telemetry */
    p3_meas_t m = meas_ok_(r.now, 0u, 0u, 0u, 0, 0);
    m.valid = 0u;
    p3_out_set_meas(&r.a, &m);
    CHECK_EQ(GBT_HAL_E_STATE, apply_(&r, 1u, 2000u, 300u));
    CHECK_EQ(P3_REF_MEAS, r.a.last_refusal);
    /* stale telemetry */
    m = meas_ok_(r.now - 50u, 0u, 0u, 0u, 0, 0);
    p3_out_set_meas(&r.a, &m);
    CHECK_EQ(GBT_HAL_E_STATE, apply_(&r, 1u, 2000u, 300u));
    CHECK_EQ(P3_REF_MEAS, r.a.last_refusal);
    /* converter fault latched */
    m = meas_ok_(r.now, 3u, 0u, 0u, 0, 0);
    m.fault_latched = 1u << 3;
    m.mode = S4_MODE_FAULT;
    p3_out_set_meas(&r.a, &m);
    CHECK_EQ(GBT_HAL_E_STATE, apply_(&r, 1u, 2000u, 300u));
    CHECK_EQ(P3_REF_CONV_FAULT, r.a.last_refusal);
    CHECK_EQ(0, r.f.posts);
    CHECK_EQ(P3_AD_OFF, r.a.state);
    /* accepted at the envelope edge */
    m = meas_ok_(r.now, 0u, 0u, 0u, 0, 0);
    p3_out_set_meas(&r.a, &m);
    CHECK_EQ(GBT_HAL_OK, apply_(&r, 1u, 2000u, 300u));
    CHECK_EQ(P3_AD_REQUESTED, r.a.state);
}

static void test_start_sequence_and_repeat(void)
{
    rig_t r;
    rig_init_(&r);
    start_(&r);
    CHECK_EQ(3, r.f.posts);
    CHECK_EQ(S4_CMD_MODE, r.f.types[0]);
    CHECK_EQ(S4_CMD_SET_VREF, r.f.types[1]);
    CHECK_EQ(S4_CMD_START, r.f.types[2]);
    /* identical / current-only updates never restart */
    for (int i = 0; i < 5; ++i) {
        bcl_(&r, 2000u, 500u, GBT_BCL_MODE_CV);
        CHECK_EQ(GBT_HAL_OK, apply_(&r, 1u, 2000u, 500u));
        bcl_(&r, 2000u, 400u + (uint32_t)i * 100u, GBT_BCL_MODE_CV);      /* current-only change */
        CHECK_EQ(GBT_HAL_OK, apply_(&r, 1u, 2000u, 400u + (uint32_t)i * 100u));
        tick_(&r, 1, 2u, S4_RUN_STEADY, 1u, 2000, 198);
    }
    CHECK_EQ(3, r.f.posts);
    CHECK_EQ(P3_AD_RUNNING, r.a.state);
    CHECK_EQ(1, r.a.starts);
    /* normal stop */
    CHECK_EQ(GBT_HAL_OK, apply_(&r, 0u, 0u, 0u));
    CHECK_EQ(1, r.f.stops);
    CHECK_EQ(P3_AD_STOPPING, r.a.state);
    tick_(&r, 1, 0u, S4_RUN_IDLE, 0u, 0, 0);
    CHECK_EQ(P3_AD_OFF, r.a.state);
    CHECK_EQ(0, r.a.armed);
    /* no automatic restart: a new enabled command needs a new ARM */
    CHECK_EQ(GBT_HAL_E_STATE, apply_(&r, 1u, 2000u, 500u));
    CHECK_EQ(P3_REF_NOT_ARMED, r.a.last_refusal);
}

static void test_stop_during_pending_start(void)
{
    rig_t r;
    rig_init_(&r);
    r.f.auto_answer = 0;                          /* the ISR has not answered yet */
    CHECK_EQ(P3_RES_OK, p3_out_arm(&r.a, 2000u, r.now));
    bcl_(&r, 2000u, 500u, GBT_BCL_MODE_CV);
    CHECK_EQ(GBT_HAL_OK, apply_(&r, 1u, 2000u, 500u));
    tick_(&r, 1, 0u, S4_RUN_IDLE, 0u, 0, 0);
    CHECK_EQ(1, r.f.posts);                       /* MODE in flight */
    CHECK_EQ(GBT_HAL_OK, apply_(&r, 0u, 0u, 0u));  /* STOP */
    CHECK_EQ(1, r.f.stops);
    CHECK_EQ(P3_TX_NONE, r.a.tx_step);
    CHECK_EQ(P3_AD_STOPPING, r.a.state);
    r.f.answer = S4_RES_PREEMPTED;                /* ISR: stop executed first */
    r.f.auto_answer = 1;
    tick_(&r, 3, 0u, S4_RUN_IDLE, 0u, 0, 0);
    CHECK_EQ(1, r.f.posts);                       /* no SET_VREF / START issued after the stop */
    CHECK_EQ(P3_AD_OFF, r.a.state);
    CHECK_EQ(0u, r.a.faults);
}

static void test_reject_fault_clear(void)
{
    rig_t r;
    rig_init_(&r);
    CHECK_EQ(P3_RES_OK, p3_out_arm(&r.a, 2000u, r.now));
    bcl_(&r, 2000u, 500u, GBT_BCL_MODE_CV);
    r.f.answer = S4_RES_REJ_VIN;                  /* converter refuses (VIN out of window) */
    CHECK_EQ(GBT_HAL_OK, apply_(&r, 1u, 2000u, 500u));
    tick_(&r, 2, 0u, 0u, 0u, 0, 0);
    CHECK_EQ(P3_AD_FAULT, r.a.state);
    CHECK(r.a.faults & P3_FLT_CONV_REJECT);
    uint8_t reason = 0u;
    CHECK(p3_out_take_stop_request(&r.a, &reason));
    CHECK_EQ(GBT_STOP_REASON_FAULT, reason);
    CHECK(!p3_out_take_stop_request(&r.a, &reason));
    CHECK(r.f.stops >= 1);
    /* not cleared by a new BCL, a repeated start or arming */
    CHECK_EQ(GBT_HAL_E_STATE, apply_(&r, 1u, 2000u, 500u));
    CHECK_EQ(P3_REF_LATCHED, r.a.last_refusal);
    CHECK_EQ(P3_RES_STATE, p3_out_arm(&r.a, 2000u, r.now));
    /* CLEAR without a converter fault: OFF, disarmed, nothing started */
    r.f.answer = S4_RES_ACCEPTED;
    const int posts = r.f.posts;
    CHECK_EQ(P3_RES_OK, p3_out_clear(&r.a, r.now));
    CHECK_EQ(P3_AD_OFF, r.a.state);
    CHECK_EQ(0u, r.a.faults);
    CHECK_EQ(0, r.a.armed);
    tick_(&r, 10, 0u, 0u, 0u, 0, 0);
    CHECK_EQ(posts, r.f.posts);
}

static void test_conv_fault_and_p2_clear(void)
{
    rig_t r;
    rig_init_(&r);
    start_(&r);
    /* converter latches HW_OC while running */
    r.now++;
    p3_meas_t m = meas_ok_(r.now, 3u, S4_RUN_IDLE, 0u, 0, 0);
    m.fault_latched = 1u << 3;
    m.fault_primary = 3u;
    m.mode = S4_MODE_FAULT;
    p3_out_set_meas(&r.a, &m);
    p3_out_poll(&r.a, r.now, &r.link);
    CHECK_EQ(P3_AD_FAULT, r.a.state);
    CHECK(r.a.faults & P3_FLT_CONV_FAULT);
    CHECK_EQ(((1u << 3) << 8) | 3u, r.a.fault_detail);
    /* CLEAR -> Project 2 CLEAR request; result accepted -> OFF */
    const int posts = r.f.posts;
    CHECK_EQ(P3_RES_PENDING, p3_out_clear(&r.a, r.now));
    CHECK_EQ(posts + 1, r.f.posts);
    CHECK_EQ(S4_CMD_CLEAR, r.f.last_type);
    r.now++;
    m = meas_ok_(r.now, 0u, 0u, 0u, 0, 0);
    p3_out_set_meas(&r.a, &m);
    p3_out_poll(&r.a, r.now, &r.link);
    CHECK_EQ(P3_AD_OFF, r.a.state);
    CHECK_EQ(P3_RES_OK, r.a.clear_result);
    CHECK_EQ(0, r.a.armed);
    /* blocked CLEAR (Project 2 REJ_UNSAFE) keeps the fault */
    rig_t q;
    rig_init_(&q);
    start_(&q);
    q.now++;
    p3_out_set_meas(&q.a, &m);
    m.fault_latched = 1u << 6;
    m.mode = S4_MODE_FAULT;
    m.t_ms = q.now;
    p3_out_set_meas(&q.a, &m);
    p3_out_poll(&q.a, q.now, &q.link);
    q.f.answer = S4_RES_REJ_UNSAFE;
    CHECK_EQ(P3_RES_PENDING, p3_out_clear(&q.a, q.now));
    tick_(&q, 1, 3u, 0u, 0u, 0, 0);
    CHECK_EQ(P3_RES_FAULT, q.a.clear_result);
    CHECK_EQ(P3_AD_FAULT, q.a.state);
}

static void test_supervision(void)
{
    rig_t r;
    /* stale telemetry while running */
    rig_init_(&r);
    start_(&r);
    r.now += 30u;
    p3_out_poll(&r.a, r.now, &r.link);
    CHECK(r.a.faults & P3_FLT_MEAS_STALE);
    /* invalid telemetry while running */
    rig_init_(&r);
    start_(&r);
    r.now++;
    p3_meas_t m = meas_ok_(r.now, 2u, S4_RUN_STEADY, 1u, 2000, 198);
    m.valid = 0u;
    p3_out_set_meas(&r.a, &m);
    p3_out_poll(&r.a, r.now, &r.link);
    CHECK(r.a.faults & P3_FLT_MEAS_STALE);
    /* bus-off */
    rig_init_(&r);
    start_(&r);
    r.link.bus_off = 1u;
    tick_(&r, 1, 2u, S4_RUN_STEADY, 1u, 2000, 198);
    CHECK(r.a.faults & P3_FLT_BUS_OFF);
    /* communication loss backup (no BCL for 1.5 s) */
    rig_init_(&r);
    start_(&r);
    r.link.bcl_seen = 1u;
    r.link.last_bcl_ms = r.now;
    tick_(&r, 1499, 2u, S4_RUN_STEADY, 1u, 2000, 198);
    CHECK_EQ(0u, r.a.faults);
    tick_(&r, 1, 2u, S4_RUN_STEADY, 1u, 2000, 198);
    CHECK(r.a.faults & P3_FLT_COMM_LOSS);
    /* unexpected stop (MOE lost) */
    rig_init_(&r);
    start_(&r);
    tick_(&r, 1, 2u, S4_RUN_IDLE, 0u, 0, 0);
    CHECK(r.a.faults & P3_FLT_UNEXPECTED_STOP);
    /* measured current above the requested limit for 20 ms */
    rig_init_(&r);
    start_(&r);
    tick_(&r, 20, 2u, S4_RUN_STEADY, 1u, 2000, 600);   /* first sample + 19 ms */
    CHECK_EQ(0u, r.a.faults);
    tick_(&r, 1, 2u, S4_RUN_STEADY, 1u, 2000, 600);    /* 20 ms above the limit */
    CHECK(r.a.faults & P3_FLT_CURRENT_LIMIT);
    /* ISR stall */
    rig_init_(&r);
    start_(&r);
    r.now++;
    m = meas_ok_(r.now, 2u, S4_RUN_STEADY, 0u, 2000, 198);
    m.isr_stall = 1u;
    p3_out_set_meas(&r.a, &m);
    p3_out_poll(&r.a, r.now, &r.link);
    CHECK(r.a.faults & P3_FLT_ISR_STALL);
    /* start timeout: converter never reaches RUN */
    rig_init_(&r);
    CHECK_EQ(P3_RES_OK, p3_out_arm(&r.a, 2000u, r.now));
    bcl_(&r, 2000u, 500u, GBT_BCL_MODE_CV);
    CHECK_EQ(GBT_HAL_OK, apply_(&r, 1u, 2000u, 500u));
    tick_(&r, P3_START_TIMEOUT_MS + 10u, 1u, S4_RUN_RAMP, 1u, 500, 50);
    CHECK(r.a.faults & P3_FLT_START_TIMEOUT);
    /* arm expiry */
    rig_init_(&r);
    CHECK_EQ(P3_RES_OK, p3_out_arm(&r.a, 2000u, r.now));
    tick_(&r, P3_ARM_TIMEOUT_MS + 1u, 0u, 0u, 0u, 0, 0);
    CHECK_EQ(0, r.a.armed);
}

/* Regression (found by SIL TC06): Project 1 clamps a BCL above the CML maximum to the SAME command,
 * so no new seq reaches apply(); the adapter must still stop (no silent continuation). */
/* TC01 hardware failure 2026-12-23 (P3_FLT_MEAS_STALE, detail 0xFFFFFFFF): the main loop read
 * its tick (N) before copying an ISR sample stamped N+1. output_p2 freshness semantics are kept
 * unchanged; the fix is the caller ordering in main_p3.c (application tick read after the
 * telemetry snapshot, guarded by inspection T01), which guarantees sample tick <= app tick. */
static void test_meas_timestamp_order(void)
{
    rig_t r;
    /* 1. the hardware failure, reproduced: RUNNING, valid sample, seq != 0, t_ms = now + 1 */
    rig_init_(&r);
    start_(&r);
    r.now++;
    p3_meas_t m = meas_ok_(r.now + 1u, 2u, S4_RUN_STEADY, 1u, 2000, 192);
    p3_out_set_meas(&r.a, &m);
    p3_out_poll(&r.a, r.now, &r.link);
    CHECK_EQ(P3_FLT_MEAS_STALE, r.a.faults);
    CHECK_EQ(0xFFFFFFFFu, r.a.fault_detail);
    CHECK_EQ(0, r.a.armed);                                   /* fault -> DISARM preserved */
    /* 2. corrected ordering (sample tick <= app tick): no fault, still RUNNING */
    rig_init_(&r);
    start_(&r);
    for (uint32_t lag = 0u; lag <= P3_MEAS_STALE_MS; ++lag) {
        r.now++;
        m = meas_ok_(r.now - lag, 2u, S4_RUN_STEADY, 1u, 2000, 192);
        m.seq = r.now;
        p3_out_set_meas(&r.a, &m);
        p3_out_poll(&r.a, r.now, &r.link);
    }
    CHECK_EQ(0u, r.a.faults);
    CHECK_EQ(P3_AD_RUNNING, r.a.state);
    /* 3. freshness limit unchanged: 20 ms accepted, 21 ms rejected, also across the tick wrap */
    m = meas_ok_(1000u, 2u, S4_RUN_STEADY, 1u, 2000, 192);
    r.a.meas = m;
    CHECK(p3_out_meas_fresh(&r.a, 1020u, P3_MEAS_STALE_MS));
    CHECK(!p3_out_meas_fresh(&r.a, 1021u, P3_MEAS_STALE_MS));
    CHECK(!p3_out_meas_fresh(&r.a, 999u, P3_MEAS_STALE_MS));  /* sample ahead: never fresh */
    r.a.meas.t_ms = 0xFFFFFFF0u;
    CHECK(p3_out_meas_fresh(&r.a, 0x00000004u, P3_MEAS_STALE_MS));   /* age 20 over the wrap */
    CHECK(!p3_out_meas_fresh(&r.a, 0x00000005u, P3_MEAS_STALE_MS));  /* age 21 over the wrap */
    r.a.meas.t_ms = 1000u;
    r.a.meas.valid = 0u;
    CHECK(!p3_out_meas_fresh(&r.a, 1000u, P3_MEAS_STALE_MS));
    r.a.meas.valid = 1u;
    r.a.meas.seq = 0u;
    CHECK(!p3_out_meas_fresh(&r.a, 1000u, P3_MEAS_STALE_MS));
    /* 4. ARM uses the same rule: a sample ahead of the ARM tick is refused, an equal tick accepted */
    rig_init_(&r);
    m = meas_ok_(r.now + 1u, 0u, S4_RUN_IDLE, 0u, 0, 0);
    p3_out_set_meas(&r.a, &m);
    CHECK_EQ(P3_RES_MEAS, p3_out_arm(&r.a, 2000u, r.now));
    m = meas_ok_(r.now, 0u, S4_RUN_IDLE, 0u, 0, 0);
    p3_out_set_meas(&r.a, &m);
    CHECK_EQ(P3_RES_OK, p3_out_arm(&r.a, 2000u, r.now));
}

static void test_bcl_change_without_new_command(void)
{
    rig_t r;
    rig_init_(&r);
    start_(&r);
    bcl_(&r, 5000u, 500u, GBT_BCL_MODE_CV);                 /* decoded BCL changed, no apply() */
    tick_(&r, 1, 2u, S4_RUN_STEADY, 1u, 2000, 198);
    CHECK_EQ(P3_AD_STOPPING, r.a.state);
    CHECK_EQ(P3_REF_CLAMPED, r.a.last_refusal);
    uint8_t reason = 0u;
    CHECK(p3_out_take_stop_request(&r.a, &reason));
    CHECK_EQ(GBT_STOP_REASON_FAULT, reason);
    CHECK(r.f.stops >= 1);
    rig_init_(&r);
    start_(&r);
    bcl_(&r, 2000u, 500u, GBT_BCL_MODE_CC);                  /* mode switched to CC */
    tick_(&r, 1, 2u, S4_RUN_STEADY, 1u, 2000, 198);
    CHECK_EQ(P3_REF_MODE_CC, r.a.last_refusal);
    CHECK_EQ(P3_AD_STOPPING, r.a.state);
}

static void test_run_time_limit(void)
{
    rig_t r;
    rig_init_(&r);
    start_(&r);
    const uint32_t t_ack = r.a.start_ack_ms;
    tick_(&r, P3_MAX_RUN_MS - (r.now - t_ack) - 1u, 2u, S4_RUN_STEADY, 1u, 2000, 198);
    CHECK_EQ(P3_AD_RUNNING, r.a.state);
    tick_(&r, 1, 2u, S4_RUN_STEADY, 1u, 2000, 198);
    CHECK_EQ(P3_AD_STOPPING, r.a.state);
    CHECK_EQ(0u, r.a.faults);
    uint8_t reason = 0u;
    CHECK(p3_out_take_stop_request(&r.a, &reason));
    CHECK_EQ(GBT_STOP_REASON_REQUEST, reason);
    CHECK_EQ(0, r.a.armed);
}

static void test_operator_stop(void)
{
    rig_t r;
    rig_init_(&r);
    start_(&r);
    p3_out_operator_stop(&r.a, P3_SRC_UART, r.now);
    CHECK_EQ(P3_AD_STOPPING, r.a.state);
    uint8_t reason = 0u;
    CHECK(p3_out_take_stop_request(&r.a, &reason));
    CHECK_EQ(GBT_STOP_REASON_REQUEST, reason);
    tick_(&r, 1, 0u, 0u, 0u, 0, 0);
    CHECK_EQ(P3_AD_OFF, r.a.state);
    CHECK_EQ(0u, r.a.faults);
}

static void test_feedback(void)
{
    rig_t r;
    rig_init_(&r);
    p3_meas_t m = meas_ok_(r.now - 10u, 2u, S4_RUN_STEADY, 1u, 2014, 191);
    p3_out_set_meas(&r.a, &m);
    gbt_output_fb_t fb;
    CHECK_EQ(GBT_HAL_OK, r.sink.feedback(r.sink.ctx, &fb));
    CHECK_EQ(1, fb.valid);
    CHECK_EQ(r.now - 10u, fb.t_ms);               /* measurement time, not the read time */
    CHECK_EQ(2000, fb.voltage_mv);
    CHECK_EQ(200, fb.current_ma);
    m = meas_ok_(r.now, 2u, S4_RUN_STEADY, 1u, -30, -12);
    p3_out_set_meas(&r.a, &m);
    (void)r.sink.feedback(r.sink.ctx, &fb);
    CHECK_EQ(0, fb.voltage_mv);                   /* signed -> clamped at 0, no wrap */
    CHECK_EQ(0, fb.current_ma);
    m = meas_ok_(r.now - (P3_FB_MAX_AGE_MS + 1u), 2u, S4_RUN_STEADY, 1u, 2000, 200);
    p3_out_set_meas(&r.a, &m);
    (void)r.sink.feedback(r.sink.ctx, &fb);
    CHECK_EQ(0, fb.valid);                        /* stale */
    m = meas_ok_(r.now, 2u, S4_RUN_STEADY, 1u, 2000, 200);
    m.valid = 0u;
    p3_out_set_meas(&r.a, &m);
    (void)r.sink.feedback(r.sink.ctx, &fb);
    CHECK_EQ(0, fb.valid);                        /* invalid */
}

static void test_meas_from_status(void)
{
    s4_status_t st;
    memset(&st, 0, sizeof st);
    p3_meas_t m;
    p3_meas_from_status(&m, &st, 7u);
    CHECK_EQ(0, m.valid);                          /* no tick yet */
    st.isr_count = 10u;
    st.vin_mv = 12000;
    st.vout_load_mv = 1995;
    st.iout_ma = 191;
    p3_meas_from_status(&m, &st, 7u);
    CHECK_EQ(1, m.valid);
    CHECK_EQ(7, m.t_ms);
    CHECK_EQ(10, m.seq);
    CHECK_EQ(1995, m.vout_mv);
    st.iout_ma = (int32_t)(-2147483647 - 1);       /* s4_milli of a non-finite value */
    p3_meas_from_status(&m, &st, 7u);
    CHECK_EQ(0, m.valid);
    st.iout_ma = 191;
    st.meas_status = 3u;
    p3_meas_from_status(&m, &st, 7u);
    CHECK_EQ(0, m.valid);
    st.meas_status = 0u;
    st.isr_stall = 1u;
    p3_meas_from_status(&m, &st, 7u);
    CHECK_EQ(0, m.valid);
    st.isr_stall = 0u;
    st.init_err = 1u;
    p3_meas_from_status(&m, &st, 7u);
    CHECK_EQ(0, m.valid);
}

static void test_evlog_wrap(void)
{
    static p3_evlog_t l;
    p3_evlog_init(&l);
    p3_event_t e;
    CHECK(!p3_evlog_get(&l, 0u, &e));
    for (uint32_t i = 0u; i < 10u; ++i) {
        p3_evlog_add(&l, i, P3_EV_P1_STEP, 0u, (uint16_t)i, i);
    }
    CHECK_EQ(10, p3_evlog_count(&l));
    CHECK(p3_evlog_get(&l, 0u, &e));
    CHECK_EQ(0, e.arg);
    for (uint32_t i = 10u; i < 100u; ++i) {
        p3_evlog_add(&l, i, P3_EV_P1_STEP, 0u, (uint16_t)i, i);
    }
    CHECK_EQ(64, p3_evlog_count(&l));
    CHECK_EQ(100, l.total);
    CHECK(p3_evlog_get(&l, 0u, &e));
    CHECK_EQ(36, e.arg);                           /* oldest held */
    CHECK(p3_evlog_get(&l, 63u, &e));
    CHECK_EQ(99, e.arg);                           /* newest */
    CHECK(!p3_evlog_get(&l, 64u, &e));
}

static void test_freeze_and_persist(void)
{
    p3_freeze_t ff;
    memset(&ff, 0, sizeof ff);
    ff.valid = 1u;
    ff.trigger = P3_FREEZE_CONV_FAULT;
    ff.meas.vout_mv = 2014;
    p3_freeze_seal(&ff);
    CHECK(p3_freeze_check(&ff));
    p3_freeze_t bad = ff;
    bad.meas.vout_mv = 2015;
    CHECK(!p3_freeze_check(&bad));
    CHECK_EQ(0xCBF43926u, p3_crc32("123456789", 9u));   /* CRC-32/IEEE check value */
    p3_persist_rec_t rec;
    p3_persist_encode(&ff, &rec);
    p3_freeze_t out;
    CHECK(p3_persist_decode(&rec, &out));
    CHECK_EQ(2014, out.meas.vout_mv);
    p3_persist_rec_t r2 = rec;
    ((uint8_t *)&r2)[20] ^= 0x01u;                 /* one bit flipped */
    CHECK(!p3_persist_decode(&r2, &out));
    r2 = rec;
    r2.version = 2u;
    CHECK(!p3_persist_decode(&r2, &out));
    memset(&r2, 0xFF, sizeof r2);                  /* erased flash */
    CHECK(!p3_persist_decode(&r2, &out));
}

int main(void)
{
    RUN(test_rounding);
    RUN(test_ccs_current_encoding);
    RUN(test_allowlist_and_envelope);
    RUN(test_refusals);
    RUN(test_start_sequence_and_repeat);
    RUN(test_stop_during_pending_start);
    RUN(test_reject_fault_clear);
    RUN(test_conv_fault_and_p2_clear);
    RUN(test_supervision);
    RUN(test_meas_timestamp_order);
    RUN(test_bcl_change_without_new_command);
    RUN(test_run_time_limit);
    RUN(test_operator_stop);
    RUN(test_feedback);
    RUN(test_meas_from_status);
    RUN(test_evlog_wrap);
    RUN(test_freeze_and_persist);
    DONE("test_p3_unit");
}
