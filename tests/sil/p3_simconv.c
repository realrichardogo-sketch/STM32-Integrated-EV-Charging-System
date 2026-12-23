/* p3_simconv.c - see p3_simconv.h (SIMULATION ONLY) */
#include "p3_simconv.h"

#include <math.h>
#include <string.h>

#include "board.h"
#include "config.h"
#include "meas.h"
#include "p3_meas.h"
#include "s4_config.h"

#define P3_SIM_HW_OC_A (1.5)   /* COMP1 threshold (S22_OC_TRIP_PIN_V / gain) */

static s4_config_t cfg_(void)
{
    const s4_config_t c = { S4_PROFILE_INTEGRATION, S4_CAP_ADC_MONITOR | S4_CAP_CLOSED_LOOP, 4500u,
                            S4_OL_RUN_TICKS_DEFAULT, S4_BENCH_RUN_TICKS_DEFAULT };
    return c;
}

void p3_simconv_init(p3_simconv_t *s, double vin_v, double r_load_ohm)
{
    memset(s, 0, sizeof *s);
    const s4_config_t c = cfg_();
    (void)s4_ctrl_init(&s->c, &c);
    buck_params_t bp;
    (void)buck_params_default(&bp);
    bp.r_load_ohm = r_load_ohm;
    (void)buck_init(&s->plant, &bp);
    s->vin_v = vin_v;
}

void p3_simconv_set_load(p3_simconv_t *s, double r_load_ohm)
{
    s->plant.p.r_load_ohm = r_load_ohm;
}

float p3_simconv_vload(const p3_simconv_t *s)
{
    buck_outputs_t bo;
    (void)buck_outputs(&s->plant, &bo);
    return (float)bo.vload_v;
}

static s4_aux_t aux_(double vin)
{
    double n = vin * (double)P2_HW_VIN_DIVIDER_RATIO / 3.25 * 4095.0 + 0.5;
    n = (n > 4095.0) ? 4095.0 : ((n < 0.0) ? 0.0 : n);
    const s4_aux_t a = { (uint16_t)n, 3.25f };
    return a;
}

void p3_simconv_tick(p3_simconv_t *s, uint32_t now_ms)
{
    s->now_ms = now_ms;
    if (s->stalled) {
        return;                                   /* ISR does not run: nothing changes */
    }
    buck_outputs_t bo;
    (void)buck_outputs(&s->plant, &bo);
    const double is = ((bo.ishunt_a > 0.0) ? bo.ishunt_a : 0.0) + s->i_offset_a;
    const bool comp = s->comp_force || (is > P3_SIM_HW_OC_A);
    if (comp) {
        s->bif = true;                            /* COMP1 -> TIM1 break: MOE cleared by hardware */
        s->moe = false;
    }
    meas_cal_t cal;
    (void)meas_cal_init(&cal);
    conv_input_t in;
    memset(&in, 0, sizeof in);
    in.meas_status = meas_from_physical(&cal, (float)bo.vout_gnd_v, (float)s->vin_v, (float)((is > 0.0) ? is : 0.0), &in.meas);
    if (s->meas_bad) {
        in.meas_status = MEAS_ERR_RANGE;
    }
    in.hw_comp_active = comp;
    in.hw_break_latched = s->bif;
    const s4_aux_t aux = aux_(s->vin_v);

    const bool stop = s->stop_pending;
    const bool have = s->req_pending && !s->req_done;
    bool stale = false;
    s4_cmd_t cmd = { S4_CMD_NONE, 0u };
    if (have) {
        cmd.type = s->req_type;
        cmd.arg = s->req_arg;
        stale = (uint32_t)(now_ms - s->req_t_ms) > 5u;   /* 5 ms age rule */
    }
    const bool pass = have && !stale && !s->no_answer;
    if (pass && s4_clear_reaches_converter(&s->c, &cmd, stop) && !comp) {
        s->bif = false;                           /* M5: BIF cleared only while COMP1 low */
        in.hw_break_latched = false;
    }
    if (pass && s->reject_all) {
        s->res = S4_RES_REJ_STATE;
        s->det = 0u;
        s->req_done = true;
    }
    (void)s4_step(&s->c, &in, &aux, (pass && !s->reject_all) ? &cmd : NULL, stop, &s->o);

    bool moe = false;
    switch (s->o.action) {
    case CL_ACT_ENABLE:
        moe = !s->bif && !comp;
        if (moe) { s->enables++; }
        break;
    case CL_ACT_UPDATE:
        moe = s->moe;
        break;
    case CL_ACT_OFF:
    default:
        moe = false;
        break;
    }
    s->moe = moe;
    if (s4_output_result(&s->c, &s->o, moe)) {
        s->moe = false;
    }
    const bool on = (s->o.action != CL_ACT_OFF) && s->moe;
    if (stop) {
        s->stop_pending = false;
    }
    if (have && !s->no_answer && !s->req_done) {
        if (stale) {
            s->res = S4_RES_STALE;
            s->det = 0u;
            s->req_done = true;
        } else if (s->o.cmd_done) {
            s->res = s->o.cmd_result;
            s->det = s->o.cmd_detail;
            s->req_done = true;
        } else {
            /* deferred to the next tick */
        }
    }
    /* Plant: 100 us with the PWM decided on this tick (CCR1 quantization as TIM1). */
    double d = 0.0;
    if (on && (s->o.ccr <= P2_TIM1_ARR)) {
        d = (double)(P2_TIM1_ARR - s->o.ccr) / (double)P2_TIM1_ARR;
    }
    for (int i = 0; i < 100; ++i) {
        (void)buck_step(&s->plant, s->vin_v, d, on, 1.0e-6);
    }
    /* Telemetry hand-off (as the ISR). */
    s->ticks++;
    s->tel.mode_sel = s->o.mode_sel;
    s->tel.mode = s->o.mode;
    s->tel.run = s->o.run;
    s->tel.conv_state = (uint32_t)s->o.conv.state;
    s->tel.vset_req_mv = s->o.vset_req_mv;
    s->tel.duty_req_x1e4 = s->o.duty_req_x1e4;
    s->tel.duty_x1e4 = on ? s->o.duty_x1e4 : 0u;
    s->tel.ccr1 = on ? s->o.ccr : P2_CCR_OFF;
    s->tel.vref_v = s->o.vref_v;
    s->tel.vin_v = in.meas.vin_v;
    s->tel.vout_meas_v = in.meas.vout_meas_v;
    s->tel.vout_load_v = in.meas.vout_load_v;
    s->tel.iout_a = in.meas.iout_a;
    s->tel.meas_status = (uint32_t)in.meas_status;
    s->tel.fault_latched = s->o.fault_latched;
    s->tel.fault_present = s->o.fault_present;
    s->tel.fault_primary = s->o.fault_primary;
    s->tel.clear_blockers = s->o.clear_blockers;
    s->tel.comp1 = comp ? 1u : 0u;
    s->tel.bif = s->bif ? 1u : 0u;
    s->tel.moe = s->moe ? 1u : 0u;
    s->tel.stop_reason = s->o.stop_reason;
    s->tel.run_ticks = s->o.run_ticks;
    s->tel.count = s->ticks;
    s->tel_ms = now_ms;
}

void p3_simconv_snapshot(p3_simconv_t *s, uint32_t now_ms, p3_meas_t *m)
{
    if (s->stalled && !s->isr_stall && ((uint32_t)(now_ms - s->stall_t_ms) > 2u)) {
        s->isr_stall = true;                      /* main_p3.c: STALL_CYC = 2 ms -> MOE off */
        s->moe = false;
    }
    if (s->ticks != 0u) {
        s4_status_from_tel(&s->st, &s->tel);
    }
    s->st.isr_stall = s->isr_stall ? 1u : 0u;
    if (s->isr_stall) {
        s->st.moe = 0u;
    }
    p3_meas_from_status(m, &s->st, s->tel_ms);
}

static bool post_(void *ctx, uint32_t type, uint32_t arg)
{
    p3_simconv_t *s = (p3_simconv_t *)ctx;
    if (s->isr_stall || (s->req_pending && !s->req_done)) {
        return false;
    }
    s->req_pending = true;
    s->req_done = false;
    s->req_type = type;
    s->req_arg = arg;
    s->req_t_ms = s->now_ms;
    s->posts++;
    return true;
}

static bool poll_(void *ctx, uint32_t *result, uint32_t *detail)
{
    p3_simconv_t *s = (p3_simconv_t *)ctx;
    if (!s->req_pending) {
        return false;
    }
    if (s->req_done) {
        s->req_pending = false;
        *result = s->res;
        *detail = s->det;
        return true;
    }
    if ((uint32_t)(s->now_ms - s->req_t_ms) > 10u) {
        s->req_pending = false;                   /* as conv_poll_: no answer -> NOT_EXECUTED */
        *result = S4_RES_NOT_EXECUTED;
        *detail = 0u;
        return true;
    }
    return false;
}

static void stop_now_(void *ctx)
{
    p3_simconv_t *s = (p3_simconv_t *)ctx;
    s->stop_pending = true;
    s->moe = false;                               /* s22_pwm_emergency_off */
    s->stops++;
}

p3_conv_ops_t p3_simconv_ops(p3_simconv_t *s)
{
    const p3_conv_ops_t o = { post_, poll_, stop_now_, s };
    return o;
}
