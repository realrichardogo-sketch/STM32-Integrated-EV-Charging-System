/*
 * sim_main.c - S1-9 closed-loop scenarios A-E (PC only). Writes one CSV trace per scenario and a
 * numerical summary to stdout.
 *
 * Usage: p2_sim_main [output_dir]      (default ".", directory must exist)
 *
 * Settling time definition (used everywhere): time from the command (START or SET_VREF) until the
 * plant load voltage enters the band |vload - target| <= 2 % of target and stays inside it until
 * the end of the analysis window. Steady-state value: mean plant load voltage over the last
 * 100 ms of the window. Overshoot: maximum excursion beyond the target in the direction of the
 * step (0 if none).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "sim_loop.h"

#define TICK_S      (1.0e-4)
#define BAND_REL    (0.02)

static FILE *g_csv;

static void csv_open_(const char *dir, const char *name)
{
    char path[512];
    (void)snprintf(path, sizeof path, "%s/%s", dir, name);
    g_csv = fopen(path, "w");
    if (g_csv != NULL) {
        fprintf(g_csv, "t_s,state,vset_v,vref_v,vload_v,vout_gnd_v,iload_a,ishunt_a,meas_vload_v,"
                       "duty_cmd,duty_applied,pwm_enable,fault_latched,fault_primary,meas_status,"
                       "comp_active,break_latched\n");
    } else {
        fprintf(stderr, "cannot write %s\n", path);
    }
}

static void csv_close_(void)
{
    if (g_csv != NULL) {
        fclose(g_csv);
        g_csv = NULL;
    }
}

static bool tick_(sim_loop_t *s, const conv_cmd_t *cmd, sim_rec_t *r)
{
    const bool ok = sim_loop_tick(s, cmd, r);
    if (g_csv != NULL) {
        fprintf(g_csv, "%.4f,%d,%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%u,%d,%d,%d,%d\n",
                r->t_s, (int)r->state, (double)r->vset_v, (double)r->vref_v, r->vload_v,
                r->vout_gnd_v, r->iload_a, r->ishunt_a, (double)r->meas_vload_v,
                (double)r->duty_cmd, r->duty_applied_last, r->pwm_enable ? 1 : 0,
                (unsigned)r->fault_latched, (int)r->fault_primary, (int)r->meas_status,
                r->comp_active ? 1 : 0, r->break_latched ? 1 : 0);
    }
    return ok;
}

typedef struct {
    double target, t_cmd, t_ramp_done, t_settle, v_ss, v_max, v_min, overshoot, final_duty;
    conv_state_t final_state;
    uint32_t faults;
    int unexpected;      /* faults or API errors */
} metrics_t;

/* Run n ticks after a command and evaluate the metrics over that window. */
static metrics_t window_(sim_loop_t *s, const conv_cmd_t *first, int n, double target, double v_from)
{
    metrics_t m;
    memset(&m, 0, sizeof m);
    m.target = target;
    m.v_max = -1e9;
    m.v_min = 1e9;
    m.t_ramp_done = -1.0;
    double t_last_out = -1.0;
    double sum = 0.0;
    int nss = 0;
    const int n_ss = (int)(0.1 / TICK_S);
    sim_rec_t r;
    for (int k = 0; k < n; ++k) {
        if (!tick_(s, (k == 0) ? first : NULL, &r)) {
            m.unexpected++;
        }
        if (k == 0) {
            m.t_cmd = r.t_s - TICK_S;
        }
        const float tgt_f = (float)target;
        if (m.t_ramp_done < 0.0 && !(r.vref_v < tgt_f) && !(r.vref_v > tgt_f)) {
            m.t_ramp_done = r.t_s - m.t_cmd;
        }
        if (fabs(r.vload_v - target) > BAND_REL * target) {
            t_last_out = r.t_s - m.t_cmd;
        }
        m.v_max = fmax(m.v_max, r.vload_v);
        m.v_min = fmin(m.v_min, r.vload_v);
        if (k >= n - n_ss) {
            sum += r.vload_v;
            ++nss;
        }
        m.faults |= r.fault_latched;
        m.final_duty = (double)r.duty_cmd;
        m.final_state = r.state;
    }
    m.t_settle = (t_last_out < 0.0) ? 0.0 : t_last_out + TICK_S;
    m.v_ss = sum / (double)nss;
    m.overshoot = (target >= v_from) ? fmax(0.0, m.v_max - target) : fmax(0.0, target - m.v_min);
    if (m.faults != 0u) {
        m.unexpected++;
    }
    return m;
}

static const char *state_name_(conv_state_t st)
{
    switch (st) {
    case CONV_STATE_OFF: return "OFF";
    case CONV_STATE_SOFT_START: return "SOFT_START";
    case CONV_STATE_RUN: return "RUN";
    case CONV_STATE_FAULT: return "FAULT";
    default: return "?";
    }
}

static void print_startup_(const char *name, const metrics_t *m, double tol)
{
    const double err = m->v_ss - m->target;
    const bool pass = (fabs(err) <= tol) && (m->unexpected == 0) && (m->final_state == CONV_STATE_RUN);
    printf("%-22s target %.1f V | v_ss %.4f V | error %+7.2f mV (limit +-%3.0f) | v_max %.4f V | "
           "overshoot %.1f mV | ramp %.1f ms | settle(2%%) %.1f ms (%.1f ms after ramp) | "
           "duty %.4f | %s | faults 0x%x | %s\n",
           name, m->target, m->v_ss, 1000.0 * err, 1000.0 * tol, m->v_max, 1000.0 * m->overshoot,
           1000.0 * m->t_ramp_done, 1000.0 * m->t_settle, 1000.0 * (m->t_settle - m->t_ramp_done),
           m->final_duty, state_name_(m->final_state), (unsigned)m->faults, pass ? "PASS" : "FAIL");
}

static metrics_t startup_(sim_loop_t *s, double v, int ticks)
{
    sim_rec_t r;
    const conv_cmd_t set = { CONV_CMD_SET_VREF, (float)v };
    const conv_cmd_t start = { CONV_CMD_START, 0.0f };
    (void)tick_(s, &set, &r);
    return window_(s, &start, ticks, v, 0.0);
}

int main(int argc, char **argv)
{
    const char *dir = (argc > 1) ? argv[1] : ".";
    sim_loop_t s;
    int failures = 0;
    printf("S1-9 closed-loop simulation: Rev B plant (non-ideal defaults), Kp = 0.01, Ki = 21, "
           "Vin = 12 V, Rload = 10 ohm\n");

    /* A, B, C: start-up. */
    const double vt[] = { 2.0, 5.0, 8.0 };
    const double tol[] = { 0.050, 0.100, 0.160 };
    const char *names[] = { "A startup 2 V", "B startup 5 V", "C startup 8 V" };
    const char *files[] = { "scenario_A_2V.csv", "scenario_B_5V.csv", "scenario_C_8V.csv" };
    for (int k = 0; k < 3; ++k) {
        (void)sim_loop_init(&s, 12.0);
        csv_open_(dir, files[k]);
        const metrics_t m = startup_(&s, vt[k], 8000);                 /* 0.8 s */
        csv_close_();
        print_startup_(names[k], &m, tol[k]);
        failures += (fabs(m.v_ss - m.target) <= tol[k] && m.unexpected == 0 &&
                     m.final_state == CONV_STATE_RUN) ? 0 : 1;
    }

    /* D: 5 -> 6 -> 5 V. */
    (void)sim_loop_init(&s, 12.0);
    csv_open_(dir, "scenario_D_5_6_5V.csv");
    const metrics_t m0 = startup_(&s, 5.0, 6000);
    const conv_cmd_t s6 = { CONV_CMD_SET_VREF, 6.0f };
    const conv_cmd_t s5 = { CONV_CMD_SET_VREF, 5.0f };
    const metrics_t mu = window_(&s, &s6, 3000, 6.0, 5.0);
    const metrics_t md = window_(&s, &s5, 3000, 5.0, 6.0);
    csv_close_();
    const metrics_t *steps[] = { &mu, &md };
    const char *sn[] = { "D step 5->6 V", "D step 6->5 V" };
    for (int k = 0; k < 2; ++k) {
        const metrics_t *m = steps[k];
        const bool t5 = (m->t_settle <= 0.080) && (m->overshoot <= 0.2);
        printf("%-22s v_ss %.4f V | error %+7.2f mV | overshoot %.1f mV (T5 <= 200) | ref slew %.1f ms | "
               "settle(2%%) %.1f ms (T5 <= 80) | faults 0x%x | T5 %s\n",
               sn[k], m->v_ss, 1000.0 * (m->v_ss - m->target), 1000.0 * m->overshoot,
               1000.0 * m->t_ramp_done, 1000.0 * m->t_settle, (unsigned)m->faults,
               (t5 && m->unexpected == 0) ? "PASS" : "FAIL");
        failures += (t5 && m->unexpected == 0 && m0.unexpected == 0) ? 0 : 1;
    }

    /* E: hardware break during RUN and manual recovery. */
    (void)sim_loop_init(&s, 12.0);
    csv_open_(dir, "scenario_E_fault_recovery.csv");
    sim_rec_t r;
    (void)startup_(&s, 5.0, 6000);
    int e_fail = 0;
    s.force_comp_at_step = 50;                                         /* COMP1 high mid-tick */
    (void)tick_(&s, NULL, &r);
    printf("E  break tick: state %s, applied duty first step %.4f -> last step %.4f, break %d\n",
           state_name_(r.state), r.duty_applied_first, r.duty_applied_last, r.break_latched);
    e_fail += !(r.duty_applied_first > 0.0 && !(r.duty_applied_last > 0.0) && r.break_latched);
    (void)tick_(&s, NULL, &r);
    printf("E  next tick : state %s, primary fault %d, pwm_enable %d\n", state_name_(r.state),
           (int)r.fault_primary, r.pwm_enable);
    e_fail += !(r.state == CONV_STATE_FAULT && r.fault_primary == FAULT_HW_OC && !r.pwm_enable);
    const conv_cmd_t clr = { CONV_CMD_CLEAR, 0.0f };
    for (int k = 0; k < 20; ++k) {
        (void)tick_(&s, NULL, &r);
    }
    (void)tick_(&s, &clr, &r);
    const sim_hw_status_t bc1 = sim_hw_break_clear(&s.hw);
    printf("E  comparator high: CLEAR result %d (6 = rejected unsafe), break clear %d (5 = refused)\n",
           (int)r.cmd_result, (int)bc1);
    e_fail += !(r.cmd_result == CONV_CMD_REJ_UNSAFE && bc1 == SIM_HW_ERR_REFUSED);
    (void)sim_hw_set_comp_mode(&s.hw, SIM_HW_COMP_FORCE_LOW);           /* comparator inactive */
    (void)tick_(&s, &clr, &r);
    printf("E  comparator low, break still latched: state %s, CLEAR result %d, fault latched 0x%x\n",
           state_name_(r.state), (int)r.cmd_result, (unsigned)r.fault_latched);
    e_fail += !(r.state == CONV_STATE_FAULT && r.cmd_result == CONV_CMD_REJ_UNSAFE && r.break_latched);
    const sim_hw_status_t bc2 = sim_hw_break_clear(&s.hw);              /* hardware layer */
    (void)sim_hw_set_comp_mode(&s.hw, SIM_HW_COMP_AUTO);
    (void)tick_(&s, NULL, &r);                                         /* fresh valid sample */
    (void)tick_(&s, &clr, &r);
    printf("E  break cleared (%d), fresh sample, CLEAR result %d -> state %s, pwm_enable %d, "
           "applied %.4f\n", (int)bc2, (int)r.cmd_result, state_name_(r.state), r.pwm_enable,
           r.duty_applied_last);
    e_fail += !(bc2 == SIM_HW_OK && r.cmd_result == CONV_CMD_ACCEPTED && r.state == CONV_STATE_OFF &&
                !r.pwm_enable && !(r.duty_applied_last > 0.0));
    double dmax = 0.0;
    for (int k = 0; k < 1000; ++k) {                                    /* 100 ms, no command */
        (void)tick_(&s, NULL, &r);
        dmax = fmax(dmax, r.duty_applied_last);
        e_fail += (r.state != CONV_STATE_OFF);
    }
    printf("E  100 ms after CLEAR without START: state %s, max applied duty %.4f\n",
           state_name_(r.state), dmax);
    e_fail += (dmax > 0.0);
    const conv_cmd_t start = { CONV_CMD_START, 0.0f };
    const metrics_t mr = window_(&s, &start, 6000, 5.0, 0.0);
    print_startup_("E restart 5 V", &mr, 0.100);
    e_fail += !(fabs(mr.v_ss - 5.0) <= 0.1 && mr.unexpected == 0);
    csv_close_();
    printf("E  fault/recovery: %s\n", e_fail == 0 ? "PASS" : "FAIL");
    failures += (e_fail != 0);

    printf("SUMMARY: %d scenario check(s) failed\n", failures);
    return (failures == 0) ? 0 : 1;
}
