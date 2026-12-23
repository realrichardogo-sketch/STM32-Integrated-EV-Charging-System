/*
 * sim_loop.c - closed-loop runner. See sim_loop.h.
 */
#include "sim_loop.h"

#include <stddef.h>
#include <string.h>

bool sim_loop_init(sim_loop_t *s, double vin_v)
{
    if (s == NULL) {
        return false;
    }
    memset(s, 0, sizeof *s);
    buck_params_t bp;
    sim_hw_params_t hp;
    if (buck_params_default(&bp) != BUCK_OK || buck_init(&s->plant, &bp) != BUCK_OK ||
        sim_hw_params_default(&hp) != SIM_HW_OK || sim_hw_init(&s->hw, &hp) != SIM_HW_OK ||
        sim_hw_set_filters(&s->hw, 0.0, vin_v) != SIM_HW_OK ||   /* supply present before START */
        converter_init(&s->conv) != CONV_OK || meas_cal_init(&s->cal) != MEAS_OK) {
        return false;
    }
    s->vin_v = vin_v;
    s->tick = 0;
    s->force_comp_at_step = -1;
    return true;
}

bool sim_loop_tick(sim_loop_t *s, const conv_cmd_t *cmd, sim_rec_t *rec)
{
    if (rec != NULL) {
        memset(rec, 0, sizeof *rec);   /* defined contents even if the tick fails */
    }
    if (s == NULL) {
        return false;
    }
    conv_input_t in;
    conv_output_t out;

    /* Fail fast: any failing simulation operation aborts the tick immediately. */
    if (sim_hw_pwm_update_event(&s->hw) != SIM_HW_OK) {                             /* 1 */
        return false;
    }
    const sim_hw_status_t ss = sim_hw_sample(&s->hw, &s->cal, &in);                 /* 2 */
    if (ss != SIM_HW_OK && ss != SIM_HW_ERR_RANGE) {   /* range: passed on via meas_status */
        return false;
    }
    if (converter_step(&s->conv, &in, cmd, &out) != CONV_OK) {                      /* 3 */
        return false;
    }
    if (sim_hw_pwm_command(&s->hw, out.duty, out.pwm_enable) != SIM_HW_OK) {        /* 4 */
        return false;
    }

    double d_first = 0.0;
    double d_last = 0.0;
    buck_outputs_t o;
    memset(&o, 0, sizeof o);
    for (int k = 0; k < SIM_LOOP_STEPS_PER_TICK; ++k) {                             /* 5 */
        if (k == s->force_comp_at_step) {
            if (sim_hw_set_comp_mode(&s->hw, SIM_HW_COMP_FORCE_HIGH) != SIM_HW_OK) {
                return false;
            }
            s->force_comp_at_step = -1;
        }
        double duty = 0.0;
        bool en = false;
        if (sim_hw_pwm_output(&s->hw, &duty, &en) != SIM_HW_OK) {
            return false;
        }
        if (k == 0) {
            d_first = duty;
        }
        d_last = duty;
        if (buck_step(&s->plant, s->vin_v, duty, en, SIM_LOOP_H_S) != BUCK_OK ||
            buck_outputs(&s->plant, &o) != BUCK_OK ||
            sim_hw_analog_step(&s->hw, &o, s->vin_v, SIM_LOOP_H_S) != SIM_HW_OK) {
            return false;
        }
    }
    ++s->tick;

    if (rec != NULL) {
        rec->t_s = (double)s->tick * (SIM_LOOP_H_S * (double)SIM_LOOP_STEPS_PER_TICK);
        rec->state = out.state;
        rec->vset_v = s->conv.vset_v;
        rec->vref_v = out.vref_v;
        rec->vload_v = o.vload_v;
        rec->vout_gnd_v = o.vout_gnd_v;
        rec->iload_a = o.iload_a;
        rec->ishunt_a = o.ishunt_a;
        rec->meas_vload_v = in.meas.vout_load_v;
        rec->duty_cmd = out.duty;
        rec->duty_applied_first = d_first;
        rec->duty_applied_last = d_last;
        rec->pwm_enable = out.pwm_enable;
        rec->cmd_result = out.cmd_result;
        rec->fault_latched = out.fault_latched;
        rec->fault_primary = out.fault_primary;
        rec->meas_status = in.meas_status;
        rec->comp_active = s->hw.comp_active;
        rec->break_latched = s->hw.break_latched;
    }
    return true;
}
