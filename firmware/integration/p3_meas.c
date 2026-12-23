/* p3_meas.c - see p3_meas.h */
#include "p3_meas.h"

#include <string.h>

void p3_meas_from_status(p3_meas_t *m, const s4_status_t *st, uint32_t t_ms)
{
    memset(m, 0, sizeof *m);
    m->seq = st->isr_count;
    m->t_ms = t_ms;
    m->vin_mv = st->vin_mv;
    m->vout_mv = st->vout_load_mv;
    m->vout_meas_mv = st->vout_meas_mv;
    m->iout_ma = st->iout_ma;
    m->duty_x1e4 = st->duty_x1e4;
    m->conv_state = st->conv_state;
    m->mode = st->mode;
    m->run = st->run_state;
    m->fault_latched = st->fault_latched;
    m->fault_present = st->fault_present;
    m->fault_primary = st->fault_primary;
    m->stop_reason = st->stop_reason;
    m->meas_status = st->meas_status;
    m->moe = st->moe;
    m->bif = st->bif;
    m->comp1 = st->comp1;
    m->init_err = st->init_err;
    m->isr_stall = st->isr_stall;
    const int32_t bad = (int32_t)(-2147483647 - 1);
    const int ok = (st->isr_count != 0u) && (st->meas_status == 0u) && (st->init_err == 0u) &&
                   (st->isr_stall == 0u) && (st->vin_mv != bad) && (st->vout_load_mv != bad) &&
                   (st->vout_meas_mv != bad) && (st->iout_ma != bad);
    m->valid = ok ? 1u : 0u;
}
