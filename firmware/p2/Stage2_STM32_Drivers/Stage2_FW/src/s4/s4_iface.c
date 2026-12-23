/*
 * s4_iface.c - Stage 4 debugger-interface helpers. See s4_iface.h. float32 only, no library calls.
 */
#include "s4_iface.h"

#include <math.h>    /* isfinite() macro only */

uint32_t s4_mbox_state(uint32_t seq_req, uint32_t seq_ack)
{
    if (seq_req == seq_ack) {
        return S4_MBOX_IDLE;
    }
    return (seq_req == (seq_ack + 1u)) ? S4_MBOX_NEW : S4_MBOX_SEQ_ERROR;
}

int32_t s4_milli(float x)
{
    if (!isfinite(x)) {
        return INT32_MIN;
    }
    if (x > 1.0e6f) {
        x = 1.0e6f;
    } else if (x < -1.0e6f) {
        x = -1.0e6f;
    } else {
        /* in range */
    }
    const float m = x * 1000.0f;
    return (int32_t)((m >= 0.0f) ? (m + 0.5f) : (m - 0.5f));
}

void s4_status_from_tel(s4_status_t *st, const s4_tel_t *t)
{
    st->mode_req = t->mode_sel;
    st->mode = t->mode;
    st->run_state = t->run;
    st->conv_state = t->conv_state;
    st->vset_req_mv = t->vset_req_mv;
    st->vref_mv = s4_milli(t->vref_v);
    st->duty_req_x1e4 = t->duty_req_x1e4;
    st->duty_x1e4 = t->duty_x1e4;
    st->ccr1 = t->ccr1;
    st->vin_mv = s4_milli(t->vin_v);
    st->vout_meas_mv = s4_milli(t->vout_meas_v);
    st->vout_load_mv = s4_milli(t->vout_load_v);
    st->iout_ma = s4_milli(t->iout_a);
    st->meas_status = t->meas_status;
    st->fault_latched = t->fault_latched;
    st->fault_present = t->fault_present;
    st->fault_primary = t->fault_primary;
    st->clear_blockers = t->clear_blockers;
    st->comp1 = t->comp1;
    st->bif = t->bif;
    st->moe = t->moe;
    st->stop_reason = t->stop_reason;
    st->run_ms = t->run_ticks / 10u;
    st->isr_count = t->count;
    st->isr_cycles_max = t->isr_cycles_max;
    st->isr_cycles_last = t->isr_cycles_last;
}

void s4_mon_reset(s4_mon_t *m)
{
    m->n = 0u;
    for (uint32_t i = 0u; i < 3u; ++i) {
        m->min[i] = 0xFFFFFFFFu;
        m->max[i] = 0u;
        m->sum[i] = 0u;
    }
}

bool s4_mon_add(s4_mon_t *m, uint16_t iamp, uint16_t vout, uint16_t vin)
{
    const uint32_t v[3] = { iamp, vout, vin };
    for (uint32_t i = 0u; i < 3u; ++i) {
        if (v[i] < m->min[i]) {
            m->min[i] = v[i];
        }
        if (v[i] > m->max[i]) {
            m->max[i] = v[i];
        }
        m->sum[i] = m->sum[i] + v[i];
    }
    m->n = m->n + 1u;
    return m->n >= S4_MON_WINDOW;
}
