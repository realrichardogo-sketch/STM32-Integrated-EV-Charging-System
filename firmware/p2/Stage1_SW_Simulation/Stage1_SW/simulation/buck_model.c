/*
 * buck_model.c - averaged asynchronous buck plant, fixed-step RK4. See buck_model.h.
 */
#include "buck_model.h"

#include <math.h>
#include <stddef.h>

#include "config.h"

static bool nonneg_finite_(double x) { return isfinite(x) && (x >= 0.0); }
static bool pos_finite_(double x) { return isfinite(x) && (x > 0.0); }
static bool pos_or_inf_(double x) { return !isnan(x) && (x > 0.0); }   /* +INFINITY allowed */

buck_status_t buck_params_default(buck_params_t *p)
{
    if (p == NULL) {
        return BUCK_ERR_NULL;
    }
    p->l_h = (double)P2_HW_L_NOMINAL_H;
    p->dcr_ohm = (double)P2_HW_L_DCR_MAX_OHM;
    p->c_f = (double)P2_HW_COUT_NOMINAL_F;
    p->esr_ohm = BUCK_ESR_ASSUMED_OHM;
    p->r_load_ohm = (double)P2_HW_RLOAD_NOMINAL_OHM;
    p->r_shunt_ohm = (double)P2_HW_R_SHUNT_OHM;
    p->r_bleed_ohm = BUCK_R_BLEED_OHM;
    p->r_div_ohm = BUCK_R_DIV_OHM;
    p->v_diode_v = BUCK_VF_ASSUMED_V;
    return BUCK_OK;
}

buck_status_t buck_params_ideal(buck_params_t *p)
{
    if (p == NULL) {
        return BUCK_ERR_NULL;
    }
    (void)buck_params_default(p);
    p->dcr_ohm = 0.0;
    p->esr_ohm = 0.0;
    p->r_shunt_ohm = 0.0;
    p->r_bleed_ohm = INFINITY;
    p->r_div_ohm = INFINITY;
    p->v_diode_v = 0.0;
    return BUCK_OK;
}

buck_status_t buck_params_validate(const buck_params_t *p)
{
    if (p == NULL) {
        return BUCK_ERR_NULL;
    }
    const bool ok = pos_finite_(p->l_h) && nonneg_finite_(p->dcr_ohm) && pos_finite_(p->c_f) &&
                    nonneg_finite_(p->esr_ohm) && pos_or_inf_(p->r_load_ohm) &&
                    nonneg_finite_(p->r_shunt_ohm) && pos_or_inf_(p->r_bleed_ohm) &&
                    pos_or_inf_(p->r_div_ohm) && nonneg_finite_(p->v_diode_v) &&
                    (p->v_diode_v <= BUCK_VF_MAX_V);
    return ok ? BUCK_OK : BUCK_ERR_PARAM;
}

buck_status_t buck_init(buck_model_t *m, const buck_params_t *p)
{
    if (m == NULL) {
        return BUCK_ERR_NULL;
    }
    m->init_marker = 0u;
    m->il_a = 0.0;
    m->vc_v = 0.0;
    m->t_s = 0.0;
    const buck_status_t st = buck_params_validate(p);
    if (st != BUCK_OK) {
        return st;
    }
    m->p = *p;
    m->init_marker = BUCK_INIT_MARKER;
    return BUCK_OK;
}

buck_status_t buck_set_state(buck_model_t *m, double il_a, double vc_v)
{
    if (m == NULL) {
        return BUCK_ERR_NULL;
    }
    if (m->init_marker != BUCK_INIT_MARKER) {
        return BUCK_ERR_NOT_INIT;
    }
    if (!nonneg_finite_(il_a) || !isfinite(vc_v)) {
        return BUCK_ERR_PARAM;
    }
    m->il_a = il_a;
    m->vc_v = vc_v;
    return BUCK_OK;
}

/* Algebraic network for a given state (see header). */
static void network_(const buck_params_t *p, double il, double vc, buck_outputs_t *o)
{
    const double g = 1.0 / p->r_load_ohm + 1.0 / p->r_bleed_ohm;   /* 1/INFINITY = 0 */
    const double gd = 1.0 / p->r_div_ohm;
    const double k = gd * p->r_shunt_ohm;
    const double resr = p->esr_ohm;
    const double vload = (il * resr + vc * (1.0 + k)) / ((g * resr + 1.0) * (1.0 + k) + gd * resr);
    const double irtn = (il - gd * vload) / (1.0 + k);
    o->il_a = il;
    o->vc_v = vc;
    o->vload_v = vload;
    o->v_rtn_v = p->r_shunt_ohm * irtn;
    o->vout_gnd_v = vload + o->v_rtn_v;
    o->ishunt_a = irtn;
    o->iload_a = vload / p->r_load_ohm;
    o->icap_a = irtn - g * vload;
}

/* State derivatives with the diode reverse-blocking approximation. */
static void deriv_(const buck_params_t *p, double vin, double d, double il, double vc,
                   double *dil, double *dvc)
{
    const double il_eff = (il > 0.0) ? il : 0.0;
    buck_outputs_t o;
    network_(p, il_eff, vc, &o);
    const double vl = d * vin - (1.0 - d) * p->v_diode_v - il_eff * p->dcr_ohm - o.vout_gnd_v;
    *dil = ((il_eff <= 0.0) && (vl <= 0.0)) ? 0.0 : vl / p->l_h;
    *dvc = o.icap_a / p->c_f;
}

buck_status_t buck_step(buck_model_t *m, double vin_v, double duty, bool pwm_enable, double h_s)
{
    if (m == NULL) {
        return BUCK_ERR_NULL;
    }
    if (m->init_marker != BUCK_INIT_MARKER) {
        return BUCK_ERR_NOT_INIT;
    }
    if (!nonneg_finite_(vin_v) || (vin_v > BUCK_VIN_MAX_V) || !nonneg_finite_(duty) ||
        (duty > 1.0) || !pos_finite_(h_s) || (h_s > BUCK_H_MAX_S)) {
        return BUCK_ERR_PARAM;
    }
    const buck_params_t *p = &m->p;
    const double d = pwm_enable ? duty : 0.0;
    const double i0 = m->il_a;
    const double v0 = m->vc_v;
    double k1i, k1v, k2i, k2v, k3i, k3v, k4i, k4v;
    deriv_(p, vin_v, d, i0, v0, &k1i, &k1v);
    deriv_(p, vin_v, d, i0 + 0.5 * h_s * k1i, v0 + 0.5 * h_s * k1v, &k2i, &k2v);
    deriv_(p, vin_v, d, i0 + 0.5 * h_s * k2i, v0 + 0.5 * h_s * k2v, &k3i, &k3v);
    deriv_(p, vin_v, d, i0 + h_s * k3i, v0 + h_s * k3v, &k4i, &k4v);
    double il = i0 + (h_s / 6.0) * (k1i + 2.0 * k2i + 2.0 * k3i + k4i);
    const double vc = v0 + (h_s / 6.0) * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
    if (il < 0.0) {
        il = 0.0;   /* diode blocks reverse current */
    }
    m->il_a = il;
    m->vc_v = vc;
    m->t_s += h_s;
    return BUCK_OK;
}

buck_status_t buck_outputs(const buck_model_t *m, buck_outputs_t *out)
{
    if (m == NULL || out == NULL) {
        return BUCK_ERR_NULL;
    }
    if (m->init_marker != BUCK_INIT_MARKER) {
        return BUCK_ERR_NOT_INIT;
    }
    network_(&m->p, m->il_a, m->vc_v, out);
    return BUCK_OK;
}
