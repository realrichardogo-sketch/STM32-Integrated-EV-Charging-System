/*
 * pi.c - positional PI controller with directional conditional-integration anti-windup.
 * See pi.h for the control law, anti-windup rule and initialization/reset contract.
 *
 * Implementation rules: float32 only (explicit 'f' constants, no double promotion), no heap,
 * no global or static mutable state, no library calls (isfinite is a compiler builtin macro).
 */
#include "pi.h"

#include <math.h>   /* isfinite() type-generic macro only; no libm function is called */
#include <stddef.h>

#include "config.h"

static inline float clampf_(float x, float lo, float hi)
{
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static inline bool in_closed_range_(float x, float lo, float hi)
{
    return isfinite(x) && (x >= lo) && (x <= hi);
}

pi_status_t pi_params_default(pi_params_t *p)
{
    if (p == NULL) {
        return PI_ERR_NULL;
    }
    p->kp = P2_CFG_PI_KP;
    p->ki = P2_CFG_PI_KI;
    p->ts_s = P2_CFG_CONTROL_PERIOD_S;
    p->out_min = P2_CFG_DUTY_MIN;
    p->out_max = P2_CFG_DUTY_MAX;
    return PI_OK;
}

pi_status_t pi_params_validate(const pi_params_t *p)
{
    if (p == NULL) {
        return PI_ERR_NULL;
    }
    if (!in_closed_range_(p->kp, 0.0f, PI_KP_MAX)) {
        return PI_ERR_PARAM;
    }
    if (!in_closed_range_(p->ki, 0.0f, PI_KI_MAX)) {
        return PI_ERR_PARAM;
    }
    if (!in_closed_range_(p->ts_s, PI_TS_MIN_S, PI_TS_MAX_S)) {
        return PI_ERR_PARAM;
    }
    if (!in_closed_range_(p->out_min, 0.0f, 1.0f) || !in_closed_range_(p->out_max, 0.0f, 1.0f)) {
        return PI_ERR_PARAM;
    }
    if (!(p->out_min < p->out_max)) {
        return PI_ERR_PARAM;
    }
    return PI_OK;
}

pi_status_t pi_init(pi_t *pi, const pi_params_t *p)
{
    if (pi == NULL) {
        return PI_ERR_NULL;
    }
    /* Start from a defined, NOT-initialized state so that a failed init (NULL or invalid
     * parameters) can never leave a usable controller with stale parameters behind. */
    pi->params.kp = 0.0f;
    pi->params.ki = 0.0f;
    pi->params.ts_s = 0.0f;
    pi->params.out_min = 0.0f;
    pi->params.out_max = 0.0f;
    pi->ki_ts = 0.0f;
    pi->integ = 0.0f;
    pi->p_term = 0.0f;
    pi->out = 0.0f;
    pi->sat = PI_SAT_NONE;
    pi->integ_held = false;
    pi->nonfinite_errors = 0u;
    pi->init_marker = 0u;

    if (p == NULL) {
        return PI_ERR_NULL;
    }
    pi_status_t st = pi_params_validate(p);
    if (st != PI_OK) {
        return st;
    }
    pi->params = *p;
    pi->ki_ts = p->ki * p->ts_s;   /* bounded: <= 1e6 * 1 = 1e6, always finite */
    pi->integ = p->out_min;
    pi->out = p->out_min;
    pi->init_marker = PI_INIT_MARKER;
    return PI_OK;
}

pi_status_t pi_reset(pi_t *pi, float integ0)
{
    if (pi == NULL) {
        return PI_ERR_NULL;
    }
    if (pi->init_marker != PI_INIT_MARKER) {
        return PI_ERR_NOT_INIT;
    }
    pi_status_t st = PI_OK;
    float i0;
    if (isfinite(integ0)) {
        i0 = clampf_(integ0, pi->params.out_min, pi->params.out_max);
    } else {
        i0 = pi->params.out_min;   /* safe value: lowest duty */
        st = PI_ERR_PARAM;
    }
    pi->integ = i0;
    pi->p_term = 0.0f;
    pi->out = i0;                  /* output that zero error would produce */
    pi->sat = PI_SAT_NONE;
    pi->integ_held = false;
    return st;
}

float pi_step(pi_t *pi, float error)
{
    if (pi == NULL || pi->init_marker != PI_INIT_MARKER) {
        return 0.0f;               /* not usable: command zero duty (Q1 off) */
    }

    const float lo = pi->params.out_min;
    const float hi = pi->params.out_max;

    if (!isfinite(error)) {
        /* Invalid measurement path: hold the integrator, force the safe minimum output. */
        ++pi->nonfinite_errors;
        pi->p_term = 0.0f;
        pi->out = lo;
        pi->sat = PI_SAT_NONE;
        pi->integ_held = true;
        return lo;
    }

    const float e = clampf_(error, -PI_ERROR_ABS_MAX, PI_ERROR_ABS_MAX);
    const float p = pi->params.kp * e;

    /* D8: directional conditional integration. Saturation is judged on the output formed by the
     * present proportional term and the PREVIOUS integrator value. Integration is skipped only if
     * that output is already beyond a limit AND the error pushes it further in the same direction.
     * (Judging on the candidate integrator instead would block a large but legitimate integral
     * step entirely and could leave the output stuck below the limit.) */
    const float u_test = p + pi->integ;
    const bool inhibit = ((u_test > hi) && (e > 0.0f)) || ((u_test < lo) && (e < 0.0f));
    if (!inhibit) {
        pi->integ = clampf_(pi->integ + pi->ki_ts * e, lo, hi);
    }

    const float u = p + pi->integ;
    if (u > hi) {
        pi->sat = PI_SAT_HIGH;
    } else if (u < lo) {
        pi->sat = PI_SAT_LOW;
    } else {
        pi->sat = PI_SAT_NONE;
    }
    pi->p_term = p;
    pi->integ_held = inhibit;
    pi->out = clampf_(u, lo, hi);
    return pi->out;
}

bool pi_is_initialized(const pi_t *pi)
{
    return (pi != NULL) && (pi->init_marker == PI_INIT_MARKER);
}

float pi_get_integrator(const pi_t *pi)
{
    return pi_is_initialized(pi) ? pi->integ : 0.0f;
}

float pi_get_output(const pi_t *pi)
{
    return pi_is_initialized(pi) ? pi->out : 0.0f;
}

pi_sat_t pi_get_saturation(const pi_t *pi)
{
    return pi_is_initialized(pi) ? pi->sat : PI_SAT_NONE;
}

bool pi_integration_held(const pi_t *pi)
{
    return pi_is_initialized(pi) ? pi->integ_held : false;
}
