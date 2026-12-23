/*
 * ramp.c - reference slew limiter (soft start, slew-limited setpoint changes).
 * See ramp.h for the behaviour, the drift-free arithmetic and the error-handling contract.
 *
 * Implementation rules: float32 only, no heap, no global/static mutable state, no library calls
 * (isfinite is a compiler builtin macro).
 */
#include "ramp.h"

#include <math.h>   /* isfinite() type-generic macro only */
#include <stddef.h>

#include "config.h"

static inline bool in_closed_range_(float x, float lo, float hi)
{
    return isfinite(x) && (x >= lo) && (x <= hi);
}

/* Put a non-NULL object into the safe NOT-initialized state (0 V, no motion). */
static void make_safe_(ramp_t *r)
{
    r->step_v = 0.0f;
    r->value_v = 0.0f;
    r->target_v = 0.0f;
    r->origin_v = 0.0f;
    r->n_steps = 0u;
    r->init_marker = 0u;
}

static void hold_at_(ramp_t *r, float v)
{
    r->value_v = v;
    r->target_v = v;
    r->origin_v = v;
    r->n_steps = 0u;
}

ramp_status_t ramp_init(ramp_t *r, float rate_vps, float ts_s)
{
    if (r == NULL) {
        return RAMP_ERR_NULL;
    }
    make_safe_(r);
    if (!in_closed_range_(rate_vps, 0.0f, RAMP_RATE_MAX_VPS) || !(rate_vps > 0.0f)) {
        return RAMP_ERR_PARAM;
    }
    if (!in_closed_range_(ts_s, RAMP_TS_MIN_S, RAMP_TS_MAX_S)) {
        return RAMP_ERR_PARAM;
    }
    const float step = rate_vps * ts_s;   /* bounded: <= 1e6 * 1 = 1e6, finite */
    if (!(step >= RAMP_STEP_MIN_V)) {
        return RAMP_ERR_PARAM;            /* too small to make reliable progress */
    }
    r->step_v = step;
    hold_at_(r, 0.0f);                    /* initial reference 0 V, target 0 V */
    r->init_marker = RAMP_INIT_MARKER;
    return RAMP_OK;
}

ramp_status_t ramp_reset(ramp_t *r, float value_v)
{
    if (r == NULL) {
        return RAMP_ERR_NULL;
    }
    if (r->init_marker != RAMP_INIT_MARKER) {
        return RAMP_ERR_NOT_INIT;
    }
    if (!in_closed_range_(value_v, 0.0f, P2_CFG_VSET_MAX_V)) {
        hold_at_(r, 0.0f);                /* safe: 0 V reference */
        return RAMP_ERR_PARAM;
    }
    hold_at_(r, value_v);
    return RAMP_OK;
}

ramp_status_t ramp_set_target(ramp_t *r, float target_v)
{
    if (r == NULL) {
        return RAMP_ERR_NULL;
    }
    if (r->init_marker != RAMP_INIT_MARKER) {
        return RAMP_ERR_NOT_INIT;
    }
    if (!in_closed_range_(target_v, P2_CFG_VSET_MIN_V, P2_CFG_VSET_MAX_V)) {
        return RAMP_ERR_PARAM;            /* previous target kept */
    }
    if ((target_v < r->target_v) || (target_v > r->target_v)) {
        /* New target: continue from the present reference (no jump, D5). */
        r->target_v = target_v;
        r->origin_v = r->value_v;
        r->n_steps = 0u;
    }
    return RAMP_OK;
}

float ramp_step(ramp_t *r)
{
    if (r == NULL || r->init_marker != RAMP_INIT_MARKER) {
        return 0.0f;
    }
    const float remaining = r->target_v - r->value_v;
    const float dist = (remaining < 0.0f) ? -remaining : remaining;
    if (dist <= r->step_v * (1.0f + RAMP_SNAP_TOL_REL)) {
        r->value_v = r->target_v;         /* final step (or already there): exact, no overshoot */
        return r->value_v;
    }
    ++r->n_steps;                         /* <= ~8 V / 1e-5 V = 8e5 < 2^24: exact as float */
    const float delta = (float)r->n_steps * r->step_v;
    r->value_v = (r->target_v > r->origin_v) ? (r->origin_v + delta) : (r->origin_v - delta);
    return r->value_v;
}

bool ramp_at_target(const ramp_t *r)
{
    if (r == NULL || r->init_marker != RAMP_INIT_MARKER) {
        return false;
    }
    return !(r->value_v < r->target_v) && !(r->value_v > r->target_v);
}
