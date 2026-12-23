/*
 * ramp.h - reference slew limiter: soft start and slew-limited setpoint changes (Rev B, D5, D6).
 *
 * Portable, hardware-independent C11 (float32 only, no heap, no global state, no libc calls).
 *
 * Behaviour (called once per control period):
 *   - ramp_init()       computes step_v = rate * Ts (40 V/s x 100 us = 0.004 V) and starts at 0 V,
 *                       with the target also 0 V (no motion until a target is set).
 *   - ramp_reset(v)     puts value = target = v (every new start uses v = 0 V, decision D6).
 *   - ramp_set_target() changes only the target; the reference continues from its present value.
 *   - ramp_step()       moves the reference by at most one step toward the target, snaps exactly
 *                       onto the target on the final step, never overshoots, and is a no-op once
 *                       the target is reached.
 *
 * Arithmetic (why the reference is not simply accumulated):
 *   0.004 V is not exactly representable in float32 (0.0039999997). Repeated `value += step`
 *   drifts by ~1.5e-4 V over 2000 steps and makes 0 -> 2 V take 501 steps instead of 500. The
 *   reference is therefore recomputed from the value at the last reset/retarget:
 *       value_k = origin +- k * step_v                  (one rounding per step, no accumulation)
 *   and the final step snaps to the target when the remaining distance is within one step plus
 *   RAMP_SNAP_TOL_REL of a step (4 uV at 0.004 V), which absorbs that single rounding:
 *       if |target - value| <= step_v * (1 + RAMP_SNAP_TOL_REL)   value = target
 *       else                                                       k += 1, value = origin +- k*step_v
 *   Result: 0->2 V 500 steps (50 ms), 0->5 V 1250 (125 ms), 0->8 V 2000 (200 ms), 8->2 V 1500
 *   (150 ms), exactly.
 *
 * Value ranges:
 *   - targets (external setpoints) must lie in [P2_CFG_VSET_MIN_V, P2_CFG_VSET_MAX_V] = 2..8 V;
 *   - reset values must lie in [0, P2_CFG_VSET_MAX_V]; 0 V is the start-up reference and is NOT a
 *     valid setpoint.
 *
 * Error handling (same convention as pi.h):
 *   - functions return a ramp_status_t;
 *   - invalid init parameters leave a non-NULL object NOT initialized with value = target = 0 V;
 *   - an invalid reset value sets value = target = 0 V (safe) and returns RAMP_ERR_PARAM;
 *   - an invalid target is rejected and the previous target is kept;
 *   - ramp_step() on a NULL or not-initialized object returns 0.0f (0 V reference);
 *   - ramp_at_target() on a NULL or not-initialized object returns false.
 * An instance is owned by one execution context (the control ISR) and is not re-entrant.
 */
#ifndef P2_RAMP_H
#define P2_RAMP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RAMP_RATE_MAX_VPS   (1.0e6f)   /* upper bound for a sane ramp rate                      */
#define RAMP_TS_MIN_S       (1.0e-7f)  /* same period bounds as the PI controller               */
#define RAMP_TS_MAX_S       (1.0f)
#define RAMP_STEP_MIN_V     (1.0e-5f)  /* > 10 ulp at 8 V, so every step makes progress and the */
                                       /* step counter stays far below 2^24 (exact in float)    */
#define RAMP_SNAP_TOL_REL   (1.0e-3f)  /* snap tolerance as a fraction of one step              */

typedef enum {
    RAMP_OK = 0,
    RAMP_ERR_NULL = 1,      /* NULL pointer argument           */
    RAMP_ERR_PARAM = 2,     /* invalid parameter or value      */
    RAMP_ERR_NOT_INIT = 3   /* object has not been initialized */
} ramp_status_t;

typedef struct {
    float step_v;          /* increment per control period, V                       */
    float value_v;         /* present reference, V                                  */
    float target_v;        /* reference the ramp is moving toward, V                */
    float origin_v;        /* reference at the last reset / retarget, V             */
    uint32_t n_steps;      /* steps taken since origin_v was set                    */
    uint32_t init_marker;  /* equals RAMP_INIT_MARKER when initialized              */
} ramp_t;

#define RAMP_INIT_MARKER (0x524D5031u) /* "RMP1" */

/* Validate rate and Ts, compute step_v, start at 0 V with target 0 V. */
ramp_status_t ramp_init(ramp_t *r, float rate_vps, float ts_s);

/* Set value = target = value_v (0 V for every new start, D6). Valid range [0, P2_CFG_VSET_MAX_V]. */
ramp_status_t ramp_reset(ramp_t *r, float value_v);

/* Change the target (setpoint, 2..8 V); the reference continues from its present value (D5). */
ramp_status_t ramp_set_target(ramp_t *r, float target_v);

/* Advance one control period; returns the new reference in volts. */
float ramp_step(ramp_t *r);

/* True when the reference equals the target exactly. */
bool ramp_at_target(const ramp_t *r);

#ifdef __cplusplus
}
#endif

#endif /* P2_RAMP_H */
