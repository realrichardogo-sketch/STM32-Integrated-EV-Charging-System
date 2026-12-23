/*
 * pi.h - positional PI controller with directional conditional-integration anti-windup.
 *
 * Portable, hardware-independent C11 (float32 only, no heap, no global state, no libc calls).
 * Intended to run unchanged in the PC simulation and in the STM32G474 10 kHz control ISR.
 *
 * Control law (executed once per control period Ts, error e_k = reference - measurement):
 *
 *     p_k        = Kp * e_k
 *     u_test     = p_k + I_{k-1}                                     (integrator in DUTY units)
 *     inhibit    = (u_test > out_max AND e_k > 0) OR (u_test < out_min AND e_k < 0)      [D8]
 *     I_k        = inhibit ? I_{k-1} : clamp(I_{k-1} + (Ki * Ts) * e_k, out_min, out_max)
 *     u_k        = clamp(p_k + I_k, out_min, out_max)                (returned duty)
 *
 * Anti-windup (approved decision D8, directional conditional integration):
 *   - integration is skipped when the output (present P term + previous integrator) is saturated
 *     HIGH and the error pushes it further high, or saturated LOW and the error pushes it further
 *     low; the comparisons are strict, so an output exactly at a limit still integrates (and the
 *     integrator clamp then keeps it there);
 *   - integration is always allowed when the error drives the output out of saturation;
 *   - the integrator is additionally clamped to [out_min, out_max] (it can never hold a duty that
 *     the stage cannot apply).
 *
 * Numerical safety:
 *   - parameters are validated (finite, non-negative gains within bounds, Ts within bounds,
 *     0 <= out_min < out_max <= 1);
 *   - a non-finite error (NaN/Inf) is rejected: the integrator is held, the output is forced to
 *     out_min (Q1 off) and the event is counted;
 *   - a finite error is limited to +-PI_ERROR_ABS_MAX before use, so no product can overflow.
 *
 * Initialization / reset behaviour:
 *   - pi_init()  validates the parameters, precomputes Ki*Ts and sets integrator = output =
 *                out_min (0 duty with the project defaults). On NULL or invalid parameters a
 *                non-NULL object is put into the NOT-initialized state (pi_step then returns 0).
 *   - pi_reset() sets the integrator to integ0 clamped to [out_min, out_max] (non-finite integ0 is
 *                rejected and the integrator is set to out_min) and clears the saturation flags.
 *                Used on every start (state machine, later stage) with integ0 = 0 (D6).
 *   - pi_step()  on a NULL or not-initialized object returns 0.0f (Q1 off) and changes nothing.
 *
 * Duty values are the conduction duty of the power MOSFET (see config.h, correction 3).
 * No derivative action, feed-forward or other algorithms are included.
 */
#ifndef P2_PI_H
#define P2_PI_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Parameter validity bounds (generous; they only exclude nonsensical or overflow-prone values). */
#define PI_KP_MAX           (1000.0f)    /* duty per volt                 */
#define PI_KI_MAX           (1.0e6f)     /* duty per volt-second          */
#define PI_TS_MIN_S         (1.0e-7f)    /* 100 ns                        */
#define PI_TS_MAX_S         (1.0f)       /* 1 s                           */
#define PI_ERROR_ABS_MAX    (1.0e4f)     /* volts; finite errors are limited to this magnitude */

typedef struct {
    float kp;        /* proportional gain, duty/V (>= 0)                  */
    float ki;        /* integral gain, duty/(V*s) (>= 0)                  */
    float ts_s;      /* sampling (control) period, s                      */
    float out_min;   /* lower output (duty) limit, 0 <= out_min < out_max */
    float out_max;   /* upper output (duty) limit, out_max <= 1           */
} pi_params_t;

typedef enum {
    PI_OK = 0,
    PI_ERR_NULL = 1,      /* NULL pointer argument            */
    PI_ERR_PARAM = 2,     /* invalid parameter value          */
    PI_ERR_NOT_INIT = 3   /* object has not been initialized  */
} pi_status_t;

typedef enum {
    PI_SAT_NONE = 0,
    PI_SAT_HIGH = 1,      /* last unclamped output was above out_max */
    PI_SAT_LOW = 2        /* last unclamped output was below out_min */
} pi_sat_t;

/* Controller instance. All state is held here (caller-owned storage); fields are public for
 * diagnostics, but must be modified only through the functions below. */
typedef struct {
    pi_params_t params;
    float ki_ts;               /* precomputed Ki * Ts, duty per volt per sample */
    float integ;               /* integrator state, duty units, in [out_min, out_max] */
    float p_term;              /* last proportional contribution, duty */
    float out;                 /* last returned output, duty */
    pi_sat_t sat;              /* saturation of the last step */
    bool integ_held;           /* last step's integration was inhibited by anti-windup */
    uint32_t nonfinite_errors; /* number of rejected non-finite error inputs */
    uint32_t init_marker;      /* equals PI_INIT_MARKER when initialized */
} pi_t;

#define PI_INIT_MARKER (0x50493131u) /* "PI11" */

/* Fill *p with the project defaults from config.h (Kp, Ki, Ts, duty limits). */
pi_status_t pi_params_default(pi_params_t *p);

/* Check a parameter set without touching any controller. */
pi_status_t pi_params_validate(const pi_params_t *p);

/* Validate and apply parameters; integrator = output = out_min. */
pi_status_t pi_init(pi_t *pi, const pi_params_t *p);

/* Set the integrator to integ0 (clamped to the output limits); clear saturation flags. */
pi_status_t pi_reset(pi_t *pi, float integ0);

/* Execute one control period. Returns the duty command in [out_min, out_max]. */
float pi_step(pi_t *pi, float error);

/* Read-only accessors (return 0 / defaults for NULL or not-initialized objects). */
bool     pi_is_initialized(const pi_t *pi);
float    pi_get_integrator(const pi_t *pi);
float    pi_get_output(const pi_t *pi);
pi_sat_t pi_get_saturation(const pi_t *pi);
bool     pi_integration_held(const pi_t *pi);

#ifdef __cplusplus
}
#endif

#endif /* P2_PI_H */
