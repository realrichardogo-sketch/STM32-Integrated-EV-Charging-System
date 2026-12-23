/*
 * s4_ctrl.h - Stage 4 supervisor: the single owner of mode, run state, fault aggregation and the
 *             PWM decision for the integrated firmware (protected open loop, closed loop, ADC
 *             monitoring, bench PWM).
 *
 * Pure C11, float32, no hardware access (host-tested in tests_host/test_s4.c). Owned by the
 * control ISR; not re-entrant. It reuses, unchanged:
 *   cl_ctrl.c (S2-CL)  closed-loop tick around the frozen Stage 1 converter_step() (PI, ramp,
 *                      fault, meas), the ENABLE / UPDATE / OFF decision and the internal STOP
 *                      after an output loss;
 *   fault.c (Stage 1)  a second instance (olf) for the protections that the open loop arms;
 *   s22_logic.c        duty -> CCR1, bench VIN interlock and bench entry check.
 *
 * Exactly one converter_step() per tick (via cl_ctrl_step), in every mode. While the converter is
 * OFF it still evaluates the always-armed faults (FAULT_INPUT, MEAS, HW_OC, OUT_OV, OUT_OC), so
 * those protections are active in every mode, including open loop and bench PWM.
 *
 * Modes (selected with S4_CMD_MODE, only from OFF or ADC_MONITOR, never while a fault is
 * latched, and only if the capability is built in):
 *   OFF          PWM off.
 *   ADC_MONITOR  PWM off; the ISR also accumulates raw-count statistics. START is refused.
 *   OPEN_LOOP    SET_DUTY (bounded), then START: duty slews from 0 to the requested duty at
 *                S4_OL_SLEW_X1E4_PER_TICK; SET_DUTY while running changes the target (slewed).
 *                The run ends after cfg.ol_max_run_ticks (TIMEOUT), on STOP, fault or output loss.
 *   CLOSED_LOOP  SET_VREF (2 / 5 V; 8 V only with S4_CAP_VSET_8V), then START: frozen Stage 1
 *                converter (40 V/s soft start from 0 V, PI, anti-windup, duty limit 0.80).
 *   BENCH_PWM    bench profile only: SET_DUTY (D10 / D50 / D80), then START: fixed duty, entry
 *                only with VIN < 1 V (S2-2 interlock and entry check); leaves on VIN >= 1 V,
 *                STOP, fault, output loss or cfg.bench_max_run_ticks.
 * Every run ends in mode OFF (the next run needs MODE, the parameter and START again). A latched
 * fault forces mode FAULT (output off); CLEAR leads to OFF and never starts anything.
 *
 * Open-loop protections (rationale in STAGE4_INTEGRATION_DESIGN.md):
 *   converter instance (always armed): FAULT_INPUT, MEAS, HW_OC, OUT_OV 9 V, OUT_OC 1.0 A;
 *   olf instance, armed as SOFT_START while the open loop runs: VIN_UV < 10 V and VIN_OV > 13.5 V
 *     (10 ms), and TRACKING OV with the reference = ideal output (applied duty x measured VIN),
 *     i.e. output > ideal + 1.0 V for 2 ms;
 *   NOT armed in open loop: FAULT_NO_OUTPUT (needs a regulated reference; at low duty the diode
 *     drop alone makes the output < 0.5 x ideal). Bounded instead by the run-time limit.
 *   START needs: a set duty, a valid measurement, 10.5 V <= VIN <= 13.5 V, no latched or present
 *     fault - the same conditions as the closed-loop START.
 *
 * STOP precedence: a stop request (argument `stop`) is executed first on the tick it is seen; a
 * mailbox command on the same tick is consumed with S4_RES_PREEMPTED and not executed. A fault
 * latched on the same sample still wins (mode FAULT).
 */
#ifndef P2_S4_CTRL_H
#define P2_S4_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "cl_ctrl.h"
#include "converter.h"
#include "fault.h"
#include "s4_config.h"

typedef struct {
    uint32_t profile;              /* S4_PROFILE_*                                        */
    uint32_t caps;                 /* S4_CAP_*                                            */
    uint32_t ol_duty_max_x1e4;     /* S4_OL_DUTY_MIN_X1E4 .. S4_DUTY_LIMIT_X1E4            */
    uint32_t ol_max_run_ticks;     /* 1 .. S4_RUN_TICKS_LIMIT                              */
    uint32_t bench_max_run_ticks;  /* 1 .. S4_RUN_TICKS_LIMIT                              */
} s4_config_t;

typedef struct {
    uint32_t type;                 /* S4_CMD_*                                            */
    uint32_t arg;
} s4_cmd_t;

/* Per-tick inputs besides conv_input_t (bench VIN interlock on the raw channel). */
typedef struct {
    uint16_t raw_vin;              /* raw VIN counts at the measured VREF+                 */
    float    vrefp_v;              /* measured VREF+                                       */
} s4_aux_t;

#define S4_SRC_NONE  (0u)
#define S4_SRC_CL    (1u)
#define S4_SRC_OL    (2u)
#define S4_SRC_BENCH (3u)

typedef struct {
    /* PWM decision for the driver (same meaning as cl_ctrl.h). */
    cl_action_t   action;
    uint32_t      ccr;
    uint32_t      src;             /* S4_SRC_*: which path owns the decision               */
    cl_decision_t cl;              /* the closed-loop tick's decision (for output_result)  */
    /* Command handling on this tick. */
    bool          cmd_done;        /* true: cmd_result is final; false with a command: keep
                                      the request pending for the next tick (deferred)     */
    uint32_t      cmd_result;      /* S4_RES_*                                            */
    uint32_t      cmd_detail;      /* fault masks, clear blockers or entry-refusal bits    */
    bool          stop_done;       /* the stop request was executed on this tick           */
    /* State after the tick (telemetry). */
    conv_output_t conv;            /* converter output                                    */
    conv_status_t conv_status;
    uint32_t      mode_sel;        /* selected mode                                       */
    uint32_t      mode;            /* actual: S4_MODE_FAULT while a fault is latched      */
    uint32_t      run;             /* S4_RUN_*                                            */
    uint32_t      fault_latched;   /* converter | open-loop instance                      */
    uint32_t      fault_present;
    uint32_t      fault_primary;   /* fault_code_t, highest-priority latched code          */
    uint32_t      clear_blockers;
    uint32_t      duty_req_x1e4;   /* requested duty (open loop / bench)                   */
    uint32_t      duty_x1e4;       /* conduction duty commanded on this tick (0 when off)  */
    uint32_t      vset_req_mv;     /* requested closed-loop target                         */
    float         vref_v;          /* closed-loop ramp reference used on this tick         */
    uint32_t      stop_reason;     /* S4_STOP_* of the last ended run                     */
    uint32_t      run_ticks;       /* ticks since START of the present / last run          */
} s4_out_t;

typedef struct {
    s4_config_t cfg;
    cl_ctrl_t   cl;                /* S2-CL tick with the frozen Stage 1 converter         */
    fault_t     olf;               /* open-loop protections (Stage 1 fault module)         */
    bool        olf_live;          /* olf evaluated on the last sample                     */
    uint32_t    mode_sel;
    bool        run;               /* open-loop / bench output requested                   */
    bool        pwm_on;            /* open-loop / bench output enabled, MOE confirmed      */
    uint32_t    duty_req_x1e4;
    uint32_t    duty_applied_x1e4; /* open loop: slewed duty; bench: fixed duty            */
    uint32_t    vset_req_mv;
    uint32_t    run_ticks;
    uint32_t    stop_reason;
    /* counters */
    uint32_t    output_losses;     /* open-loop / bench MOE refused or lost                */
    uint32_t    ol_timeouts;
    uint32_t    bench_timeouts;
    uint32_t    vin_interlock_exits;
    uint32_t    preempted;
    uint32_t    invariant_errors;  /* converter active outside CLOSED_LOOP (never expected) */
    uint32_t    init_marker;
} s4_ctrl_t;

#define S4_CTRL_INIT_MARKER (0x53344331u)   /* "S4C1" */

/* Configuration validation: profile, capability set (BENCH_PWM never in INTEGRATION, 8 V needs
 * a power mode), duty ceiling (above 0.45 only with the 8 V release), run limits. */
bool s4_config_valid(const s4_config_t *cfg);

/* cl_ctrl_init() (-> converter_init()), fault_init(olf), mode OFF. Returns CONV_OK, or
 * CONV_ERR_INIT for an invalid configuration (object unusable: every step gives OFF). */
conv_status_t s4_ctrl_init(s4_ctrl_t *c, const s4_config_t *cfg);

/* One 10 kHz tick. cmd may be NULL (no mailbox request this tick). stop = a stop request is
 * pending. o is always filled; o->action is CL_ACT_OFF on every error. */
conv_status_t s4_step(s4_ctrl_t *c, const conv_input_t *in, const s4_aux_t *aux,
                      const s4_cmd_t *cmd, bool stop, s4_out_t *o);

/* After the driver applied ENABLE / UPDATE: moe_set = MOE state reported by the driver. Returns
 * true if the ISR must turn the output off (enable refused or MOE lost). Updates o->duty_x1e4,
 * o->run on a loss. No effect for CL_ACT_OFF. */
bool s4_output_result(s4_ctrl_t *c, s4_out_t *o, bool moe_set);

/* True if a CLEAR on this tick reaches the converter (FAULT, no stop, not deferred by an internal
 * STOP): the ISR then lets the hardware layer clear BIF before the sample is judged (S2-0 M5). */
bool s4_clear_reaches_converter(const s4_ctrl_t *c, const s4_cmd_t *cmd, bool stop);

#endif /* P2_S4_CTRL_H */
