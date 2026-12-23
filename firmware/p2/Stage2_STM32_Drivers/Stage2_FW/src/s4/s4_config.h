/*
 * s4_config.h - Stage 4 integrated firmware (p2_s4_*_fw): identity, modes, capabilities, command
 *               and result codes, and the open-loop / bench limits.
 *
 * Pure C11 (no CMSIS): shared by the firmware and the host tests.
 *
 * Units used across the Stage 4 interface:
 *   voltages  mV (int32)        currents  mA (int32)        time  ticks of 100 us or ms
 *   duty      x1e4 = 0.01 % steps of the Q1 CONDUCTION duty (Stage 1 duty semantics; PA8 high
 *             fraction, TC4426 inverting, P-MOSFET). 10000 = 100 %.
 *   cycles    CPU cycles at 170 MHz (DWT CYCCNT)
 */
#ifndef P2_S4_CONFIG_H
#define P2_S4_CONFIG_H

#include "board.h"    /* P2_TIM1_ARR, P2_TICK_HZ (S2-1, unchanged)        */
#include "config.h"   /* Stage 1 (frozen): P2_CFG_*, P2_HW_*               */

/* ---- Identity --------------------------------------------------------------------------------- */
#define S4_FW_MAGIC              (0x53344657u)   /* "S4FW" in g_s4_status.magic                 */
#define S4_IFACE_VERSION         (1u)            /* debugger interface layout version            */
#define S4_FW_VERSION            (0x00040001u)   /* Stage 4 integrated firmware, revision 1      */

/* ---- Build profiles (g_s4_status.profile) ------------------------------------------------------ */
#define S4_PROFILE_BENCH         (1u)   /* isolated NUCLEO bench only (J3 unplugged)                 */
#define S4_PROFILE_INTEGRATION   (2u)   /* protected power-board integration image                  */

/* ---- Capability flags (g_s4_status.caps). Fixed at build time; no runtime command changes them. */
#define S4_CAP_ADC_MONITOR       (1u << 0)
#define S4_CAP_OPEN_LOOP         (1u << 1)   /* protected fixed-duty open loop                       */
#define S4_CAP_CLOSED_LOOP       (1u << 2)   /* frozen Stage 1 converter: 2 V and 5 V targets        */
#define S4_CAP_VSET_8V           (1u << 3)   /* 8 V target and open-loop duty above the 8 V-free cap */
#define S4_CAP_BENCH_PWM         (1u << 4)   /* bench-only fixed-duty PWM (VIN < 1 V interlock)      */
#define S4_CAP_ALL               (0x1Fu)

/* ---- Modes ------------------------------------------------------------------------------------- */
#define S4_MODE_OFF              (0u)
#define S4_MODE_ADC_MONITOR      (1u)
#define S4_MODE_OPEN_LOOP        (2u)
#define S4_MODE_CLOSED_LOOP      (3u)
#define S4_MODE_BENCH_PWM        (4u)
#define S4_MODE_FAULT            (5u)   /* reported only (actual mode while a fault is latched)      */

/* Run state within OPEN_LOOP / CLOSED_LOOP / BENCH_PWM. */
#define S4_RUN_IDLE              (0u)   /* output off                                               */
#define S4_RUN_RAMP              (1u)   /* output on, moving toward the target (soft start / slew)  */
#define S4_RUN_STEADY            (2u)   /* output on, at the target                                 */

/* ---- Commands (g_s4_cmd.cmd; arg in g_s4_cmd.arg) ---------------------------------------------- */
#define S4_CMD_NONE              (0u)
#define S4_CMD_STOP              (1u)   /* arg ignored. Also: g_s4_cmd.stop != 0, and B1             */
#define S4_CMD_START             (2u)   /* arg ignored. Starts the selected power mode               */
#define S4_CMD_CLEAR             (3u)   /* arg ignored. FAULT -> OFF only; never starts              */
#define S4_CMD_SET_VREF          (4u)   /* arg: target in mV, exactly 2000, 5000 (or 8000 if released) */
#define S4_CMD_SET_DUTY          (5u)   /* arg: duty x1e4 (open loop: 100..max; bench: 1000/5000/8000) */
#define S4_CMD_MODE              (6u)   /* arg: S4_MODE_OFF .. S4_MODE_BENCH_PWM                     */
#define S4_CMD_COUNT             (7u)

/* ---- Command results (g_s4_cmd.result). 0..6 are identical to Stage 1 conv_cmd_result_t. ------- */
#define S4_RES_NONE              (0u)
#define S4_RES_ACCEPTED          (1u)
#define S4_RES_REJ_STATE         (2u)   /* not allowed in the present run state                      */
#define S4_RES_REJ_PARAM         (3u)   /* argument invalid, or target / duty not set                */
#define S4_RES_REJ_VIN           (4u)   /* START: VIN outside 10.5 .. 13.5 V                         */
#define S4_RES_REJ_FAULT         (5u)   /* fault latched or condition present (detail: masks)        */
#define S4_RES_REJ_UNSAFE        (6u)   /* CLEAR blocked (detail: FAULT_CLR_* blockers)              */
#define S4_RES_NOT_EXECUTED      (7u)   /* control ISR not running, init error, or ISR timeout       */
#define S4_RES_UNKNOWN           (8u)   /* unknown command code                                      */
#define S4_RES_STALE             (9u)   /* request older than 5 ms when the ISR saw it; not executed */
#define S4_RES_REJ_MODE          (10u)  /* not allowed in the selected mode / transition not allowed */
#define S4_RES_REJ_CAPABILITY    (11u)  /* capability not built into this image                      */
#define S4_RES_PREEMPTED         (12u)  /* a STOP was executed on the same tick; not executed        */
#define S4_RES_SEQ_ERROR         (13u)  /* g_s4_cmd.seq_req != seq_ack + 1; not executed             */
#define S4_RES_REJ_INTERLOCK     (14u)  /* bench PWM entry refused (detail: S22_TEST_REF_* bits)     */

/* ---- Stop reasons (g_s4_status.stop_reason: why the last run ended) ---------------------------- */
#define S4_STOP_NONE             (0u)
#define S4_STOP_CMD              (1u)   /* STOP command, stop word, B1, or MODE OFF                  */
#define S4_STOP_FAULT            (2u)   /* a fault latched                                           */
#define S4_STOP_TIMEOUT          (3u)   /* open-loop / bench run-time limit reached                  */
#define S4_STOP_OUTPUT_LOST      (4u)   /* MOE refused or lost (break, B1/stall clear in main)       */
#define S4_STOP_VIN_INTERLOCK    (5u)   /* bench PWM: VIN channel reads >= 1 V                       */

/* ---- Initialization errors (g_s4_status.init_err), in addition to S22_INIT_ERR_* bits 0..6 ---- */
#define S4_INIT_ERR_CONFIG       (1u << 7)   /* build configuration rejected by s4_config_valid()  */
#define S4_INIT_ERR_WDG          (1u << 8)   /* IWDG did not accept prescaler / reload             */

/* ---- Closed-loop targets ------------------------------------------------------------------------ */
#define S4_VSET_2V_MV            (2000u)
#define S4_VSET_5V_MV            (5000u)
#define S4_VSET_8V_MV            (8000u)   /* only with S4_CAP_VSET_8V (L1 qualification open)      */

/* ---- Open-loop limits ---------------------------------------------------------------------------- */
#define S4_DUTY_FULL_X1E4        (10000u)
#define S4_OL_DUTY_MIN_X1E4      (100u)    /* 1 %: lower bound of SET_DUTY (0 is not a duty: STOP)  */
/* Highest open-loop duty while 8 V operation is unreleased: 0.45 x 13.5 V = 6.1 V ideal at the
 * highest START input, i.e. below the 8 V operating point that needs the L1 qualification (C1). */
#define S4_OL_DUTY_MAX_NO8V_X1E4 (4500u)
#define S4_DUTY_LIMIT_X1E4       (8000u)   /* absolute ceiling = P2_CFG_DUTY_MAX (0.80)             */
/* Duty slew: 2 x 1e-4 per 100 us tick = 2.0 /s. At the highest START input (13.5 V) that is 27 V/s
 * of ideal output, not faster than the frozen Stage 1 soft-start ramp (40 V/s). */
#define S4_OL_SLEW_X1E4_PER_TICK (2u)
#define S4_RUN_TICKS_LIMIT       (3000000u) /* 300 s: largest accepted build-time run limit        */
#define S4_OL_RUN_TICKS_DEFAULT  (600000u)  /* 60 s per open-loop START                            */
#define S4_BENCH_RUN_TICKS_DEFAULT (600000u) /* 60 s per bench PWM START                           */

/* ---- Bench PWM duties (bare NUCLEO only): S2-1 D10 / D50 / D80 ------------------------------- */
#define S4_BENCH_D10_X1E4        (1000u)
#define S4_BENCH_D50_X1E4        (5000u)
#define S4_BENCH_D80_X1E4        (8000u)

_Static_assert(S4_DUTY_LIMIT_X1E4 * P2_TIM1_ARR / S4_DUTY_FULL_X1E4 == P2_TIM1_ARR - P2_CCR_D80,
               "duty ceiling must equal the S2-1 D80 limit (CCR1 340)");
_Static_assert(S4_OL_DUTY_MAX_NO8V_X1E4 < S4_DUTY_LIMIT_X1E4, "8 V-free open-loop cap");
_Static_assert((S4_OL_SLEW_X1E4_PER_TICK * P2_TICK_HZ * 135u) <= (400u * S4_DUTY_FULL_X1E4),
               "open-loop slew x 13.5 V must not exceed the 40 V/s Stage 1 ramp");
_Static_assert(P2_TICK_HZ == P2_CFG_CONTROL_FREQ_HZ, "control tick = Stage 1 control rate (Ts)");
_Static_assert(S4_OL_RUN_TICKS_DEFAULT <= S4_RUN_TICKS_LIMIT, "run limit");
_Static_assert(S4_BENCH_RUN_TICKS_DEFAULT <= S4_RUN_TICKS_LIMIT, "run limit");

#endif /* P2_S4_CONFIG_H */
