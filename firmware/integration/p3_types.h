/*
 * p3_types.h - Project 3 shared types: measurement snapshot, converter command port, event log
 * and freeze-frame records. Pure C (no HAL).
 */
#ifndef P3_TYPES_H
#define P3_TYPES_H

#include <stdbool.h>
#include <stdint.h>

/* ---- Coherent measurement snapshot (one control tick) ----------------------------------------
 * Produced in the foreground from the Project 2 seqlock-protected telemetry (s4_status_from_tel).
 * t_ms is the HAL tick read INSIDE the control ISR at that sample; it is never refreshed by a
 * later read. seq = control-ISR tick count of the sample. */
typedef struct {
    uint32_t seq;            /* ISR tick count (0 = no sample yet)                        */
    uint32_t t_ms;           /* HAL tick at the sample (ISR)                              */
    int32_t  vin_mv;
    int32_t  vout_mv;        /* VOUT - RTN, shunt-corrected (Stage 1 vout_load)           */
    int32_t  vout_meas_mv;   /* VOUT vs GND, uncorrected (protection value)               */
    int32_t  iout_ma;        /* signed: offset noise may read slightly negative           */
    uint32_t duty_x1e4;      /* applied conduction duty, 0 when off                       */
    uint32_t conv_state;     /* Stage 1 conv_state_t                                      */
    uint32_t mode;           /* S4_MODE_* (actual)                                         */
    uint32_t run;            /* S4_RUN_*                                                   */
    uint32_t fault_latched;  /* Stage 1 FAULT_BIT mask                                     */
    uint32_t fault_present;
    uint32_t fault_primary;  /* fault_code_t                                               */
    uint32_t stop_reason;    /* S4_STOP_* of the last ended run                            */
    uint32_t meas_status;    /* meas_status_t (0 = MEAS_OK)                                */
    uint32_t moe;            /* TIM1 MOE                                                   */
    uint32_t bif;            /* TIM1 break flag                                            */
    uint32_t comp1;          /* COMP1 output                                               */
    uint32_t init_err;       /* firmware init error bits, 0 = ok                           */
    uint32_t isr_stall;      /* 1 = control ISR stopped, MOE forced off                    */
    uint8_t  valid;          /* 1: sample exists, meas_status OK, init ok, ISR alive       */
} p3_meas_t;

/* ---- Converter command port (implemented by the platform) -----------------------------------
 * Non-blocking. post() places ONE request (S4_CMD_* type, arg) in the main -> ISR request slot;
 * false if the slot is busy or the ISR is not running. poll() returns true once the last posted
 * request is finished (result = S4_RES_*). stop_now() clears MOE at once from the caller's
 * context and raises the ISR stop channel (precedence over any request). */
typedef struct {
    bool (*post)(void *ctx, uint32_t type, uint32_t arg);
    bool (*poll)(void *ctx, uint32_t *result, uint32_t *detail);
    void (*stop_now)(void *ctx);
    void *ctx;
} p3_conv_ops_t;

/* ---- Event log -------------------------------------------------------------------------------- */
#define P3_EVLOG_LEN 64u
typedef struct {
    uint32_t t_ms;
    uint16_t type;           /* P3_EV_*                                                    */
    uint16_t prev;           /* previous state / value (type-specific)                     */
    uint16_t next;           /* new state / value                                          */
    uint16_t pad;
    uint32_t arg;            /* type-specific detail                                       */
} p3_event_t;

typedef struct {
    p3_event_t e[P3_EVLOG_LEN];
    uint32_t   total;        /* events recorded since init (saturating)                    */
    uint32_t   head;         /* index of the next write                                    */
} p3_evlog_t;

#define P3_EV_BOOT          1u   /* arg = reset flags                                      */
#define P3_EV_P1_STEP       2u   /* prev/next = protocol step                              */
#define P3_EV_P1_PHASE      3u   /* prev/next = GBT_NODE_PHASE_*                           */
#define P3_EV_OUT_CMD       4u   /* prev = enabled, next = voltage/100, arg = current mA    */
#define P3_EV_AD_STATE      5u   /* prev/next = P3_AD_*                                    */
#define P3_EV_AD_REFUSE     6u   /* next = P3_REF_*, arg = requested voltage mV            */
#define P3_EV_AD_FAULT      7u   /* next = P3_FLT_* bit set, arg = detail                  */
#define P3_EV_CONV_STATE    8u   /* prev/next = conv_state                                 */
#define P3_EV_CONV_FAULT    9u   /* next = fault_primary, arg = latched mask               */
#define P3_EV_STOP_REQ     10u   /* next = GBT_STOP_REASON_*, arg = source P3_SRC_*         */
#define P3_EV_COMM_TIMEOUT 11u   /* arg = CEM err fields                                   */
#define P3_EV_CAN_STATE    12u   /* prev/next = GBT_CAN_STATE_*                            */
#define P3_EV_ARM          13u   /* arg = armed max voltage, next = result                 */
#define P3_EV_DISARM       14u   /* next = reason                                          */
#define P3_EV_CLEAR        15u   /* next = result                                          */
#define P3_EV_RESTART      16u   /* next = result                                          */
#define P3_EV_OPER_STOP    17u   /* next = source P3_SRC_*                                  */
#define P3_EV_RX_OVERFLOW  18u   /* arg = total lost frames                                */
#define P3_EV_FREEZE       19u   /* arg = trigger                                          */
#define P3_EV_CONV_REQ     20u   /* prev = S4 command, next = S4 result                    */

#define P3_SRC_P1          1u    /* Project 1 command (enabled = 0)                        */
#define P3_SRC_UART        2u
#define P3_SRC_B1          3u
#define P3_SRC_STOPWORD    4u
#define P3_SRC_ADAPTER     5u

/* ---- Freeze frame (first fault since boot / CLEAR) ------------------------------------------- */
typedef struct {
    uint32_t valid;          /* 1 = captured                                               */
    uint32_t count;          /* fault triggers since capture (first is kept)               */
    uint32_t trigger;        /* P3_FREEZE_*                                                */
    uint32_t t_ms;
    uint32_t fw_version;
    uint32_t reset_flags;
    uint32_t p1_phase;
    uint32_t p1_step;
    uint32_t p1_stop_reason;
    uint32_t ad_state;
    uint32_t ad_faults;
    uint32_t ad_detail;
    uint32_t cmd_enabled;    /* last valid charging command delivered by Project 1         */
    uint32_t cmd_voltage_mv;
    uint32_t cmd_current_ma;
    p3_meas_t meas;
    uint32_t can_state;
    uint32_t can_tec;
    uint32_t can_rec;
    uint32_t crc32;          /* CRC-32 (IEEE) over every byte before this field            */
} p3_freeze_t;

#define P3_FREEZE_AD_FAULT    1u
#define P3_FREEZE_CONV_FAULT  2u
#define P3_FREEZE_P1_TIMEOUT  3u

#endif /* P3_TYPES_H */
