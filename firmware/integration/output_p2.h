/*
 * output_p2.h - Project 3 converter backend for the Project 1 output interface (app/output_if.h).
 *
 * Replaces app/sim_plant.c in the integrated build (the simulated backend stays in the Project 1
 * regression suite). Pure C, no HAL: the converter is reached only through p3_conv_ops_t (the
 * Project 2 main -> control-ISR request slot and stop channel), so the protocol layer never
 * writes duty, CCR1 or MOE and never bypasses the Project 2 supervisor (s4_ctrl / converter).
 *
 * Sink semantics (ND-1 apply(), main context, never blocks):
 *   enabled = 0 : MOE is cleared synchronously (stop_now) and the ISR stop channel is raised
 *                 (precedence over any pending request). Returns GBT_HAL_OK: the physical output
 *                 is OFF when apply() returns.
 *   enabled = 1 : the request is VALIDATED synchronously (arming, latched faults, exact voltage
 *                 allowlist, no Project 1 clamping, CV mode, current-limit envelope, fresh valid
 *                 telemetry). A refusal returns GBT_HAL_E_STATE / E_PARAM -> the unchanged
 *                 Project 1 core stops the session (output failure, ND-7 -> CST).
 *                 An accepted request returns GBT_HAL_OK = "validated and queued to the
 *                 converter" - NOT "running". The converter's actual progress is reported by
 *                 the adapter state (REQUESTED -> STARTING -> RUNNING) and by the measured
 *                 feedback; any later rejection or failure latches an adapter fault and raises
 *                 a Project 1 stop request (p3_out_take_stop_request).
 *   An identical or current-only update of an active target never restarts the converter.
 * feedback(): the latest coherent measurement with its ISR timestamp (never re-stamped);
 *   valid = 0 when missing, invalid or older than P3_FB_MAX_AGE_MS.
 */
#ifndef P3_OUTPUT_P2_H
#define P3_OUTPUT_P2_H

#include <stdbool.h>
#include <stdint.h>

#include "app/output_if.h"
#include "protocol/gbt_node.h"
#include "p3_config.h"
#include "p3_types.h"

/* Adapter states */
#define P3_AD_OFF        0u   /* output off, nothing pending                                 */
#define P3_AD_REQUESTED  1u   /* start validated; MODE / SET_VREF / START requests in flight */
#define P3_AD_STARTING   2u   /* START accepted by the converter; soft start                 */
#define P3_AD_RUNNING    3u   /* converter RUN, ramp at target                               */
#define P3_AD_STOPPING   4u   /* stop issued (MOE already off); waiting for converter OFF    */
#define P3_AD_FAULT      5u   /* latched adapter fault; needs CLEAR                          */

/* Refusal codes of apply(enabled = 1) */
#define P3_REF_NONE        0u
#define P3_REF_NOT_ARMED   1u
#define P3_REF_LATCHED     2u
#define P3_REF_VOLTAGE     3u   /* not in the exact allowlist of this build            */
#define P3_REF_CLAMPED     4u   /* Project 1 changed the BCL demand (CML/BCP clamp)    */
#define P3_REF_MODE_CC     5u   /* constant-current request: not implemented           */
#define P3_REF_CURRENT     6u   /* current limit below the safe envelope               */
#define P3_REF_MEAS        7u   /* telemetry missing / invalid / stale                 */
#define P3_REF_CONV_FAULT  8u   /* Project 2 fault latched                             */
#define P3_REF_BUSY        9u   /* stop or request still in progress                   */
#define P3_REF_ARM_LIMIT  10u   /* above the armed maximum voltage                     */
#define P3_REF_NO_BCL     11u   /* no decoded BCL to cross-check                       */

/* Latched adapter fault bits */
#define P3_FLT_CONV_REJECT     (1u << 0)
#define P3_FLT_CONV_FAULT      (1u << 1)
#define P3_FLT_UNEXPECTED_STOP (1u << 2)
#define P3_FLT_ISR_STALL       (1u << 3)
#define P3_FLT_MEAS_STALE      (1u << 4)
#define P3_FLT_COMM_LOSS       (1u << 5)
#define P3_FLT_BUS_OFF         (1u << 6)
#define P3_FLT_START_TIMEOUT   (1u << 7)
#define P3_FLT_CURRENT_LIMIT   (1u << 8)
#define P3_FLT_STOP_TIMEOUT    (1u << 9)

/* Results of arm / clear */
#define P3_RES_OK       0u
#define P3_RES_BUSY     1u
#define P3_RES_STATE    2u
#define P3_RES_PARAM    3u
#define P3_RES_FAULT    4u
#define P3_RES_MEAS     5u
#define P3_RES_PENDING  6u

/* Disarm reasons */
#define P3_DISARM_OPERATOR 1u
#define P3_DISARM_P1_STOP  2u
#define P3_DISARM_FAULT    3u
#define P3_DISARM_EXPIRED  4u

/* Request transaction steps */
#define P3_TX_NONE      0u
#define P3_TX_MODE      1u
#define P3_TX_VREF      2u
#define P3_TX_START     3u
#define P3_TX_CLEAR     4u
#define P3_TX_VREF_ONLY 5u

typedef void (*p3_event_fn)(void *ctx, uint16_t type, uint16_t prev, uint16_t next, uint32_t arg);

/* Link supervision inputs (computed by the application each pass). */
typedef struct {
    uint8_t  bus_off;        /* CAN controller bus-off                                 */
    uint8_t  bcl_seen;       /* last_bcl_ms is valid                                   */
    uint32_t last_bcl_ms;    /* time the last valid BCL restarted TO-14                */
} p3_link_t;

struct output_if_backend {
    p3_conv_ops_t     ops;
    uint32_t          vmask;           /* enabled operating points (P3_VMASK_*)          */
    const gbt_node_t *node;            /* charger node: BCL cross-check (read only)      */
    p3_event_fn       event;
    void             *ev_ctx;
    uint32_t          now_ms;          /* set before every gbt_integ_step()              */
    p3_meas_t         meas;            /* latest coherent snapshot                       */
    uint8_t           state;           /* P3_AD_*                                        */
    uint32_t          state_t_ms;
    uint32_t          faults;          /* P3_FLT_* (latched)                             */
    uint32_t          fault_detail;
    uint8_t           last_refusal;    /* P3_REF_*                                       */
    uint32_t          refusals;
    uint8_t           armed;
    uint8_t           started;         /* a start was accepted since the last arm        */
    uint32_t          arm_max_mv;
    uint32_t          arm_t_ms;
    uint32_t          target_mv;
    uint32_t          ilim_ma;
    uint8_t           tx_step;         /* P3_TX_* next request to issue / in flight      */
    uint8_t           tx_posted;
    uint32_t          tx_cmd;          /* S4 command in flight                           */
    uint32_t          tx_t_ms;
    uint32_t          start_ack_ms;
    uint8_t           ilim_over;
    uint32_t          ilim_since_ms;
    uint8_t           clear_pending;
    uint32_t          clear_result;    /* P3_RES_* of the last CLEAR                     */
    uint8_t           stop_req;        /* Project 1 stop request pending                 */
    uint8_t           stop_req_reason; /* GBT_STOP_REASON_*                              */
    uint32_t          last_conv_cmd;
    uint32_t          last_conv_result;
    uint32_t          last_conv_detail;
    uint32_t          applies;
    uint32_t          starts;
    uint32_t          stops;
    uint32_t          fault_events;
};

void p3_out_init(output_if_backend_t *a, const p3_conv_ops_t *ops, uint32_t vmask,
                 p3_event_fn event, void *ev_ctx);
void p3_out_set_node(output_if_backend_t *a, const gbt_node_t *node);
void p3_out_set_now(output_if_backend_t *a, uint32_t now_ms);
void p3_out_set_meas(output_if_backend_t *a, const p3_meas_t *m);
/* Foreground pass after gbt_integ_step(): finishes / issues requests, supervises the run. */
void p3_out_poll(output_if_backend_t *a, uint32_t now_ms, const p3_link_t *link);
uint32_t p3_out_arm(output_if_backend_t *a, uint32_t max_mv, uint32_t now_ms);
void p3_out_disarm(output_if_backend_t *a, uint32_t reason);
uint32_t p3_out_clear(output_if_backend_t *a, uint32_t now_ms);
/* Operator stop (UART STOP, B1, stop word): output off at once, Project 1 stop request (REQUEST). */
void p3_out_operator_stop(output_if_backend_t *a, uint32_t source, uint32_t now_ms);
/* Returns true once per pending Project 1 stop request. */
bool p3_out_take_stop_request(output_if_backend_t *a, uint8_t *reason);
bool p3_out_meas_fresh(const output_if_backend_t *a, uint32_t now_ms, uint32_t max_age_ms);

/* Pure helpers (host-tested). */
uint32_t p3_round_to_100(int32_t v);      /* <= 0 -> 0; nearest 100, halves up              */
bool     p3_voltage_allowed(uint32_t vmask, uint32_t mv);
uint32_t p3_ilim_min_ma(uint32_t mv);     /* 0 = operating point unknown                    */
const char *p3_ad_state_name(uint32_t st);
const char *p3_ref_name(uint32_t ref);

#endif /* P3_OUTPUT_P2_H */
