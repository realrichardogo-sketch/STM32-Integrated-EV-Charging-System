/*
 * p3_simconv.h - SIMULATED converter platform for host tests and the SIL (never hardware).
 *
 * Real code: Project 2 s4_ctrl (supervisor), cl_ctrl, the frozen Stage 1 converter / PI / ramp /
 * fault / meas, s4_status_from_tel(), and the frozen Stage 1 averaged plant buck_model.c.
 * Emulated (not the firmware code): the control-ISR glue of main_p3.c (request slot, stop
 * channel precedence, MOE set / refused / lost, COMP1 -> break latch, telemetry hand-off) and
 * the main-loop ISR-stall supervision. Measurements are ideal plant values (no ADC noise).
 */
#ifndef P3_SIMCONV_H
#define P3_SIMCONV_H

#include <stdbool.h>
#include <stdint.h>

#include "buck_model.h"
#include "s4_ctrl.h"
#include "s4_iface.h"
#include "p3_types.h"

typedef struct {
    s4_ctrl_t     c;
    s4_out_t      o;
    buck_model_t  plant;
    double        vin_v;
    double        i_offset_a;      /* added to the measured current (sensor offset)       */
    bool          moe;
    bool          bif;
    bool          comp_force;      /* injection: COMP1 high                               */
    bool          meas_bad;        /* injection: measurement status MEAS_ERR_RANGE        */
    bool          stalled;         /* injection: control ISR stops                        */
    uint32_t      stall_t_ms;
    bool          isr_stall;       /* main-loop supervision fired (MOE forced off)        */
    bool          reject_all;      /* injection: every request answered REJ_STATE         */
    bool          no_answer;       /* injection: requests never answered                  */
    /* request slot */
    bool          req_pending;
    bool          req_done;
    uint32_t      req_type, req_arg, req_t_ms;
    uint32_t      res, det;
    bool          stop_pending;
    /* telemetry */
    uint32_t      ticks;
    uint32_t      now_ms;
    s4_tel_t      tel;
    uint32_t      tel_ms;
    s4_status_t   st;
    uint32_t      stops, posts, enables;
} p3_simconv_t;

void p3_simconv_init(p3_simconv_t *s, double vin_v, double r_load_ohm);
void p3_simconv_set_load(p3_simconv_t *s, double r_load_ohm);
/* One 100 us control tick at virtual time now_ms. */
void p3_simconv_tick(p3_simconv_t *s, uint32_t now_ms);
/* Main-loop part: stall supervision + coherent snapshot (as main_p3.c tel_publish_ + p3_meas). */
void p3_simconv_snapshot(p3_simconv_t *s, uint32_t now_ms, p3_meas_t *m);
p3_conv_ops_t p3_simconv_ops(p3_simconv_t *s);
float p3_simconv_vload(const p3_simconv_t *s);

#endif /* P3_SIMCONV_H */
