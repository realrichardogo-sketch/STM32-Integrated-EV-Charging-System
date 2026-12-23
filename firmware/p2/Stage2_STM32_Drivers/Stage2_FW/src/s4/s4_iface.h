/*
 * s4_iface.h - Stage 4 debugger interface (OpenOCD mdw/mww) and its pure helpers.
 *
 * Four debugger-visible objects (defined in main_s4.c; addresses are fixed by link order and
 * checked after every link by cmake/check_s4_symbols.cmake; the address table in
 * Stage4_Integration/STAGE4_OPENOCD_INTERFACE.md is generated from the ELF):
 *
 *   g_s4_cmd     s4_mbox_t    command mailbox (debugger <-> main loop) and the stop word
 *   g_s4_status  s4_status_t  identity, mode, targets, measurements (mV/mA), faults, timing
 *   g_s4_adc     s4_adc_t     coherent raw ADC snapshot, calibration, ADC_MONITOR statistics
 *   g_s4_debug   s4_debug_t   counters that attribute shutdowns and command handling
 *
 * Coherent blocks (seqlock, same rule as S2-2 g_s22_adc): the writer stores seq_end, the data,
 * then seq_begin; the reader reads the block in ascending address order (one mdw) and accepts it
 * only if seq_begin == seq_end. g_s4_status is written by the main loop only, from one control
 * tick (ISR hand-off checked with the tick counter); the ADC blocks are written by the ISR only.
 *
 * Command protocol (state-changing; see STAGE4_OPENOCD_INTERFACE.md):
 *   1. read seq_ack;  2. write cmd and arg;  3. write seq_req = seq_ack + 1 (LAST).
 *   The main loop executes a request once, when seq_req == seq_ack + 1, writes result / detail /
 *   done_cmd, then seq_ack = seq_req. Any other seq_req is acknowledged with S4_RES_SEQ_ERROR and
 *   nothing is executed; a cmd word without a new seq_req is never executed.
 *   Stop word: writing any nonzero value to g_s4_cmd.stop clears MOE from the main loop at once
 *   and requests STOP (no sequence needed); the main loop sets it back to 0.
 */
#ifndef P2_S4_IFACE_H
#define P2_S4_IFACE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s4_config.h"

/* ---- g_s4_cmd ------------------------------------------------------------------------------- */
typedef struct {
    uint32_t seq_req;      /* +0x00 debugger: written LAST, = seq_ack + 1                      */
    uint32_t cmd;          /* +0x04 debugger: S4_CMD_*                                          */
    uint32_t arg;          /* +0x08 debugger                                                    */
    uint32_t stop;         /* +0x0C debugger: nonzero = immediate STOP (firmware resets to 0)   */
    uint32_t seq_ack;      /* +0x10 firmware                                                    */
    uint32_t result;       /* +0x14 firmware: S4_RES_* of request seq_ack                       */
    uint32_t detail;       /* +0x18 firmware: masks / blockers / refusal bits                   */
    uint32_t done_cmd;     /* +0x1C firmware: cmd of request seq_ack (echo)                     */
    uint32_t done_arg;     /* +0x20 firmware: arg of request seq_ack (echo)                     */
    uint32_t stop_count;   /* +0x24 firmware: stop requests executed (stop word, STOP, B1)      */
} s4_mbox_t;

/* ---- g_s4_status (written by the main loop) ------------------------------------------------- */
typedef struct {
    uint32_t magic;            /* +0x00 S4_FW_MAGIC                                             */
    uint32_t seq_begin;        /* +0x04 seqlock (written last)                                  */
    uint32_t iface_version;    /* +0x08 S4_IFACE_VERSION                                        */
    uint32_t fw_version;       /* +0x0C S4_FW_VERSION                                           */
    uint32_t profile;          /* +0x10 S4_PROFILE_*                                            */
    uint32_t caps;             /* +0x14 S4_CAP_*                                                */
    uint32_t ol_duty_max_x1e4; /* +0x18 open-loop duty ceiling of this image                    */
    uint32_t init_err;         /* +0x1C S22_INIT_ERR_* | S4_INIT_ERR_*, 0 = ok                  */
    uint32_t reset_flags;      /* +0x20 RCC_CSR bits 31..24 at boot (cause of the last reset)   */
    uint32_t mode_req;         /* +0x24 selected mode (S4_MODE_*)                               */
    uint32_t mode;             /* +0x28 actual mode (S4_MODE_FAULT while a fault is latched)    */
    uint32_t run_state;        /* +0x2C S4_RUN_*                                                */
    uint32_t conv_state;       /* +0x30 Stage 1 conv_state_t: 0 OFF 1 SOFT_START 2 RUN 3 FAULT   */
    uint32_t vset_req_mv;      /* +0x34 requested closed-loop target                            */
    int32_t  vref_mv;          /* +0x38 applied closed-loop reference (ramp)                    */
    uint32_t duty_req_x1e4;    /* +0x3C requested duty (open loop / bench)                      */
    uint32_t duty_x1e4;        /* +0x40 applied conduction duty (0 when the output is off)      */
    uint32_t ccr1;             /* +0x44 CCR1 written                                            */
    int32_t  vin_mv;           /* +0x48 Stage 1 meas values                                     */
    int32_t  vout_meas_mv;     /* +0x4C VOUT vs GND, uncorrected (protection, D3)               */
    int32_t  vout_load_mv;     /* +0x50 VOUT - RTN, shunt-corrected (PI feedback)               */
    int32_t  iout_ma;          /* +0x54                                                         */
    uint32_t meas_status;      /* +0x58 meas_status_t of that sample                            */
    uint32_t fault_latched;    /* +0x5C FAULT_BIT mask                                          */
    uint32_t fault_present;    /* +0x60                                                         */
    uint32_t fault_primary;    /* +0x64 fault_code_t                                            */
    uint32_t clear_blockers;   /* +0x68 FAULT_CLR_* mask                                        */
    uint32_t comp1;            /* +0x6C COMP1 output                                            */
    uint32_t bif;              /* +0x70 TIM1 break flag                                         */
    uint32_t moe;              /* +0x74 TIM1 MOE                                                */
    uint32_t stop_reason;      /* +0x78 S4_STOP_* of the last ended run                         */
    uint32_t run_ms;           /* +0x7C time since START of the present / last run              */
    uint32_t isr_count;        /* +0x80 control ISR executions                                  */
    uint32_t isr_cycles_max;   /* +0x84 longest control ISR since reset (cycles at 170 MHz)     */
    uint32_t isr_cycles_last;  /* +0x88                                                         */
    uint32_t halt_reason;      /* +0x8C S22_HALT_* (written by the safe halt), 0 = running      */
    uint32_t isr_stall;        /* +0x90 1 = control ISR stopped, MOE forced off by main         */
    uint32_t last_cmd;         /* +0x94 last executed mailbox command                           */
    uint32_t last_arg;         /* +0x98                                                         */
    uint32_t last_result;      /* +0x9C                                                         */
    uint32_t last_detail;      /* +0xA0                                                         */
    uint32_t seq_end;          /* +0xA4 seqlock (written first)                                 */
} s4_status_t;

/* ---- g_s4_adc (written by the ISR; calibration words once by main before the ISR starts) --- */
typedef struct {
    uint32_t seq_begin;        /* +0x00 raw snapshot of one injected sequence                    */
    uint32_t raw_iamp;         /* +0x04 JDR1, PB1 OPAMP3 output, counts at the measured VREF+    */
    uint32_t raw_vout;         /* +0x08 JDR2, PA0                                               */
    uint32_t raw_vin;          /* +0x0C JDR3, PA1                                               */
    uint32_t sample_count;     /* +0x10 completed injected sequences                            */
    uint32_t seq_end;          /* +0x14                                                         */
    uint32_t cal_valid;        /* +0x18 1 = VREF+, DAC and zero offset accepted at start-up     */
    uint32_t vrefint_cal;      /* +0x1C factory VREFINT_CAL (counts at 3.0 V)                    */
    uint32_t vrefint_avg_x100; /* +0x20 averaged VREFINT reading, counts x 100                   */
    uint32_t vrefp_mv;         /* +0x24 measured VREF+                                          */
    uint32_t dac_code;         /* +0x28 DAC3_CH1 code of the 1.5 A COMP1 threshold              */
    uint32_t iamp_zero_x100;   /* +0x2C current channel at PWM off, raw counts x 100             */
    int32_t  offset_ua;        /* +0x30 accepted current zero offset (Stage 1 meas_cal)          */
    uint32_t mon_seq_begin;    /* +0x34 ADC_MONITOR window statistics (raw counts)               */
    uint32_t mon_n;            /* +0x38 samples in the window                                   */
    uint32_t mon_iamp_min;     /* +0x3C                                                         */
    uint32_t mon_iamp_max;     /* +0x40                                                         */
    uint32_t mon_iamp_sum;     /* +0x44                                                         */
    uint32_t mon_vout_min;     /* +0x48                                                         */
    uint32_t mon_vout_max;     /* +0x4C                                                         */
    uint32_t mon_vout_sum;     /* +0x50                                                         */
    uint32_t mon_vin_min;      /* +0x54                                                         */
    uint32_t mon_vin_max;      /* +0x58                                                         */
    uint32_t mon_vin_sum;      /* +0x5C                                                         */
    uint32_t mon_windows;      /* +0x60 completed windows since ADC_MONITOR was selected        */
    uint32_t mon_seq_end;      /* +0x64                                                         */
} s4_adc_t;

/* ---- g_s4_debug ------------------------------------------------------------------------------ */
typedef struct {
    uint32_t conv_status;      /* +0x00 last converter status (conv_status_t)                    */
    uint32_t conv_errors;      /* +0x04 ticks with status != CONV_OK (output forced off)         */
    uint32_t output_losses;    /* +0x08 MOE refused or lost while active (all modes)             */
    uint32_t internal_stops;   /* +0x0C closed-loop internal STOPs after an output loss          */
    uint32_t stale_discards;   /* +0x10 ISR: requests older than 5 ms or torn (result 9)         */
    uint32_t deferred_cmds;    /* +0x14 ISR: requests held one tick for an internal STOP         */
    uint32_t preempted_cmds;   /* +0x18 requests consumed as PREEMPTED by a STOP                 */
    uint32_t sw_off_isr;       /* +0x1C ISR ticks that turned a SET MOE off (software shutdown)  */
    uint32_t sw_off_main;      /* +0x20 main-context MOE clears that found MOE set (B1, stop
                                        word, stall)                                            */
    uint32_t b1_presses;       /* +0x24                                                         */
    uint32_t seq_errors;       /* +0x28 mailbox requests with a wrong seq_req                    */
    uint32_t ol_timeouts;      /* +0x2C                                                         */
    uint32_t bench_timeouts;   /* +0x30                                                         */
    uint32_t vin_interlock_exits; /* +0x34 bench PWM left because VIN >= 1 V                     */
    uint32_t isr_max_off;      /* +0x38 longest ISR per PWM action: OFF                          */
    uint32_t isr_max_enable;   /* +0x3C ENABLE (START tick)                                     */
    uint32_t isr_max_update;   /* +0x40 UPDATE                                                  */
    uint32_t tel_retries;      /* +0x44 main: telemetry copies retried (a tick ran meanwhile)   */
    uint32_t invariant_errors; /* +0x48 supervisor invariant violations (never expected)        */
    uint32_t wdg_enabled;      /* +0x4C 1 = IWDG running (refreshed by the main loop)            */
} s4_debug_t;

/* ---- ISR -> main hand-off of one control tick (private; formatted by the main loop) --------- */
typedef struct {
    uint32_t count;            /* isr_count after the tick (written last by the ISR)            */
    uint32_t mode_sel;
    uint32_t mode;
    uint32_t run;
    uint32_t conv_state;
    uint32_t vset_req_mv;
    uint32_t duty_req_x1e4;
    uint32_t duty_x1e4;
    uint32_t ccr1;
    float    vref_v;
    float    vin_v;
    float    vout_meas_v;
    float    vout_load_v;
    float    iout_a;
    uint32_t meas_status;
    uint32_t fault_latched;
    uint32_t fault_present;
    uint32_t fault_primary;
    uint32_t clear_blockers;
    uint32_t comp1;
    uint32_t bif;
    uint32_t moe;
    uint32_t stop_reason;
    uint32_t run_ticks;
    uint32_t isr_cycles_max;
    uint32_t isr_cycles_last;
} s4_tel_t;

/* ---- Pure helpers (host-tested) -------------------------------------------------------------- */
/* Mailbox state of (seq_req, seq_ack). */
#define S4_MBOX_IDLE       (0u)   /* seq_req == seq_ack: nothing to do                          */
#define S4_MBOX_NEW        (1u)   /* seq_req == seq_ack + 1: execute once                       */
#define S4_MBOX_SEQ_ERROR  (2u)   /* anything else: acknowledge with S4_RES_SEQ_ERROR           */
uint32_t s4_mbox_state(uint32_t seq_req, uint32_t seq_ack);

/* x (V or A) -> mV / mA, rounded half away from zero; INT32_MIN for a non-finite value (never a
 * plausible reading); limited to +-1e9. */
int32_t s4_milli(float x);

/* Fills the data words of g_s4_status (not magic, identity, seq words, halt_reason, isr_stall or
 * the last_* command words) from one tick. run_ms = run_ticks / 10. */
void s4_status_from_tel(s4_status_t *st, const s4_tel_t *t);

/* ADC_MONITOR window statistics of raw counts (channels: 0 IAMP, 1 VOUT, 2 VIN). */
#define S4_MON_WINDOW      (1000u)   /* 0.1 s at 10 kHz; sum <= 1000 x 4095 fits 32 bits        */
typedef struct {
    uint32_t n;
    uint32_t min[3];
    uint32_t max[3];
    uint32_t sum[3];
} s4_mon_t;
void s4_mon_reset(s4_mon_t *m);
/* Adds one sample; returns true when the window is complete (the caller publishes, then resets). */
bool s4_mon_add(s4_mon_t *m, uint16_t iamp, uint16_t vout, uint16_t vin);

/* Layout checks: these offsets are documented and used by the OpenOCD scripts. */
_Static_assert(offsetof(s4_mbox_t, seq_ack) == 0x10u, "g_s4_cmd layout");
_Static_assert(sizeof(s4_mbox_t) == 0x28u, "g_s4_cmd layout");
_Static_assert(offsetof(s4_status_t, mode) == 0x28u, "g_s4_status layout");
_Static_assert(offsetof(s4_status_t, moe) == 0x74u, "g_s4_status layout");
_Static_assert(offsetof(s4_status_t, isr_cycles_max) == 0x84u, "g_s4_status layout");
_Static_assert(offsetof(s4_status_t, seq_end) == 0xA4u, "g_s4_status layout");
_Static_assert(offsetof(s4_adc_t, seq_end) == 0x14u, "g_s4_adc layout");
_Static_assert(offsetof(s4_adc_t, mon_seq_end) == 0x64u, "g_s4_adc layout");
_Static_assert(offsetof(s4_debug_t, wdg_enabled) == 0x4Cu, "g_s4_debug layout");

#endif /* P2_S4_IFACE_H */
