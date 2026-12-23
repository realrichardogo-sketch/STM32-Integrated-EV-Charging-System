/*
 * main_cl.c - S2 closed-loop firmware (p2_s2_cl_fw): the frozen Stage 1 converter_step() (PI,
 *             ramp, fault, meas) in the 10 kHz control ISR, on the S2-2 drivers.
 *
 * Separate target. The bench-tested S2-2 r3 target (p2_s2_2_fw, src/s2_2/main_s22.c, open-loop
 * ol_ctrl and BENCH D50) is unchanged. Reused unchanged from S2-2: s22_analog.c (ADC1, VREF+,
 * DAC3, OPAMP3, COMP1, injected sequence on TIM1 TRGO2), s22_pwm.c (TIM1 + COMP1 break, MOE
 * handling with the r3 read-back fix), s22_time.c, s22_logic.c (count normalization, duty ->
 * CCR1, mailbox freshness), S2-1 clock.c, the generated safe vector table. The mailbox protocol
 * is the S2-2 one (same tag / age / result rules, same codes 1-6); BENCH D50 (code 7) does not
 * exist here and returns 8.
 *
 * Start-up (identical order to S2-2; PWM stays unconfigured until step 6):
 *   1. HSI16 -> 170 MHz   2. LD2, B1, PB5, cycle counter   3. analog front end
 *   4. current zero offset -> Stage 1 meas_cal   5. cl_ctrl_init() -> converter_init()
 *   6. TIM1 with COMP1 break armed, MOE = 0   7. ADC injected sequence -> 10 kHz control ISR
 *   Any error in 3-5: steps 6-7 are skipped, LD2 4 Hz, PWM can never be enabled.
 *
 * Control ISR (ADC1 JEOS, 10 kHz, priority 0; owns the converter): snapshot, at most one command,
 * M5 BIF clear on CLEAR, conv_input_t = {meas status, meas, live COMP1, TIM1 BIF},
 * cl_ctrl_step() (converter_step() exactly once), apply the decision with the S2-2 PWM driver.
 *
 * Operator interface (debugger mailbox, OpenOCD mww):
 *   g_cl_cmd: 1 STOP  2 START  3 CLEAR  4 SET 2 V  5 SET 5 V  6 SET 8 V
 *   g_cl_cmd_result: conv_cmd_result_t (1 accepted, 2 wrong state, 3 bad/unset setpoint, 4 VIN
 *   outside 10.5..13.5 V, 5 fault latched/present, 6 CLEAR blocked), 7 not executed, 8 unknown
 *   command, 9 discarded as stale. B1: immediate MOE clear in main context, then STOP.
 *   LD2: on = MOE set; 1 Hz = FAULT; off = OFF; 4 Hz = init error or ISR stall.
 *
 * BUCK POWER STAGE: powered integration is BLOCKED. Not authorized for use with the Buck PCB.
 */
#include <math.h>    /* isfinite() macro only */
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#include "board.h"
#include "cl_ctrl.h"
#include "clock.h"
#include "config.h"
#include "meas.h"
#include "s22_config.h"
#include "s22_hw.h"
#include "s22_logic.h"
#include "stm32g4xx.h"

/* ---- Debugger-visible data ------------------------------------------------------------------ */
/* Same word layout as the S2-2 g_s22 telemetry (S2_2_HANDOFF.md section 5.1), magic "S2CL". */
typedef struct {
    uint32_t magic;            /* +0x00  0x5332434C "S2CL" */
    uint32_t init_err;         /* +0x04  S22_INIT_ERR_* bits, 0 = ok */
    uint32_t state;            /* +0x08  conv_state_t: 0 OFF 1 SOFT_START 2 RUN 3 FAULT */
    uint32_t fault_latched;    /* +0x0C  FAULT_BIT mask (Stage 1 fault.h) */
    uint32_t fault_present;    /* +0x10 */
    uint32_t fault_primary;    /* +0x14  fault_code_t */
    uint32_t clear_blockers;   /* +0x18  FAULT_CLR_* mask */
    uint32_t isr_count;        /* +0x1C  control ISR executions */
    uint32_t raw_iamp;         /* +0x20  raw ADC counts (at the measured VREF+) */
    uint32_t raw_vout;         /* +0x24 */
    uint32_t raw_vin;          /* +0x28 */
    int32_t  vin_mv;           /* +0x2C  Stage 1 meas values, mV / mA */
    int32_t  vout_meas_mv;     /* +0x30 */
    int32_t  vout_load_mv;     /* +0x34 */
    int32_t  iout_ma;          /* +0x38 */
    int32_t  vref_mv;          /* +0x3C  ramp reference used this tick */
    int32_t  vset_mv;          /* +0x40  stored setpoint */
    uint32_t duty_x1e4;        /* +0x44  Q1 conduction duty applied, 0.01 % */
    uint32_t ccr1;             /* +0x48  CCR1 preload written */
    uint32_t comp1;            /* +0x4C  COMP1 output (1 = above threshold) */
    uint32_t bif;              /* +0x50  TIM1 break flag */
    uint32_t moe;              /* +0x54  TIM1 MOE */
    uint32_t meas_status;      /* +0x58  meas_status_t */
    uint32_t vrefp_mv;         /* +0x5C  measured VREF+ */
    uint32_t dac_code;         /* +0x60  DAC3_CH1 threshold code */
    int32_t  offset_ua;        /* +0x64  current zero offset (uA) */
    uint32_t isr_cycles_max;   /* +0x68  longest ISR (CPU cycles at 170 MHz) */
    uint32_t halt_reason;      /* +0x6C  S22_HALT_*, 0 = running */
    uint32_t isr_stall;        /* +0x70  1 = control ISR stopped, MOE forced off by main */
    uint32_t last_cmd;         /* +0x74 */
    uint32_t last_cmd_result;  /* +0x78 */
    uint32_t vrefint_cal;      /* +0x7C */
} cl_telemetry_t;

_Static_assert(offsetof(cl_telemetry_t, moe) == 0x54u, "telemetry layout matches S2-2");
_Static_assert(offsetof(cl_telemetry_t, vrefint_cal) == 0x7Cu, "telemetry layout matches S2-2");

volatile cl_telemetry_t g_cl;
volatile uint32_t g_cl_cmd;
volatile uint32_t g_cl_cmd_result;

/* Coherent raw ADC snapshot, same protocol as S2-2 g_s22_adc. */
typedef struct {
    uint32_t seq_begin;        /* +0x00 */
    uint32_t raw_iamp;         /* +0x04 */
    uint32_t raw_vout;         /* +0x08 */
    uint32_t raw_vin;          /* +0x0C */
    uint32_t seq_end;          /* +0x10 */
} cl_adc_snap_t;

/* Closed-loop diagnostics. */
typedef struct {
    uint32_t conv_status;      /* +0x00 last converter_step() status (conv_status_t)          */
    uint32_t conv_errors;      /* +0x04 ticks with status != CONV_OK (output forced off)       */
    uint32_t output_losses;    /* +0x08 enable refused or MOE lost while active                */
    uint32_t internal_stops;   /* +0x0C internal STOPs passed to the converter                 */
    uint32_t stale_discards;   /* +0x10 mailbox requests discarded (result 9)                  */
    uint32_t deferred_cmds;    /* +0x14 mailbox commands held one tick for an internal STOP    */
    uint32_t sw_off_isr;       /* +0x18 ISR ticks that turned a set MOE off                    */
    uint32_t sw_off_main;      /* +0x1C main-context MOE clears that found MOE set (B1, stall) */
} cl_dbg_t;

_Static_assert(sizeof(cl_adc_snap_t) == 20u, "snapshot layout is documented");
_Static_assert(offsetof(cl_dbg_t, sw_off_main) == 0x1Cu, "diagnostic layout is documented");

volatile cl_adc_snap_t g_cl_adc;
volatile cl_dbg_t g_cl_dbg;

#define CL_MAGIC             (0x5332434Cu)
#define RES_NOT_EXECUTED     (7u)
#define RES_UNKNOWN          (8u)
#define RES_STALE            (9u)

#define LED_PIN              (5u)          /* PA5, LD2 */
#define BTN_PIN              (13u)         /* PC13, B1 */
#define MARK_PIN             (5u)          /* PB5, D4 */
#define CYC_PER_MS           (P2_SYSCLK_HZ / 1000u)
#define DEBOUNCE_CYC         (20u * CYC_PER_MS)
#define STALL_CYC            (2u * CYC_PER_MS)    /* 20 missed control periods */
#define CMD_TIMEOUT_CYC      (10u * CYC_PER_MS)  /* main gives up waiting                        */
#define CMD_MAX_AGE_CYC      (5u * CYC_PER_MS)   /* ISR discards older requests (< main timeout)  */

/* ---- Control-ISR state (owned by the ISR after start-up) ------------------------------------ */
static cl_ctrl_t s_cl;
static meas_cal_t s_cal;
static float s_vrefp_v;
static uint32_t s_adc_seq;

/* Single-slot command mailbox main -> ISR (S2-2 protocol). Main: tag = 0, fields, tag = seq,
 * then seq. The ISR executes a request only if tag == seq and it is younger than
 * CMD_MAX_AGE_CYC; otherwise it acknowledges it with RES_STALE and executes nothing. */
static volatile uint32_t s_req_seq;
static volatile uint32_t s_ack_seq;
static volatile uint32_t s_req_tag;
static volatile uint32_t s_req_type;
static volatile float s_req_vref;
static volatile uint32_t s_req_t0;
static volatile uint32_t s_req_result;
static volatile bool s_isr_running;

#if defined(P2_CL_ISR_DIAG)
/* ---- ISR timing diagnostic (diagnostic target p2_s2_cl_diag_fw only) ------------------------
 * Not compiled into p2_s2_cl_fw. Defined after every other global, so the documented debugger
 * addresses do not move. The measured interval (t0 ... dt) is unchanged; only the entry state is
 * captured before t0, and the record is written after PB5 goes low. Words:
 *   +0x00 magic 0x434C4447 "CLDG"   +0x04 max_cycles   +0x08 max_tick (isr_count at the max)
 *   +0x0C entry_state  +0x10 exit_state  (conv_state_t: 0 OFF 1 SOFT_START 2 RUN 3 FAULT)
 *   +0x14 cmd_src (0 none, 1 mailbox, 2 internal STOP)
 *   +0x18 cmd_type (conv_cmd_type_t: 0 NONE 1 START 2 STOP 3 CLEAR 4 SET_VREF)
 *   +0x1C cmd_result (conv_cmd_result_t)   +0x20 pwm_action (cl_action_t: 0 OFF 1 ENABLE 2 UPDATE)
 *   +0x24 moe_after (TIM1 MOE at the end of the tick)   +0x28 fault_primary (fault_code_t)
 *   +0x2C fault_latched   +0x30 ccr (decision CCR1)   +0x34 max_records (new-max events)
 *   +0x38 max_off  +0x3C max_enable  +0x40 max_update   (maximum per PWM action)
 *   +0x44 last_cycles (most recent tick)
 *   +0x48 trans_count (ticks whose exit state differs from the entry state)
 *   +0x4C trans[4] ring, 3 words each, slot = (trans_count - 1) & 3 when written:
 *         { tick (isr_count), (entry_state << 8) | exit_state, cycles } */
typedef struct {
    uint32_t magic;
    uint32_t max_cycles;
    uint32_t max_tick;
    uint32_t entry_state;
    uint32_t exit_state;
    uint32_t cmd_src;
    uint32_t cmd_type;
    uint32_t cmd_result;
    uint32_t pwm_action;
    uint32_t moe_after;
    uint32_t fault_primary;
    uint32_t fault_latched;
    uint32_t ccr;
    uint32_t max_records;
    uint32_t max_by_action[3];
    uint32_t last_cycles;
    uint32_t trans_count;
    struct {
        uint32_t tick;
        uint32_t states;
        uint32_t cycles;
    } trans[4];
} cl_isr_diag_t;

_Static_assert(offsetof(cl_isr_diag_t, last_cycles) == 0x44u, "diag layout is documented");
_Static_assert(offsetof(cl_isr_diag_t, trans) == 0x4Cu, "diag layout is documented");
_Static_assert(sizeof(cl_isr_diag_t) == 0x7Cu, "diag layout is documented");

#define CL_DIAG_MAGIC (0x434C4447u)

static volatile uint32_t s_diag_entry_state;
volatile cl_isr_diag_t g_cl_isr_diag;

/* Defined after ADC1_2_IRQHandler(), so the ISR keeps its flash address. */
static void diag_record_(uint32_t dt, const cl_decision_t *d, const conv_output_t *out,
                         const conv_cmd_t *cmd);
#endif

/* Float telemetry handed from the control ISR to main, which formats the mV/mA words of g_cl
 * (vin_mv ... vset_mv) outside the ISR. The ISR writes these words before it increments
 * g_cl.isr_count; main accepts a copy only if isr_count did not change while it was copying,
 * so the six values always come from one tick. Defined after the diagnostic block, so no
 * debugger address moves. */
typedef struct {
    float vin_v;
    float vout_meas_v;
    float vout_load_v;
    float iout_a;
    float vref_v;
    float vset_v;
} cl_tel_float_t;

static volatile cl_tel_float_t s_tel_f;

/* ---- Safe halt and exception handlers ------------------------------------------------------- */
void s22_safe_halt(uint32_t reason)
{
    s22_pwm_emergency_off();
    TIM1->CCR1 = P2_CCR_OFF;
    g_cl.halt_reason = reason;
    __disable_irq();
    for (;;) {
    }
}

void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void ADC1_2_IRQHandler(void);
void NMI_Handler(void) { s22_safe_halt(S22_HALT_NMI); }
void HardFault_Handler(void) { s22_safe_halt(S22_HALT_HARDFAULT); }
void MemManage_Handler(void) { s22_safe_halt(S22_HALT_MEMMANAGE); }
void BusFault_Handler(void) { s22_safe_halt(S22_HALT_BUSFAULT); }
void UsageFault_Handler(void) { s22_safe_halt(S22_HALT_USAGEFAULT); }
/* All other vectors: generated s22_vectors.c aliases them to s22_safe_halt(UNEXPECTED_IRQ). */

/* ---- Helpers -------------------------------------------------------------------------------- */
static int32_t milli_(float x)
{
    if (!isfinite(x)) {
        return INT32_MIN;
    }
    if (x > 1.0e6f) {
        x = 1.0e6f;
    } else if (x < -1.0e6f) {
        x = -1.0e6f;
    }
    const float m = x * 1000.0f;
    return (int32_t)((m >= 0.0f) ? (m + 0.5f) : (m - 0.5f));
}

static void led_set_(bool on)
{
    GPIOA->BSRR = on ? (1u << LED_PIN) : (1u << (LED_PIN + 16u));
}

static bool btn_raw_(void)
{
    return (GPIOC->IDR & (1u << BTN_PIN)) != 0u;
}

static void io_init_(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;
    (void)RCC->AHB2ENR;
    led_set_(false);
    GPIOA->MODER = (GPIOA->MODER & ~(3u << (LED_PIN * 2u))) | (1u << (LED_PIN * 2u));
    GPIOC->MODER &= ~(3u << (BTN_PIN * 2u));
    GPIOB->BSRR = (1u << (MARK_PIN + 16u));
    GPIOB->OSPEEDR |= (3u << (MARK_PIN * 2u));
    GPIOB->MODER = (GPIOB->MODER & ~(3u << (MARK_PIN * 2u))) | (1u << (MARK_PIN * 2u));
}

/* Output off from the ISR; counts a software turn-off of a set MOE. */
static void isr_output_off_(void)
{
    if (s22_pwm_moe()) {
        g_cl_dbg.sw_off_isr = g_cl_dbg.sw_off_isr + 1u;
    }
    s22_pwm_output_off();
}

/* ---- Control ISR ---------------------------------------------------------------------------- */
void ADC1_2_IRQHandler(void)
{
#if defined(P2_CL_ISR_DIAG)
    s_diag_entry_state = (uint32_t)s_cl.conv.state;   /* before t0: outside the interval */
#endif
    const uint32_t t0 = s22_cycles();
    GPIOB->BSRR = (1u << MARK_PIN);
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;

    adc_raw_t raw;
    s22_analog_read_injected(&raw);

    /* Coherent snapshot: seq_end first, data, seq_begin last. */
    const uint32_t n_seq = s_adc_seq + 1u;
    s_adc_seq = n_seq;
    g_cl_adc.seq_end = n_seq;
    __DMB();
    g_cl_adc.raw_iamp = raw.iout;
    g_cl_adc.raw_vout = raw.vout;
    g_cl_adc.raw_vin = raw.vin;
    __DMB();
    g_cl_adc.seq_begin = n_seq;

    /* At most one command per tick; stale or torn requests are acknowledged, never executed. */
    const uint32_t seq = s_req_seq;
    const bool have_req = (seq != s_ack_seq);
    bool stale = false;
    conv_cmd_t cmd = { CONV_CMD_NONE, 0.0f };
    if (have_req) {
        cmd.type = (conv_cmd_type_t)s_req_type;
        cmd.vref_v = s_req_vref;
        if ((s_req_tag != seq) || !s22_cmd_fresh(t0 - s_req_t0, CMD_MAX_AGE_CYC)) {
            g_cl_dbg.stale_discards = g_cl_dbg.stale_discards + 1u;
            stale = true;
        }
    }
    const bool pass_cmd = have_req && !stale;

    /* M5: the hardware layer clears the break flag on a CLEAR that reaches the converter this
     * tick, only while COMP1 is low, before the fault module judges the sample. MOE stays 0. */
    if (pass_cmd && (cmd.type == CONV_CMD_CLEAR) && cl_ctrl_takes_cmd(&s_cl)) {
        (void)s22_pwm_try_clear_bif();
    }

    /* Three distinct inputs: measurement (with its status), live COMP1 level, TIM1 BIF. An
     * invalid sample is passed as it is: the converter's fault module latches FAULT_MEAS. */
    const adc_raw_t norm = {
        .vout = s22_normalize_counts(raw.vout, s_vrefp_v),
        .vin = s22_normalize_counts(raw.vin, s_vrefp_v),
        .iout = s22_normalize_counts(raw.iout, s_vrefp_v),
    };
    conv_input_t in;
    in.meas_status = meas_from_adc(&s_cal, &norm, &in.meas);
    in.hw_comp_active = s22_comp1_high();
    in.hw_break_latched = s22_pwm_bif();

    conv_output_t out;
    cl_decision_t d;
    const conv_status_t st = cl_ctrl_step(&s_cl, &in, pass_cmd ? &cmd : NULL, &out, &d);
    g_cl_dbg.conv_status = (uint32_t)st;
    if (st != CONV_OK) {
        g_cl_dbg.conv_errors = g_cl_dbg.conv_errors + 1u;
    }
    if (d.internal_stop) {
        g_cl_dbg.internal_stops = g_cl_dbg.internal_stops + 1u;
    }

    /* Apply through the S2-2 PWM driver. MOE is set only on the enable edge and only by the
     * driver (refused while BIF or COMP1 is active; fails closed on a read-back timeout). */
    bool moe = false;
    switch (d.action) {
    case CL_ACT_ENABLE:
        s22_pwm_set_ccr(d.ccr);           /* preload: first pulse after the next update */
        moe = s22_pwm_output_on();
        break;
    case CL_ACT_UPDATE:
        s22_pwm_set_ccr(d.ccr);
        moe = s22_pwm_moe();
        break;
    case CL_ACT_OFF:
    default:
        isr_output_off_();
        break;
    }
    const bool lost = cl_ctrl_output_result(&s_cl, &d, moe);
    if (lost) {
        isr_output_off_();
    }
    const bool on = (d.action != CL_ACT_OFF) && !lost;

    /* Command result. A command held back by an internal STOP stays pending for the next tick
     * (still fresh: one tick is 0.1 ms of the 5 ms limit). */
    if (have_req) {
        if (stale) {
            s_req_result = RES_STALE;
            __DMB();
            s_ack_seq = seq;
        } else if (d.mailbox_cmd_used) {
            s_req_result = (uint32_t)out.cmd_result;
            __DMB();
            s_ack_seq = seq;
        } else {
            g_cl_dbg.deferred_cmds = g_cl_dbg.deferred_cmds + 1u;
        }
    }
    g_cl_dbg.output_losses = s_cl.output_losses;

    g_cl.state = (uint32_t)out.state;
    g_cl.fault_latched = out.fault_latched;
    g_cl.fault_present = fault_present_mask(&s_cl.conv.fault);
    g_cl.fault_primary = (uint32_t)out.fault_primary;
    g_cl.clear_blockers = out.clear_blockers;
    g_cl.raw_iamp = raw.iout;
    g_cl.raw_vout = raw.vout;
    g_cl.raw_vin = raw.vin;
    s_tel_f.vin_v = in.meas.vin_v;               /* formatted to mV/mA by main (tel_format_) */
    s_tel_f.vout_meas_v = in.meas.vout_meas_v;
    s_tel_f.vout_load_v = in.meas.vout_load_v;
    s_tel_f.iout_a = in.meas.iout_a;
    s_tel_f.vref_v = out.vref_v;
    s_tel_f.vset_v = s_cl.conv.vset_v;
    g_cl.duty_x1e4 = on ? (uint32_t)(out.duty * 10000.0f + 0.5f) : 0u;
    g_cl.ccr1 = on ? d.ccr : P2_CCR_OFF;
    g_cl.comp1 = in.hw_comp_active ? 1u : 0u;
    g_cl.bif = s22_pwm_bif() ? 1u : 0u;
    g_cl.moe = s22_pwm_moe() ? 1u : 0u;
    g_cl.meas_status = (uint32_t)in.meas_status;
    g_cl.isr_count = g_cl.isr_count + 1u;

    const uint32_t dt = s22_cycles() - t0;
    if (dt > g_cl.isr_cycles_max) {
        g_cl.isr_cycles_max = dt;
    }
    GPIOB->BSRR = (1u << (MARK_PIN + 16u));
#if defined(P2_CL_ISR_DIAG)
    diag_record_(dt, &d, &out, &cmd);                 /* after the interval and PB5 low */
#endif
}

#if defined(P2_CL_ISR_DIAG)
/* Runs after the measured interval and after PB5 is low. */
__attribute__((noinline)) static void diag_record_(uint32_t dt, const cl_decision_t *d,
                                                   const conv_output_t *out,
                                                   const conv_cmd_t *cmd)
{
    g_cl_isr_diag.last_cycles = dt;
    const uint32_t a = ((uint32_t)d->action <= 2u) ? (uint32_t)d->action : 0u;
    if (dt > g_cl_isr_diag.max_by_action[a]) {
        g_cl_isr_diag.max_by_action[a] = dt;
    }
    if (dt > g_cl_isr_diag.max_cycles) {
        g_cl_isr_diag.max_cycles = dt;
        g_cl_isr_diag.max_tick = g_cl.isr_count;
        g_cl_isr_diag.entry_state = s_diag_entry_state;
        g_cl_isr_diag.exit_state = (uint32_t)out->state;
        g_cl_isr_diag.cmd_src = d->internal_stop ? 2u : (d->mailbox_cmd_used ? 1u : 0u);
        g_cl_isr_diag.cmd_type = d->internal_stop ? (uint32_t)CONV_CMD_STOP
                                 : (d->mailbox_cmd_used ? (uint32_t)cmd->type
                                                        : (uint32_t)CONV_CMD_NONE);
        g_cl_isr_diag.cmd_result = (uint32_t)out->cmd_result;
        g_cl_isr_diag.pwm_action = (uint32_t)d->action;
        g_cl_isr_diag.moe_after = g_cl.moe;
        g_cl_isr_diag.fault_primary = (uint32_t)out->fault_primary;
        g_cl_isr_diag.fault_latched = out->fault_latched;
        g_cl_isr_diag.ccr = d->ccr;
        g_cl_isr_diag.max_records = g_cl_isr_diag.max_records + 1u;
    }
    const uint32_t entry = s_diag_entry_state;
    if (entry != (uint32_t)out->state) {
        const uint32_t i = g_cl_isr_diag.trans_count & 3u;
        g_cl_isr_diag.trans[i].tick = g_cl.isr_count;
        g_cl_isr_diag.trans[i].states = (entry << 8) | (uint32_t)out->state;
        g_cl_isr_diag.trans[i].cycles = dt;
        g_cl_isr_diag.trans_count = g_cl_isr_diag.trans_count + 1u;
    }
}
#endif

/* ---- Main context --------------------------------------------------------------------------- */
/* mV/mA telemetry words from the ISR float hand-off (same milli_() conversion as before). */
static void tel_format_(void)
{
    const uint32_t n = g_cl.isr_count;
    const float vin = s_tel_f.vin_v;
    const float vout_meas = s_tel_f.vout_meas_v;
    const float vout_load = s_tel_f.vout_load_v;
    const float iout = s_tel_f.iout_a;
    const float vref = s_tel_f.vref_v;
    const float vset = s_tel_f.vset_v;
    if (g_cl.isr_count != n) {
        return;                                   /* a tick ran while copying: next loop */
    }
    g_cl.vin_mv = milli_(vin);
    g_cl.vout_meas_mv = milli_(vout_meas);
    g_cl.vout_load_mv = milli_(vout_load);
    g_cl.iout_ma = milli_(iout);
    g_cl.vref_mv = milli_(vref);
    g_cl.vset_mv = milli_(vset);
}

static uint32_t post_cmd_(conv_cmd_type_t type, float vref_v)
{
    if (!s_isr_running || (g_cl.isr_stall != 0u)) {
        return RES_NOT_EXECUTED;
    }
    const uint32_t seq = s_req_seq + 1u;
    s_req_tag = 0u;                       /* invalidate before touching the fields */
    __DMB();
    s_req_type = (uint32_t)type;
    s_req_vref = vref_v;
    s_req_t0 = s22_cycles();
    __DMB();
    s_req_tag = seq;
    __DMB();
    s_req_seq = seq;
    const uint32_t t0 = s22_cycles();
    while (s_ack_seq != seq) {
        if ((s22_cycles() - t0) > CMD_TIMEOUT_CYC) {
            return RES_NOT_EXECUTED;
        }
    }
    __DMB();
    return s_req_result;
}

static uint32_t mailbox_cmd_(uint32_t code)
{
    switch (code) {
    case 1u: return post_cmd_(CONV_CMD_STOP, 0.0f);
    case 2u: return post_cmd_(CONV_CMD_START, 0.0f);
    case 3u: return post_cmd_(CONV_CMD_CLEAR, 0.0f);
    case 4u: return post_cmd_(CONV_CMD_SET_VREF, 2.0f);
    case 5u: return post_cmd_(CONV_CMD_SET_VREF, 5.0f);
    case 6u: return post_cmd_(CONV_CMD_SET_VREF, 8.0f);
    default: return RES_UNKNOWN;
    }
}

static uint32_t init_(void)
{
    s22_analog_info_t ai;
    uint32_t err = s22_analog_init(&ai);
    g_cl.vrefint_cal = ai.vrefint_cal;
    g_cl.vrefp_mv = (uint32_t)milli_(ai.vrefp_v);
    g_cl.dac_code = ai.dac_code;
    s_vrefp_v = ai.vrefp_v;
    if (err != 0u) {
        return err;
    }

    /* Current zero offset at PWM off, on the Stage 1 3.3 V count scale (S2-2 rule, 0.1 A max). */
    (void)meas_cal_init(&s_cal);
    const float avg = ai.iamp_avg_counts * (s_vrefp_v / P2_HW_ADC_VREF_V);
    if (!(avg >= 0.0f) || (avg > (float)P2_HW_ADC_FULL_SCALE_COUNTS) ||
        (meas_cal_set_offset_from_adc(&s_cal, (uint16_t)(avg + 0.5f)) != MEAS_OK)) {
        err |= S22_INIT_ERR_OFFSET;
    }
    g_cl.offset_ua = milli_(s_cal.current_offset_a * 1000.0f);

    /* The converter is initialized here, before the control ISR is enabled. */
    if (cl_ctrl_init(&s_cl) != CONV_OK) {
        err |= S22_INIT_ERR_CTRL;
    }
    return err;
}

int main(void)
{
    g_cl.magic = CL_MAGIC;
#if defined(P2_CL_ISR_DIAG)
    g_cl_isr_diag.magic = CL_DIAG_MAGIC;
#endif
    io_init_();
    if (!clock_init_hsi16_170mhz()) {
        /* As S2-1/S2-2: PWM never configured, PA8 stays analog. LD2 fast blink (untimed). */
        for (;;) {
            led_set_(true);
            for (volatile uint32_t n = 0u; n < 200000u; ++n) {
            }
            led_set_(false);
            for (volatile uint32_t n = 0u; n < 200000u; ++n) {
            }
        }
    }
    s22_time_init();

    const uint32_t err = init_();
    g_cl.init_err = err;
    if (err == 0u) {
        s22_pwm_init();
        (void)s22_pwm_try_clear_bif();   /* power-up only; stays set if COMP1 is high */
        s_isr_running = true;
        s22_analog_start_injected();
    }

    const bool btn_idle = btn_raw_();
    bool btn_down = false;
    uint32_t t_btn = s22_cycles();
    uint32_t last_isr = g_cl.isr_count;
    uint32_t t_isr = s22_cycles();

    for (;;) {
        const uint32_t now = s22_cycles();

        /* Debugger mailbox. */
        const uint32_t code = g_cl_cmd;
        if (code != 0u) {
            const uint32_t res = (err == 0u) ? mailbox_cmd_(code) : RES_NOT_EXECUTED;
            g_cl.last_cmd = code;
            g_cl.last_cmd_result = res;
            g_cl_cmd_result = res;
            g_cl_cmd = 0u;
        }

        tel_format_();

        /* B1: any debounced press -> MOE off immediately, then STOP. */
        const bool pressed = (btn_raw_() != btn_idle);
        if (pressed != btn_down) {
            if ((now - t_btn) >= DEBOUNCE_CYC) {
                btn_down = pressed;
                t_btn = now;
                if (pressed) {
                    if (s22_pwm_moe()) {
                        g_cl_dbg.sw_off_main = g_cl_dbg.sw_off_main + 1u;
                    }
                    s22_pwm_emergency_off();
                    (void)post_cmd_(CONV_CMD_STOP, 0.0f);
                }
            }
        } else {
            t_btn = now;
        }

        /* Control-ISR liveness: if it stops, MOE is forced off from here. */
        if (s_isr_running) {
            const uint32_t c = g_cl.isr_count;
            if (c != last_isr) {
                last_isr = c;
                t_isr = now;
            } else if ((now - t_isr) > STALL_CYC) {
                if (s22_pwm_moe() && (g_cl.isr_stall == 0u)) {
                    g_cl_dbg.sw_off_main = g_cl_dbg.sw_off_main + 1u;
                }
                s22_pwm_emergency_off();
                g_cl.isr_stall = 1u;
            }
        }

        /* LD2. */
        const bool bad = (err != 0u) || (g_cl.isr_stall != 0u);
        if (bad) {
            led_set_(((now / (CYC_PER_MS * 125u)) & 1u) != 0u);    /* 4 Hz */
        } else if (s22_pwm_moe()) {
            led_set_(true);
        } else if (g_cl.state == (uint32_t)CONV_STATE_FAULT) {
            led_set_(((now / (CYC_PER_MS * 500u)) & 1u) != 0u);    /* 1 Hz */
        } else {
            led_set_(false);
        }
    }
}
