/*
 * main_s22.c - S2-2 firmware: safety-capable open-loop driver for Buck Rev B integration.
 *
 * Start-up (PWM stays unconfigured until step 6; PA8 analog, held low by R4 on the Buck PCB):
 *   1. HSI16 -> 170 MHz (S2-1 clock.c, unchanged)
 *   2. LD2, B1, PB5 marker, cycle counter
 *   3. Analog front end: ADC1 + calibration, VREF+ from VREFINT, DAC3 (1.5 A threshold at the
 *      measured VREF+), OPAMP3 PGA x16, COMP1
 *   4. Current zero offset (PWM never enabled so far) -> Stage 1 meas_cal
 *   5. Open-loop supervisor init (Stage 1 fault + ramp)
 *   6. TIM1 with COMP1 break armed, MOE = 0; PA8 -> TIM1 (driven low)
 *   7. ADC injected acquisition on TIM1 TRGO2 -> 10 kHz control ISR
 *   Any error in 3-5: steps 6-7 are skipped, LD2 fast blink, PWM can never be enabled.
 *
 * Control ISR (ADC1 JEOS, 10 kHz, priority 0): normalize counts to the 3.3 V scale (VREF+ is
 * 3.25 V on the Nucleo), Stage 1 meas_from_adc(), hardware inputs (COMP1 level, TIM1 BIF), one
 * command, ol_ctrl_step(), apply duty / MOE. PB5 is high for the duration of the ISR.
 *
 * Operator interface:
 *   Debugger mailbox g_s22_cmd (write while running, e.g. OpenOCD mww):
 *     1 STOP   2 START   3 CLEAR   4 SET 2 V   5 SET 5 V   6 SET 8 V   7 BENCH D50 (test mode)
 *   Result in g_s22_cmd_result: conv_cmd_result_t (1 accepted, 2 wrong state, 3 bad/unset
 *     setpoint, 4 VIN outside 10.5..13.5 V / BENCH D50: VIN >= 1 V, 5 fault latched/present,
 *     6 CLEAR blocked), 7 not executed (control ISR not running), 8 unknown command,
 *     9 discarded as stale (request older than 5 ms when the ISR saw it). g_s22_cmd returns to 0.
 *
 * BENCH D50 test mode (bare Nucleo only, never with the Buck PCB): fixed CCR1 = 850 (D = 0.50)
 *   with MOE set once on entry. While it is active the control ISR keeps sampling, evaluating
 *   faults and publishing telemetry, but performs NO TIM1 write: the software fault shutdown
 *   (ol_ctrl FAULT -> s22_pwm_output_off) is bypassed, so a PA8 shutdown with unchanged
 *   g_s22_dbg.sw_off_isr / sw_off_main counts is attributable to the hardware break (COMP1 ->
 *   TIM1 break -> MOE = 0). Exits (software turns PWM off, counted): STOP, accepted CLEAR,
 *   VIN >= 1 V interlock. Kept active in the test mode: B1, ISR-stall supervision, exception
 *   safe halt, LOCKUP -> break. START and SET are refused (2) while the test mode is active.
 *   B1 (any press): immediate MOE clear in main context, then STOP. B1 never starts anything.
 *   LD2: on = MOE set (PWM enabled); 1 Hz = FAULT; off = OFF; 4 Hz = init error or ISR stall.
 *        After a safe halt (fault/unexpected exception) LD2 freezes; g_s22.halt_reason != 0.
 *   Telemetry: g_s22 (s22_telemetry_t, word offsets fixed below).
 *
 * BUCK POWER STAGE: S2-2 is authorized for standalone Nucleo verification only.
 */
#include <math.h>    /* isfinite() macro only */
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#include "board.h"
#include "clock.h"
#include "config.h"
#include "meas.h"
#include "ol_ctrl.h"
#include "s22_config.h"
#include "s22_hw.h"
#include "s22_logic.h"
#include "stm32g4xx.h"

/* ---- Debugger-visible data ------------------------------------------------------------------ */
typedef struct {
    uint32_t magic;            /* +0x00  0x53323232 "S222" */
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
    int32_t  vref_mv;          /* +0x3C  ramp reference */
    int32_t  vset_mv;          /* +0x40  stored setpoint */
    uint32_t duty_x1e4;        /* +0x44  Q1 duty in 0.01 % */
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
} s22_telemetry_t;

_Static_assert(offsetof(s22_telemetry_t, moe) == 0x54u, "telemetry layout is documented");
_Static_assert(offsetof(s22_telemetry_t, vrefint_cal) == 0x7Cu, "telemetry layout is documented");

volatile s22_telemetry_t g_s22;
volatile uint32_t g_s22_cmd;
volatile uint32_t g_s22_cmd_result;

/* Coherent raw ADC snapshot (one injected sequence). Writer (ISR): seq_end, data, seq_begin.
 * Reader (debugger, ascending addresses): the five words are one sequence iff seq_begin ==
 * seq_end; otherwise read again. seq_begin = number of completed injected sequences. */
typedef struct {
    uint32_t seq_begin;        /* +0x00 */
    uint32_t raw_iamp;         /* +0x04 JDR1, PB1 (OPAMP3 output), counts at the measured VREF+ */
    uint32_t raw_vout;         /* +0x08 JDR2, PA0 */
    uint32_t raw_vin;          /* +0x0C JDR3, PA1 */
    uint32_t seq_end;          /* +0x10 */
} s22_adc_snap_t;

/* Bench diagnostics (test mode and software-shutdown attribution). */
typedef struct {
    uint32_t test_mode;        /* +0x00 1 = BENCH D50 active                                     */
    uint32_t test_refuse;      /* +0x04 S22_TEST_REF_* bits of the last refused entry            */
    uint32_t test_exit;        /* +0x08 last exit: 1 STOP, 2 CLEAR, 3 VIN interlock              */
    uint32_t sw_off_isr;       /* +0x0C ISR software writes that turned a set MOE off            */
    uint32_t sw_off_main;      /* +0x10 main-context MOE clears that found MOE set (B1, stall)   */
    uint32_t sw_off_src;       /* +0x14 source of the last counted software off (S22_OFF_*)      */
    uint32_t stale_discards;   /* +0x18 mailbox requests discarded as stale or torn              */
    uint32_t test_entries;     /* +0x1C accepted BENCH D50 entries                               */
} s22_dbg_t;

_Static_assert(sizeof(s22_adc_snap_t) == 20u, "snapshot layout is documented");
_Static_assert(offsetof(s22_dbg_t, test_entries) == 0x1Cu, "diagnostic layout is documented");

volatile s22_adc_snap_t g_s22_adc;
volatile s22_dbg_t g_s22_dbg;

#define S22_MAGIC            (0x53323232u)
#define RES_NOT_EXECUTED     (7u)
#define RES_UNKNOWN          (8u)
#define RES_STALE            (9u)

/* Mailbox request types: conv_cmd_type_t values, plus the bench test mode. */
#define S22_REQ_TEST_D50     (0x100u)

/* Software-off sources (g_s22_dbg.sw_off_src). */
#define S22_OFF_ISR_STATE    (1u)          /* ISR: supervisor not active (OFF / FAULT)        */
#define S22_OFF_TEST_STOP    (2u)          /* ISR: test mode left by STOP                     */
#define S22_OFF_TEST_CLEAR   (3u)          /* ISR: test mode left by an accepted CLEAR        */
#define S22_OFF_TEST_VIN     (4u)          /* ISR: test mode left by the VIN interlock        */
#define S22_OFF_MAIN_B1      (5u)          /* main: B1 press                                  */
#define S22_OFF_MAIN_STALL   (6u)          /* main: control ISR stalled                       */

#define LED_PIN              (5u)          /* PA5, LD2 */
#define BTN_PIN              (13u)         /* PC13, B1 */
#define MARK_PIN             (5u)          /* PB5, D4 */
#define CYC_PER_MS           (P2_SYSCLK_HZ / 1000u)
#define DEBOUNCE_CYC         (20u * CYC_PER_MS)
#define STALL_CYC            (2u * CYC_PER_MS)    /* 20 missed control periods */
#define CMD_TIMEOUT_CYC      (10u * CYC_PER_MS)  /* main gives up waiting                        */
#define CMD_MAX_AGE_CYC      (5u * CYC_PER_MS)   /* ISR discards older requests (< main timeout)  */

/* ---- Control-ISR state (owned by the ISR after start-up) ------------------------------------ */
static ol_ctrl_t s_ctl;
static meas_cal_t s_cal;
static float s_vrefp_v;
static bool s_prev_enable;
static bool s_test;                       /* BENCH D50 test mode active (ISR-owned)          */
static uint32_t s_adc_seq;

/* Single-slot command mailbox main -> ISR. Main: tag = 0, fields, tag = seq, then seq. The ISR
 * (which main cannot preempt) executes a request only if tag == seq and it is younger than
 * CMD_MAX_AGE_CYC; otherwise it acknowledges it with RES_STALE, so a request that main gave up
 * on (timeout) can never be executed later. */
static volatile uint32_t s_req_seq;
static volatile uint32_t s_ack_seq;
static volatile uint32_t s_req_tag;
static volatile uint32_t s_req_type;
static volatile float s_req_vref;
static volatile uint32_t s_req_t0;
static volatile uint32_t s_req_result;
static volatile bool s_isr_running;

/* ---- Safe halt and exception handlers ------------------------------------------------------- */
void s22_safe_halt(uint32_t reason)
{
    s22_pwm_emergency_off();
    TIM1->CCR1 = P2_CCR_OFF;
    g_s22.halt_reason = reason;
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

/* ---- Control ISR ---------------------------------------------------------------------------- */
void ADC1_2_IRQHandler(void)
{
    const uint32_t t0 = s22_cycles();
    GPIOB->BSRR = (1u << MARK_PIN);
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;

    adc_raw_t raw;
    s22_analog_read_injected(&raw);

    /* Coherent snapshot: seq_end first, data, seq_begin last (see s22_adc_snap_t). */
    const uint32_t n_seq = s_adc_seq + 1u;
    s_adc_seq = n_seq;
    g_s22_adc.seq_end = n_seq;
    __DMB();
    g_s22_adc.raw_iamp = raw.iout;
    g_s22_adc.raw_vout = raw.vout;
    g_s22_adc.raw_vin = raw.vin;
    __DMB();
    g_s22_adc.seq_begin = n_seq;

    /* At most one command per tick; stale or torn requests are acknowledged, never executed. */
    const uint32_t seq = s_req_seq;
    const bool have_req = (seq != s_ack_seq);
    uint32_t req_type = 0u;
    float req_vref = 0.0f;
    uint32_t result = (uint32_t)CONV_CMD_NO_COMMAND;
    if (have_req) {
        req_type = s_req_type;
        req_vref = s_req_vref;
        if ((s_req_tag != seq) || !s22_cmd_fresh(t0 - s_req_t0, CMD_MAX_AGE_CYC)) {
            g_s22_dbg.stale_discards = g_s22_dbg.stale_discards + 1u;
            result = RES_STALE;
            req_type = 0u;           /* nothing is executed */
        }
    }
    const bool test_req = (req_type == S22_REQ_TEST_D50);
    conv_cmd_t cmd = { CONV_CMD_NONE, 0.0f };
    bool pass_cmd = false;
    if ((req_type != 0u) && !test_req) {
        cmd.type = (conv_cmd_type_t)req_type;
        cmd.vref_v = req_vref;
        pass_cmd = true;
        if (s_test && ((cmd.type == CONV_CMD_START) || (cmd.type == CONV_CMD_SET_VREF))) {
            pass_cmd = false;        /* refused while the bench test mode owns the output */
            result = (uint32_t)CONV_CMD_REJ_STATE;
        }
    }

    /* M5: the hardware layer clears the break flag on CLEAR, only while COMP1 is low, before the
     * fault module judges the sample. MOE stays 0 (AOE = 0). */
    if (pass_cmd && (cmd.type == CONV_CMD_CLEAR)) {
        (void)s22_pwm_try_clear_bif();
    }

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
    (void)ol_ctrl_step(&s_ctl, &in, pass_cmd ? &cmd : NULL, &out);
    if (pass_cmd) {
        result = (uint32_t)out.cmd_result;
    }

    uint32_t ccr = P2_CCR_OFF;
    if (s_test) {
        /* BENCH D50: no TIM1 write here unless one of the exit conditions below is met. The
         * software fault response (out.pwm_enable == false in FAULT) is deliberately ignored. */
        uint32_t exit_src = 0u;
        if (test_req) {
            result = (uint32_t)CONV_CMD_REJ_STATE;  /* already active: STOP first */
        }
        if (pass_cmd && (cmd.type == CONV_CMD_STOP)) {
            exit_src = S22_OFF_TEST_STOP;
            result = (uint32_t)CONV_CMD_ACCEPTED;   /* STOP always ends the test mode */
        } else if (pass_cmd && (cmd.type == CONV_CMD_CLEAR) &&
                   (out.cmd_result == CONV_CMD_ACCEPTED)) {
            exit_src = S22_OFF_TEST_CLEAR;
        } else if (s22_vin_present(raw.vin, s_vrefp_v)) {
            exit_src = S22_OFF_TEST_VIN;
        } else {
            /* stay in the test mode */
        }
        if (exit_src != 0u) {
            s_test = false;
            g_s22_dbg.test_mode = 0u;
            g_s22_dbg.test_exit = exit_src - 1u;   /* 1 STOP, 2 CLEAR, 3 VIN */
            if (s22_pwm_moe()) {
                g_s22_dbg.sw_off_isr = g_s22_dbg.sw_off_isr + 1u;
                g_s22_dbg.sw_off_src = exit_src;
            }
            s22_pwm_output_off();
        } else {
            ccr = S22_TEST_CCR_D50;
        }
        s_prev_enable = false;
    } else if (test_req) {
        const s22_test_in_t ti = {
            .state = (uint32_t)out.state,
            .fault_latched = out.fault_latched,
            .fault_present = fault_present_mask(&s_ctl.fault),
            .meas_ok = (in.meas_status == MEAS_OK),
            .iout_a = in.meas.iout_a,
            .comp1_high = in.hw_comp_active,
            .bif = in.hw_break_latched,
            .raw_vin = raw.vin,
            .vrefp_v = s_vrefp_v,
        };
        uint32_t refuse = s22_test_entry_check(&ti);
        if (refuse == 0u) {
            s22_pwm_set_ccr(S22_TEST_CCR_D50);   /* preload: first pulse after the next update */
            if (s22_pwm_output_on()) {
                s_test = true;
                ccr = S22_TEST_CCR_D50;
                g_s22_dbg.test_mode = 1u;
                g_s22_dbg.test_entries = g_s22_dbg.test_entries + 1u;
                result = (uint32_t)CONV_CMD_ACCEPTED;
            } else {
                refuse = S22_TEST_REF_MOE;
                s22_pwm_output_off();
            }
        } else {
            s22_pwm_output_off();
        }
        if (refuse != 0u) {
            g_s22_dbg.test_refuse = refuse;
            if ((refuse & S22_TEST_REF_STATE) != 0u) {
                result = (uint32_t)CONV_CMD_REJ_STATE;
            } else if ((refuse & S22_TEST_REF_VIN) != 0u) {
                result = (uint32_t)CONV_CMD_REJ_VIN;
            } else {
                result = (uint32_t)CONV_CMD_REJ_FAULT;
            }
        }
        s_prev_enable = false;
    } else if (out.pwm_enable) {
        ccr = s22_duty_to_ccr(out.duty);
        s22_pwm_set_ccr(ccr);
        if (!s_prev_enable) {
            /* OFF -> SOFT_START edge only. The active CCR1 is still OFF until the next update,
             * so the first pulse uses the duty written above. Refused while BIF/COMP1 active. */
            (void)s22_pwm_output_on();
        }
        s_prev_enable = true;
    } else {
        if (s22_pwm_moe()) {
            g_s22_dbg.sw_off_isr = g_s22_dbg.sw_off_isr + 1u;
            g_s22_dbg.sw_off_src = S22_OFF_ISR_STATE;
        }
        s22_pwm_output_off();
        s_prev_enable = false;
    }

    if (have_req) {
        s_req_result = result;
        __DMB();
        s_ack_seq = seq;
    }

    g_s22.state = (uint32_t)out.state;
    g_s22.fault_latched = out.fault_latched;
    g_s22.fault_present = fault_present_mask(&s_ctl.fault);
    g_s22.fault_primary = (uint32_t)out.fault_primary;
    g_s22.clear_blockers = out.clear_blockers;
    g_s22.raw_iamp = raw.iout;
    g_s22.raw_vout = raw.vout;
    g_s22.raw_vin = raw.vin;
    g_s22.vin_mv = milli_(in.meas.vin_v);
    g_s22.vout_meas_mv = milli_(in.meas.vout_meas_v);
    g_s22.vout_load_mv = milli_(in.meas.vout_load_v);
    g_s22.iout_ma = milli_(in.meas.iout_a);
    g_s22.vref_mv = milli_(out.vref_v);
    g_s22.vset_mv = milli_(s_ctl.vset_v);
    g_s22.duty_x1e4 = s_test ? 5000u : (uint32_t)(out.duty * 10000.0f + 0.5f);
    g_s22.ccr1 = ccr;
    g_s22.comp1 = in.hw_comp_active ? 1u : 0u;
    g_s22.bif = s22_pwm_bif() ? 1u : 0u;
    g_s22.moe = s22_pwm_moe() ? 1u : 0u;
    g_s22.meas_status = (uint32_t)in.meas_status;
    g_s22.isr_count = g_s22.isr_count + 1u;

    const uint32_t dt = s22_cycles() - t0;
    if (dt > g_s22.isr_cycles_max) {
        g_s22.isr_cycles_max = dt;
    }
    GPIOB->BSRR = (1u << (MARK_PIN + 16u));
}

/* ---- Main context --------------------------------------------------------------------------- */
static uint32_t post_cmd_(uint32_t type, float vref_v)
{
    if (!s_isr_running || (g_s22.isr_stall != 0u)) {
        return RES_NOT_EXECUTED;
    }
    const uint32_t seq = s_req_seq + 1u;
    s_req_tag = 0u;                       /* invalidate before touching the fields */
    __DMB();
    s_req_type = type;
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
    case 7u: return post_cmd_(S22_REQ_TEST_D50, 0.0f);
    default: return RES_UNKNOWN;
    }
}

static uint32_t init_(void)
{
    s22_analog_info_t ai;
    uint32_t err = s22_analog_init(&ai);
    g_s22.vrefint_cal = ai.vrefint_cal;
    g_s22.vrefp_mv = (uint32_t)milli_(ai.vrefp_v);
    g_s22.dac_code = ai.dac_code;
    s_vrefp_v = ai.vrefp_v;
    if (err != 0u) {
        return err;
    }

    /* Current zero offset at PWM off, on the Stage 1 3.3 V count scale. */
    (void)meas_cal_init(&s_cal);
    const float avg = ai.iamp_avg_counts * (s_vrefp_v / P2_HW_ADC_VREF_V);
    if (!(avg >= 0.0f) || (avg > (float)P2_HW_ADC_FULL_SCALE_COUNTS) ||
        (meas_cal_set_offset_from_adc(&s_cal, (uint16_t)(avg + 0.5f)) != MEAS_OK)) {
        err |= S22_INIT_ERR_OFFSET;
    }
    g_s22.offset_ua = milli_(s_cal.current_offset_a * 1000.0f);

    if (ol_ctrl_init(&s_ctl) != CONV_OK) {
        err |= S22_INIT_ERR_CTRL;
    }
    return err;
}

int main(void)
{
    g_s22.magic = S22_MAGIC;
    io_init_();
    if (!clock_init_hsi16_170mhz()) {
        /* As S2-1: PWM never configured, PA8 stays analog. LD2 fast blink (untimed). */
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
    g_s22.init_err = err;
    if (err == 0u) {
        s22_pwm_init();
        (void)s22_pwm_try_clear_bif();   /* power-up only; stays set if COMP1 is high */
        s_isr_running = true;
        s22_analog_start_injected();
    }

    const bool btn_idle = btn_raw_();
    bool btn_down = false;
    uint32_t t_btn = s22_cycles();
    uint32_t last_isr = g_s22.isr_count;
    uint32_t t_isr = s22_cycles();

    for (;;) {
        const uint32_t now = s22_cycles();

        /* Debugger mailbox. */
        const uint32_t code = g_s22_cmd;
        if (code != 0u) {
            const uint32_t res = (err == 0u) ? mailbox_cmd_(code) : RES_NOT_EXECUTED;
            g_s22.last_cmd = code;
            g_s22.last_cmd_result = res;
            g_s22_cmd_result = res;
            g_s22_cmd = 0u;
        }

        /* B1: any debounced press -> MOE off immediately, then STOP. */
        const bool pressed = (btn_raw_() != btn_idle);
        if (pressed != btn_down) {
            if ((now - t_btn) >= DEBOUNCE_CYC) {
                btn_down = pressed;
                t_btn = now;
                if (pressed) {
                    if (s22_pwm_moe()) {
                        g_s22_dbg.sw_off_main = g_s22_dbg.sw_off_main + 1u;
                        g_s22_dbg.sw_off_src = S22_OFF_MAIN_B1;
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
            const uint32_t c = g_s22.isr_count;
            if (c != last_isr) {
                last_isr = c;
                t_isr = now;
            } else if ((now - t_isr) > STALL_CYC) {
                if (s22_pwm_moe() && (g_s22.isr_stall == 0u)) {
                    g_s22_dbg.sw_off_main = g_s22_dbg.sw_off_main + 1u;
                    g_s22_dbg.sw_off_src = S22_OFF_MAIN_STALL;
                }
                s22_pwm_emergency_off();
                g_s22.isr_stall = 1u;
            }
        }

        /* LD2. */
        const bool bad = (err != 0u) || (g_s22.isr_stall != 0u);
        if (bad) {
            led_set_(((now / (CYC_PER_MS * 125u)) & 1u) != 0u);    /* 4 Hz */
        } else if (s22_pwm_moe()) {
            led_set_(true);
        } else if (g_s22.state == (uint32_t)CONV_STATE_FAULT) {
            led_set_(((now / (CYC_PER_MS * 500u)) & 1u) != 0u);    /* 1 Hz */
        } else {
            led_set_(false);
        }
    }
}
