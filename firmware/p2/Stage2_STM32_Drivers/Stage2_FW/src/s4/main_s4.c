/*
 * main_s4.c - Stage 4 integrated firmware (p2_s4_integration_fw, p2_s4_bench_fw): hardware glue,
 *             10 kHz control ISR, debugger mailbox, B1, ISR-stall supervision, IWDG.
 *
 * One source for both images; the profile (s4_profile.h) is set per CMake target. Control logic
 * is in s4_ctrl.c (host-tested); everything here is hardware access and scheduling.
 *
 * Reused unchanged: S2-1 clock.c (HSI16 -> 170 MHz) and board.h; S2-2 r3 drivers s22_analog.c
 * (ADC1 injected on TIM1 TRGO2, VREF+ from VREFINT, DAC3, OPAMP3 x16, COMP1), s22_pwm.c (TIM1
 * with COMP1 -> break, AOE = 0, OSSI = 1, MOE read-back), s22_time.c, s22_logic.c; S2-CL cl_ctrl.c;
 * the frozen Stage 1 modules; the generated safe vector table (s22_vectors.c).
 * Taken over from S2-CL r2 (main_cl.c): the ISR structure and timing boundaries (first and last
 * ISR actions are the two s22_cycles() reads), the ISR -> main telemetry hand-off (mV/mA
 * formatting outside the ISR), the main -> ISR request slot (tag / 5 ms age rule), B1, stall
 * supervision, LD2.
 * New in Stage 4: modes and the single PWM decision (s4_ctrl), the sequenced debugger mailbox and
 * the stop word with precedence, the coherent status block, ADC_MONITOR statistics, early PA8
 * drive-low (s4_system.c), IWDG.
 *
 * Start-up (PWM stays unconfigured until step 7; PA8 is a GPIO output driven low from SystemInit):
 *   1. SystemInit: PA8 output low (s4_system.c)   2. reset cause, identity   3. HSI16 -> 170 MHz
 *   4. LD2, B1, PB5, cycle counter   5. analog front end, VREF+, DAC3, OPAMP3, COMP1
 *   6. current zero offset -> Stage 1 meas_cal; s4_ctrl_init (build profile validated)
 *   7. IWDG; TIM1 with COMP1 break armed, MOE = 0; ADC injected sequence -> control ISR
 *   Any error in 5-7: TIM1 and the ISR are never started; PA8 stays driven low; LD2 4 Hz.
 *   Every boot (power-on, NRST, IWDG, software reset) starts in OFF: nothing resumes.
 *
 * LD2: on = MOE set; 1 Hz = FAULT; off = OFF / idle; 4 Hz = init error or ISR stall.
 */
#include <math.h>    /* isfinite() macro only */
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#include "board.h"
#include "clock.h"
#include "config.h"
#include "meas.h"
#include "s22_config.h"
#include "s22_hw.h"
#include "s22_logic.h"
#include "s4_config.h"
#include "s4_ctrl.h"
#include "s4_iface.h"
#include "s4_profile.h"
#include "stm32g4xx.h"

/* ---- Debugger-visible data (fixed addresses: link order, checked after every link) ---------- */
volatile s4_status_t g_s4_status;
volatile s4_mbox_t g_s4_cmd;
volatile s4_adc_t g_s4_adc;
volatile s4_debug_t g_s4_debug;

#define S4_XSTR_(x) #x
#define S4_STR_(x)  S4_XSTR_(x)
/* Image identification string (arm-none-eabi-strings / the .rodata of the ELF and BIN). */
__attribute__((used)) const char g_s4_build_id[] =
    "P2-S4 r1 profile=" P2_S4_PROFILE_NAME " OL=" S4_STR_(P2_S4_ENABLE_OL)
    " CL=" S4_STR_(P2_S4_ENABLE_CL) " 8V=" S4_STR_(P2_S4_ENABLE_8V)
    " BENCH_PWM=" S4_STR_(P2_S4_ENABLE_BENCH_PWM) " OL_DUTY_MAX_X1E4=" S4_STR_(P2_S4_OL_DUTY_MAX_X1E4);

#define LED_PIN              (5u)          /* PA5, LD2 */
#define BTN_PIN              (13u)         /* PC13, B1 */
#define MARK_PIN             (5u)          /* PB5, D4 */
#define CYC_PER_MS           (P2_SYSCLK_HZ / 1000u)
#define DEBOUNCE_CYC         (20u * CYC_PER_MS)
#define STALL_CYC            (2u * CYC_PER_MS)   /* 20 missed control periods                    */
#define CMD_TIMEOUT_CYC      (10u * CYC_PER_MS)  /* main gives up waiting for the ISR            */
#define CMD_MAX_AGE_CYC      (5u * CYC_PER_MS)   /* ISR discards older requests (< main timeout) */
#define WDG_SETUP_CYC        (10u * CYC_PER_MS)

/* IWDG: LSI ~32 kHz / 8 = 4 kHz, reload 200 -> ~50 ms (47 .. 54 ms over the LSI range). Refreshed
 * by the main loop only (longest blocking wait: 10 ms command timeout). Frozen while the core is
 * halted by the debugger (DBG_IWDG_STOP). */
#define WDG_KEY_START        (0xCCCCu)
#define WDG_KEY_ACCESS       (0x5555u)
#define WDG_KEY_REFRESH      (0xAAAAu)
#define WDG_PR_DIV8          (1u)
#define WDG_RELOAD           (200u)

static const s4_config_t k_cfg = S4_BUILD_CONFIG_INIT;

/* ---- Control-ISR state (owned by the ISR after start-up) ------------------------------------ */
static s4_ctrl_t s_s4;
static meas_cal_t s_cal;
static float s_vrefp_v;
static uint32_t s_adc_seq;
static s4_mon_t s_mon;
static bool s_mon_active;
static uint32_t s_mon_seq;

/* ISR -> main: one tick (s_tel written by the ISR, then s_tel_count; main copies if unchanged). */
static s4_tel_t s_tel;
static volatile uint32_t s_tel_count;
static volatile uint32_t s_isr_cycles_max;
static volatile uint32_t s_isr_cycles_last;

/* Main -> ISR request slot (S2-2 protocol): main writes tag = 0, fields, tag = seq, then seq. The
 * ISR executes a request only if tag == seq and it is younger than CMD_MAX_AGE_CYC; otherwise it
 * acknowledges it with S4_RES_STALE and executes nothing. */
static volatile uint32_t s_req_seq;
static volatile uint32_t s_ack_seq;
static volatile uint32_t s_req_tag;
static volatile uint32_t s_req_type;
static volatile uint32_t s_req_arg;
static volatile uint32_t s_req_t0;
static volatile uint32_t s_req_result;
static volatile uint32_t s_req_detail;
/* Main -> ISR stop channel: executed by the ISR before any request (precedence). */
static volatile uint32_t s_stop_seq;
static volatile uint32_t s_stop_ack;
static volatile bool s_isr_running;
static bool s_wdg_on;

/* Main-loop copy of the status block (published to g_s4_status under the seqlock). */
static s4_status_t s_st;
static uint32_t s_pub_seq;

/* ---- Safe halt and exception handlers ------------------------------------------------------- */
void s22_safe_halt(uint32_t reason)
{
    s22_pwm_emergency_off();
    TIM1->CCR1 = P2_CCR_OFF;
    g_s4_status.halt_reason = reason;
    __disable_irq();
    for (;;) {
        IWDG->KR = WDG_KEY_REFRESH;      /* stay halted (diagnosable); no automatic restart */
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

/* Output off from the ISR; counts a software turn-off of a set MOE (hardware attribution). */
static void isr_output_off_(void)
{
    if (s22_pwm_moe()) {
        g_s4_debug.sw_off_isr = g_s4_debug.sw_off_isr + 1u;
    }
    s22_pwm_output_off();
}

static void mon_publish_(const s4_mon_t *m)
{
    s_mon_seq = s_mon_seq + 1u;
    g_s4_adc.mon_seq_end = s_mon_seq;
    __DMB();
    g_s4_adc.mon_n = m->n;
    g_s4_adc.mon_iamp_min = m->min[0];
    g_s4_adc.mon_iamp_max = m->max[0];
    g_s4_adc.mon_iamp_sum = m->sum[0];
    g_s4_adc.mon_vout_min = m->min[1];
    g_s4_adc.mon_vout_max = m->max[1];
    g_s4_adc.mon_vout_sum = m->sum[1];
    g_s4_adc.mon_vin_min = m->min[2];
    g_s4_adc.mon_vin_max = m->max[2];
    g_s4_adc.mon_vin_sum = m->sum[2];
    g_s4_adc.mon_windows = g_s4_adc.mon_windows + 1u;
    __DMB();
    g_s4_adc.mon_seq_begin = s_mon_seq;
}

/* ---- Control ISR ---------------------------------------------------------------------------- */
void ADC1_2_IRQHandler(void)
{
    const uint32_t t0 = s22_cycles();
    GPIOB->BSRR = (1u << MARK_PIN);
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;

    adc_raw_t raw;
    s22_analog_read_injected(&raw);

    /* Coherent raw snapshot: seq_end first, data, seq_begin last. */
    const uint32_t n_seq = s_adc_seq + 1u;
    s_adc_seq = n_seq;
    g_s4_adc.seq_end = n_seq;
    __DMB();
    g_s4_adc.raw_iamp = raw.iout;
    g_s4_adc.raw_vout = raw.vout;
    g_s4_adc.raw_vin = raw.vin;
    g_s4_adc.sample_count = n_seq;
    __DMB();
    g_s4_adc.seq_begin = n_seq;

    /* Stop channel first (precedence), then at most one request. */
    const uint32_t stop_seq = s_stop_seq;
    const bool stop = (stop_seq != s_stop_ack);
    const uint32_t seq = s_req_seq;
    const bool have_req = (seq != s_ack_seq);
    bool stale = false;
    s4_cmd_t cmd = { S4_CMD_NONE, 0u };
    if (have_req) {
        cmd.type = s_req_type;
        cmd.arg = s_req_arg;
        if ((s_req_tag != seq) || !s22_cmd_fresh(t0 - s_req_t0, CMD_MAX_AGE_CYC)) {
            g_s4_debug.stale_discards = g_s4_debug.stale_discards + 1u;
            stale = true;
        }
    }
    const bool pass_cmd = have_req && !stale;

    /* M5: a CLEAR that reaches the converter on this tick lets the hardware layer clear BIF
     * (only while COMP1 is low) before the sample is judged. MOE stays 0 (AOE = 0). */
    if (pass_cmd && s4_clear_reaches_converter(&s_s4, &cmd, stop)) {
        (void)s22_pwm_try_clear_bif();
    }

    /* Three distinct inputs: measurement (with its status), live COMP1 level, TIM1 BIF. */
    const adc_raw_t norm = {
        .vout = s22_normalize_counts(raw.vout, s_vrefp_v),
        .vin = s22_normalize_counts(raw.vin, s_vrefp_v),
        .iout = s22_normalize_counts(raw.iout, s_vrefp_v),
    };
    conv_input_t in;
    in.meas_status = meas_from_adc(&s_cal, &norm, &in.meas);
    in.hw_comp_active = s22_comp1_high();
    in.hw_break_latched = s22_pwm_bif();
    const s4_aux_t aux = { raw.vin, s_vrefp_v };

    s4_out_t o;
    (void)s4_step(&s_s4, &in, &aux, pass_cmd ? &cmd : NULL, stop, &o);
    if (o.conv_status != CONV_OK) {
        g_s4_debug.conv_errors = g_s4_debug.conv_errors + 1u;
    }
    if (o.cl.internal_stop) {
        g_s4_debug.internal_stops = g_s4_debug.internal_stops + 1u;
    }

    /* The single PWM path: MOE is set only here, only by the driver, only on ENABLE. */
    bool moe = false;
    switch (o.action) {
    case CL_ACT_ENABLE:
        s22_pwm_set_ccr(o.ccr);           /* preload: first pulse after the next update */
        moe = s22_pwm_output_on();        /* refused while BIF / COMP1 active; fails closed */
        break;
    case CL_ACT_UPDATE:
        s22_pwm_set_ccr(o.ccr);
        moe = s22_pwm_moe();
        break;
    case CL_ACT_OFF:
    default:
        isr_output_off_();
        break;
    }
    const bool lost = s4_output_result(&s_s4, &o, moe);
    if (lost) {
        isr_output_off_();
    }
    const bool on = (o.action != CL_ACT_OFF) && !lost;

    /* Acknowledge the stop and the request (results first). */
    if (stop) {
        __DMB();
        s_stop_ack = stop_seq;
    }
    if (have_req) {
        if (stale) {
            s_req_result = S4_RES_STALE;
            s_req_detail = 0u;
            __DMB();
            s_ack_seq = seq;
        } else if (o.cmd_done) {
            s_req_result = o.cmd_result;
            s_req_detail = o.cmd_detail;
            __DMB();
            s_ack_seq = seq;
        } else {
            g_s4_debug.deferred_cmds = g_s4_debug.deferred_cmds + 1u;   /* next tick */
        }
    }

    /* ADC_MONITOR window statistics (raw counts). */
    if (o.mode_sel == S4_MODE_ADC_MONITOR) {
        if (!s_mon_active) {
            s4_mon_reset(&s_mon);
            g_s4_adc.mon_windows = 0u;
            s_mon_active = true;
        }
        if (s4_mon_add(&s_mon, raw.iout, raw.vout, raw.vin)) {
            mon_publish_(&s_mon);
            s4_mon_reset(&s_mon);
        }
    } else {
        s_mon_active = false;
    }

    /* Hand-off of this tick to main (formatted to mV/mA and published there). */
    s_tel.mode_sel = o.mode_sel;
    s_tel.mode = o.mode;
    s_tel.run = o.run;
    s_tel.conv_state = (uint32_t)o.conv.state;
    s_tel.vset_req_mv = o.vset_req_mv;
    s_tel.duty_req_x1e4 = o.duty_req_x1e4;
    s_tel.duty_x1e4 = on ? o.duty_x1e4 : 0u;
    s_tel.ccr1 = on ? o.ccr : P2_CCR_OFF;
    s_tel.vref_v = o.vref_v;
    s_tel.vin_v = in.meas.vin_v;
    s_tel.vout_meas_v = in.meas.vout_meas_v;
    s_tel.vout_load_v = in.meas.vout_load_v;
    s_tel.iout_a = in.meas.iout_a;
    s_tel.meas_status = (uint32_t)in.meas_status;
    s_tel.fault_latched = o.fault_latched;
    s_tel.fault_present = o.fault_present;
    s_tel.fault_primary = o.fault_primary;
    s_tel.clear_blockers = o.clear_blockers;
    s_tel.comp1 = in.hw_comp_active ? 1u : 0u;
    s_tel.bif = s22_pwm_bif() ? 1u : 0u;
    s_tel.moe = s22_pwm_moe() ? 1u : 0u;
    s_tel.stop_reason = o.stop_reason;
    s_tel.run_ticks = o.run_ticks;
    g_s4_debug.conv_status = (uint32_t)o.conv_status;
    g_s4_debug.output_losses = s_s4.output_losses + s_s4.cl.output_losses;
    const uint32_t n_tel = s_tel_count + 1u;
    s_tel.count = n_tel;
    __DMB();
    s_tel_count = n_tel;

    const uint32_t dt = s22_cycles() - t0;
    s_isr_cycles_last = dt;
    if (dt > s_isr_cycles_max) {
        s_isr_cycles_max = dt;
    }
    if (o.action == CL_ACT_ENABLE) {
        if (dt > g_s4_debug.isr_max_enable) {
            g_s4_debug.isr_max_enable = dt;
        }
    } else if (o.action == CL_ACT_UPDATE) {
        if (dt > g_s4_debug.isr_max_update) {
            g_s4_debug.isr_max_update = dt;
        }
    } else if (dt > g_s4_debug.isr_max_off) {
        g_s4_debug.isr_max_off = dt;
    } else {
        /* no new maximum */
    }
    GPIOB->BSRR = (1u << (MARK_PIN + 16u));
}

/* ---- Main context --------------------------------------------------------------------------- */
static void wdg_refresh_(void)
{
    if (s_wdg_on) {
        IWDG->KR = WDG_KEY_REFRESH;
    }
}

static bool wdg_start_(void)
{
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;   /* frozen while the core is halted */
    IWDG->KR = WDG_KEY_START;                              /* starts LSI and the IWDG         */
    IWDG->KR = WDG_KEY_ACCESS;
    IWDG->PR = WDG_PR_DIV8;
    IWDG->RLR = WDG_RELOAD;
    const uint32_t t0 = s22_cycles();
    while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU)) != 0u) {
        if ((s22_cycles() - t0) > WDG_SETUP_CYC) {
            return false;
        }
    }
    IWDG->KR = WDG_KEY_REFRESH;
    s_wdg_on = true;
    g_s4_debug.wdg_enabled = 1u;
    return true;
}

/* Posts one request to the ISR and waits for its result (S2-2 protocol). */
static uint32_t post_cmd_(uint32_t type, uint32_t arg, uint32_t *detail)
{
    *detail = 0u;
    if (!s_isr_running || (s_st.isr_stall != 0u)) {
        return S4_RES_NOT_EXECUTED;
    }
    const uint32_t seq = s_req_seq + 1u;
    s_req_tag = 0u;                       /* invalidate before touching the fields */
    __DMB();
    s_req_type = type;
    s_req_arg = arg;
    s_req_t0 = s22_cycles();
    __DMB();
    s_req_tag = seq;
    __DMB();
    s_req_seq = seq;
    const uint32_t t0 = s22_cycles();
    while (s_ack_seq != seq) {
        if ((s22_cycles() - t0) > CMD_TIMEOUT_CYC) {
            return S4_RES_NOT_EXECUTED;   /* the ISR will see it stale and never execute it */
        }
    }
    __DMB();
    *detail = s_req_detail;
    return s_req_result;
}

/* Stop from the main context (stop word, STOP command, B1): request first, then clear MOE at
 * once; the ISR executes the stop (converter STOP, run ended, mode OFF) on its next tick. */
static uint32_t main_stop_(void)
{
    s_stop_seq = s_stop_seq + 1u;
    __DMB();
    if (s22_pwm_moe()) {
        g_s4_debug.sw_off_main = g_s4_debug.sw_off_main + 1u;
    }
    s22_pwm_emergency_off();
    g_s4_cmd.stop_count = g_s4_cmd.stop_count + 1u;
    if (!s_isr_running || (s_st.isr_stall != 0u)) {
        return S4_RES_NOT_EXECUTED;       /* MOE is off; no control ISR to finish the stop */
    }
    const uint32_t target = s_stop_seq;
    const uint32_t t0 = s22_cycles();
    while (s_stop_ack != target) {
        if ((s22_cycles() - t0) > CMD_TIMEOUT_CYC) {
            return S4_RES_NOT_EXECUTED;
        }
    }
    return S4_RES_ACCEPTED;
}

static uint32_t execute_(uint32_t code, uint32_t arg, uint32_t *detail)
{
    *detail = 0u;
    if (code == S4_CMD_STOP) {
        return main_stop_();
    }
    if ((code == S4_CMD_NONE) || (code >= S4_CMD_COUNT)) {
        return S4_RES_UNKNOWN;
    }
    return post_cmd_(code, arg, detail);
}

/* Copies one coherent tick from the ISR and publishes g_s4_status under the seqlock. */
static void tel_publish_(void)
{
    const uint32_t n1 = s_tel_count;
    __DMB();
    const s4_tel_t t = s_tel;
    __DMB();
    if (s_tel_count != n1) {
        g_s4_debug.tel_retries = g_s4_debug.tel_retries + 1u;
        return;                                   /* a tick ran while copying: next loop */
    }
    if (n1 != 0u) {
        s4_status_from_tel(&s_st, &t);
    }
    s_st.isr_cycles_max = s_isr_cycles_max;
    s_st.isr_cycles_last = s_isr_cycles_last;

    s_pub_seq = s_pub_seq + 1u;
    s_st.seq_begin = s_pub_seq;
    s_st.seq_end = s_pub_seq;
    const uint32_t *src = (const uint32_t *)&s_st;
    volatile uint32_t *dst = (volatile uint32_t *)&g_s4_status;
    const uint32_t n_words = (uint32_t)(sizeof(s4_status_t) / sizeof(uint32_t));
    const uint32_t i_begin = (uint32_t)(offsetof(s4_status_t, seq_begin) / sizeof(uint32_t));
    const uint32_t i_end = (uint32_t)(offsetof(s4_status_t, seq_end) / sizeof(uint32_t));
    const uint32_t i_halt = (uint32_t)(offsetof(s4_status_t, halt_reason) / sizeof(uint32_t));
    dst[i_end] = s_pub_seq;
    __DMB();
    for (uint32_t i = 0u; i < n_words; ++i) {
        if ((i != i_begin) && (i != i_end) && (i != i_halt)) {
            dst[i] = src[i];
        }
    }
    __DMB();
    dst[i_begin] = s_pub_seq;
}

static uint32_t init_(void)
{
    s22_analog_info_t ai;
    uint32_t err = s22_analog_init(&ai);
    g_s4_adc.vrefint_cal = ai.vrefint_cal;
    g_s4_adc.vrefint_avg_x100 = (uint32_t)s4_milli(ai.vrefint_avg * 0.1f);
    g_s4_adc.vrefp_mv = (uint32_t)s4_milli(ai.vrefp_v);
    g_s4_adc.dac_code = ai.dac_code;
    g_s4_adc.iamp_zero_x100 = (uint32_t)s4_milli(ai.iamp_avg_counts * 0.1f);
    s_vrefp_v = ai.vrefp_v;
    if (err != 0u) {
        return err;
    }

    /* Current zero offset at PWM off, on the Stage 1 3.3 V count scale (S2-2 rule, 0.1 A max;
     * not relaxed). */
    (void)meas_cal_init(&s_cal);
    const float avg = ai.iamp_avg_counts * (s_vrefp_v / P2_HW_ADC_VREF_V);
    if (!(avg >= 0.0f) || (avg > (float)P2_HW_ADC_FULL_SCALE_COUNTS) ||
        (meas_cal_set_offset_from_adc(&s_cal, (uint16_t)(avg + 0.5f)) != MEAS_OK)) {
        err |= S22_INIT_ERR_OFFSET;
    }
    g_s4_adc.offset_ua = s4_milli(s_cal.current_offset_a * 1000.0f);

    /* The supervisor (and the converter) are initialized before the control ISR is enabled. */
    if (s4_ctrl_init(&s_s4, &k_cfg) != CONV_OK) {
        err |= s4_config_valid(&k_cfg) ? S22_INIT_ERR_CTRL : S4_INIT_ERR_CONFIG;
    }
    return err;
}

int main(void)
{
    /* Identity first (valid even if a later step fails). The read keeps the identification
     * string in the image (--gc-sections). */
    (void)*(const volatile char *)&g_s4_build_id[0];
    s_st.magic = S4_FW_MAGIC;
    s_st.iface_version = S4_IFACE_VERSION;
    s_st.fw_version = S4_FW_VERSION;
    s_st.profile = k_cfg.profile;
    s_st.caps = k_cfg.caps;
    s_st.ol_duty_max_x1e4 = k_cfg.ol_duty_max_x1e4;
    s_st.reset_flags = RCC->CSR & 0xFF000000u;
    RCC->CSR |= RCC_CSR_RMVF;
    s_st.fault_primary = 0u;
    s_st.ccr1 = P2_CCR_OFF;
    g_s4_status.magic = S4_FW_MAGIC;
    g_s4_status.iface_version = S4_IFACE_VERSION;
    g_s4_status.fw_version = S4_FW_VERSION;
    g_s4_status.profile = k_cfg.profile;
    g_s4_status.caps = k_cfg.caps;
    g_s4_status.ol_duty_max_x1e4 = k_cfg.ol_duty_max_x1e4;
    g_s4_status.reset_flags = s_st.reset_flags;

    io_init_();
    if (!clock_init_hsi16_170mhz()) {
        /* PWM never configured; PA8 stays driven low (SystemInit). LD2 fast blink (untimed). */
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

    uint32_t err = init_();
    if ((err == 0u) && !wdg_start_()) {
        err |= S4_INIT_ERR_WDG;
    }
    s_st.init_err = err;
    g_s4_status.init_err = err;
    g_s4_adc.cal_valid = (err == 0u) ? 1u : 0u;
    if (err == 0u) {
        s22_pwm_init();
        (void)s22_pwm_try_clear_bif();   /* power-up only; stays set if COMP1 is high */
        s_isr_running = true;
        s22_analog_start_injected();
    }

    const bool btn_idle = btn_raw_();
    bool btn_down = false;
    uint32_t t_btn = s22_cycles();
    uint32_t last_isr = s_tel_count;
    uint32_t t_isr = s22_cycles();

    for (;;) {
        wdg_refresh_();
        const uint32_t now = s22_cycles();

        /* Stop word: no sequence needed, precedence over everything else. */
        if (g_s4_cmd.stop != 0u) {
            g_s4_cmd.stop = 0u;
            (void)main_stop_();
        }

        /* Sequenced mailbox. */
        const uint32_t seq_req = g_s4_cmd.seq_req;
        const uint32_t seq_ack = g_s4_cmd.seq_ack;
        const uint32_t ms = s4_mbox_state(seq_req, seq_ack);
        if (ms != S4_MBOX_IDLE) {
            __DMB();
            const uint32_t code = g_s4_cmd.cmd;
            const uint32_t arg = g_s4_cmd.arg;
            uint32_t detail = 0u;
            uint32_t res = S4_RES_SEQ_ERROR;
            if (ms == S4_MBOX_NEW) {
                res = (err == 0u) ? execute_(code, arg, &detail) : S4_RES_NOT_EXECUTED;
            } else {
                g_s4_debug.seq_errors = g_s4_debug.seq_errors + 1u;
                detail = seq_ack;
            }
            g_s4_cmd.result = res;
            g_s4_cmd.detail = detail;
            g_s4_cmd.done_cmd = code;
            g_s4_cmd.done_arg = arg;
            g_s4_cmd.cmd = 0u;
            g_s4_cmd.arg = 0u;
            __DMB();
            g_s4_cmd.seq_ack = seq_req;
            s_st.last_cmd = code;
            s_st.last_arg = arg;
            s_st.last_result = res;
            s_st.last_detail = detail;
            g_s4_debug.preempted_cmds = s_s4.preempted;
            g_s4_debug.ol_timeouts = s_s4.ol_timeouts;
            g_s4_debug.bench_timeouts = s_s4.bench_timeouts;
            g_s4_debug.vin_interlock_exits = s_s4.vin_interlock_exits;
            g_s4_debug.invariant_errors = s_s4.invariant_errors;
        }

        /* B1: any debounced press -> MOE off immediately and STOP. B1 never starts anything. */
        const bool pressed = (btn_raw_() != btn_idle);
        if (pressed != btn_down) {
            if ((now - t_btn) >= DEBOUNCE_CYC) {
                btn_down = pressed;
                t_btn = now;
                if (pressed) {
                    g_s4_debug.b1_presses = g_s4_debug.b1_presses + 1u;
                    (void)main_stop_();
                }
            }
        } else {
            t_btn = now;
        }

        /* Control-ISR liveness: if it stops, MOE is forced off from here (terminal state). */
        if (s_isr_running) {
            const uint32_t c = s_tel_count;
            if (c != last_isr) {
                last_isr = c;
                t_isr = now;
            } else if ((now - t_isr) > STALL_CYC) {
                if (s22_pwm_moe() && (s_st.isr_stall == 0u)) {
                    g_s4_debug.sw_off_main = g_s4_debug.sw_off_main + 1u;
                }
                s22_pwm_emergency_off();
                s_st.isr_stall = 1u;
            } else {
                /* within the stall window */
            }
        }

        tel_publish_();
        g_s4_debug.ol_timeouts = s_s4.ol_timeouts;
        g_s4_debug.bench_timeouts = s_s4.bench_timeouts;
        g_s4_debug.vin_interlock_exits = s_s4.vin_interlock_exits;
        g_s4_debug.preempted_cmds = s_s4.preempted;
        g_s4_debug.invariant_errors = s_s4.invariant_errors;

        /* LD2. */
        const bool bad = (err != 0u) || (s_st.isr_stall != 0u);
        if (bad) {
            led_set_(((now / (CYC_PER_MS * 125u)) & 1u) != 0u);    /* 4 Hz */
        } else if (s22_pwm_moe()) {
            led_set_(true);
        } else if (s_st.mode == S4_MODE_FAULT) {
            led_set_(((now / (CYC_PER_MS * 500u)) & 1u) != 0u);    /* 1 Hz */
        } else {
            led_set_(false);
        }
    }
}
