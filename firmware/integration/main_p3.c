/*
 * main_p3.c - Project 3 integrated firmware: hardware platform, start-up sequence, 10 kHz control
 *             ISR and the non-blocking foreground loop.
 *
 * Derived from Project 2 src/s4/main_s4.c (S5-03C baseline image p2_s4_integration_ccm_diag_c_fw).
 * The control ISR (ADC1_2_IRQHandler) is the Project 2 ISR, unchanged except for ONE added store:
 * the HAL millisecond tick of the sample (s_tel_t_ms), published with the existing tick hand-off.
 * The converter control algorithm stays in the ISR; no protocol, UART, logging or Flash access
 * runs there. Changes in the foreground (main context) compared with main_s4.c:
 *   - the Project 1 charger (p3_app: GB/T node, gbt_integ_step(), output_p2 backend, diagnostics)
 *     runs in the same non-blocking loop;
 *   - post_cmd_() / main_stop_() no longer busy-wait for the ISR (up to 10 ms each in main_s4.c):
 *     the request slot and the stop channel are used through the non-blocking p3_conv_ops_t;
 *   - the debugger mailbox g_s4_cmd keeps the stop word and S4_CMD_STOP; every other mailbox
 *     command is refused (S4_RES_REJ_CAPABILITY): power commands come only from the charging
 *     session through output_p2 (no bypass of the Project 1 state machine or of ARM);
 *   - clock: Project 1 HAL SystemClock_Config (HSE 24 MHz -> 170 MHz, needed for CAN accuracy)
 *     instead of the Project 2 HSI16 PLL; same SYSCLK, flash latency 4 WS, prefetch + caches on.
 *
 * Start-up order (PWM configured last; PA8 driven low from SystemInit, s4_system.c):
 *   1 SystemInit (PA8 low)  2 HAL_Init (NVIC group 4, SysTick prio 4)  3 HSE PLL 170 MHz
 *   4 LD2/B1/PB5, DWT  5 FDCAN1 (Project 1 MX_FDCAN1_Init), USART2  6 analog front end (P2)
 *   7 Project 1 node + port (FDCAN started) + output_p2  8 NVIC check  9 IWDG
 *   10 TIM1 with COMP1 break, MOE = 0; ADC injected -> control ISR
 *   An error in 6-9 leaves TIM1 unconfigured (PA8 low) and the converter can never start;
 *   diagnostics keep running. An error in 2-3 (HAL Error_Handler) ends in s22_safe_halt.
 * Every boot starts with the output OFF and DISARMED: nothing resumes after a reset.
 */
#include <math.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "main.h"                 /* Project 3 replacement of the CubeMX main.h (no BSP) */
#include "fdcan.h"                /* Project 1 MX_FDCAN1_Init / hfdcan1 (unchanged)       */

#include "board.h"
#include "config.h"
#include "meas.h"
#include "s22_config.h"
#include "s22_hw.h"
#include "s22_logic.h"
#include "s4_config.h"
#include "s4_ctrl.h"
#include "s4_iface.h"
#include "s4_profile.h"

#include "ports/stm32/g474/port_g474.h"
#include "p3_app.h"
#include "p3_config.h"
#include "p3_meas.h"
#include "p3_uart.h"

/* ---- Debugger-visible data (Project 2 interface blocks, kept) -------------------------------- */
volatile s4_status_t g_s4_status;
volatile s4_mbox_t g_s4_cmd;
volatile s4_adc_t g_s4_adc;
volatile s4_debug_t g_s4_debug;

#define S4_XSTR_(x) #x
#define S4_STR_(x)  S4_XSTR_(x)
__attribute__((used)) const char g_s4_build_id[] =
    "P2-S4 r1 profile=" P2_S4_PROFILE_NAME " OL=" S4_STR_(P2_S4_ENABLE_OL)
    " CL=" S4_STR_(P2_S4_ENABLE_CL) " 8V=" S4_STR_(P2_S4_ENABLE_8V)
    " BENCH_PWM=" S4_STR_(P2_S4_ENABLE_BENCH_PWM) " OL_DUTY_MAX_X1E4=" S4_STR_(P2_S4_OL_DUTY_MAX_X1E4);
__attribute__((used)) const char g_p3_build_id[] =
    "P3-INTEGRATED fw=" P3_FW_VERSION_STR " p1=STEP07-FI04 p2=S5-03C-CCM profile=BENCH"
    " 5V=" S4_STR_(P3_ENABLE_5V) " 8V=" S4_STR_(P3_ENABLE_8V);

#define LED_PIN              (5u)          /* PA5, LD2 */
#define BTN_PIN              (13u)         /* PC13, B1 */
#define MARK_PIN             (5u)          /* PB5, D4 */
#define CYC_PER_MS           (P2_SYSCLK_HZ / 1000u)
#define DEBOUNCE_CYC         (20u * CYC_PER_MS)
#define STALL_CYC            (2u * CYC_PER_MS)
#define CMD_MAX_AGE_CYC      (5u * CYC_PER_MS)
#define WDG_SETUP_CYC        (10u * CYC_PER_MS)

#define WDG_KEY_START        (0xCCCCu)
#define WDG_KEY_ACCESS       (0x5555u)
#define WDG_KEY_REFRESH      (0xAAAAu)
#define WDG_PR_DIV8          (1u)
#define WDG_RELOAD           (200u)

/* Project 3 init error bits (in addition to S22_INIT_ERR_* / S4_INIT_ERR_*) */
#define P3_INIT_ERR_CLOCK    (1u << 9)
#define P3_INIT_ERR_CAN      (1u << 10)
#define P3_INIT_ERR_NVIC     (1u << 11)
#define P3_HALT_ERROR_HANDLER (7u)

/* Required interrupt priorities (NVIC group 4: 4 preemption bits, 0 = most urgent). */
#define P3_PRIO_ADC          (0u)
#define P3_PRIO_SYSTICK      (TICK_INT_PRIORITY)
#define P3_PRIO_FDCAN        (5u)
#define P3_PRIO_USART        (P3_UART_IRQ_PRIO)

static const s4_config_t k_cfg = S4_BUILD_CONFIG_INIT;

/* ---- Control-ISR state (owned by the ISR after start-up) ------------------------------------ */
static s4_ctrl_t s_s4;
static meas_cal_t s_cal;
static float s_vrefp_v;
static uint32_t s_adc_seq;
static s4_mon_t s_mon;
static bool s_mon_active;
static uint32_t s_mon_seq;

static s4_tel_t s_tel;
static volatile uint32_t s_tel_t_ms;     /* P3: HAL tick of the tick in s_tel */
static volatile uint32_t s_tel_count;
static volatile uint32_t s_isr_cycles_max;
static volatile uint32_t s_isr_cycles_last;

static volatile uint32_t s_req_seq;
static volatile uint32_t s_ack_seq;
static volatile uint32_t s_req_tag;
static volatile uint32_t s_req_type;
static volatile uint32_t s_req_arg;
static volatile uint32_t s_req_t0;
static volatile uint32_t s_req_result;
static volatile uint32_t s_req_detail;
static volatile uint32_t s_stop_seq;
static volatile uint32_t s_stop_ack;
static volatile bool s_isr_running;
static bool s_wdg_on;

static s4_status_t s_st;
static uint32_t s_pub_seq;
static uint32_t s_tel_ms;                /* t_ms of the tick in s_st */

/* ---- Project 3 foreground state ---------------------------------------------------------------- */
static gbt_hal_t s_gbt_hal;
static p3_app_t s_app;
static p3_meas_t s_meas;
static uint32_t s_init_err;
static uint32_t s_req_pending;
static uint32_t s_req_post_cyc;
volatile p3_app_t *const g_p3_app = &s_app;   /* debugger access */
volatile gbt_fi04_t g_gbt_fi04;               /* Project 1 FI-04 record (copied every 100 ms) */
volatile uint32_t g_p3_nvic[5];               /* ADC1_2, SysTick, FDCAN1_IT0, USART2, ok */
volatile uint32_t g_p3_stack_free;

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

/* Project 1 / HAL fatal error path (CubeMX Error_Handler): never loops with PWM possibly active. */
void Error_Handler(void)
{
    s22_safe_halt(P3_HALT_ERROR_HANDLER);
}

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

/* ---- Control ISR (Project 2, unchanged except the s_tel_t_ms store) ------------------------- */
void ADC1_2_IRQHandler(void)
{
    const uint32_t t0 = s22_cycles();
    GPIOB->BSRR = (1u << MARK_PIN);
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;

    adc_raw_t raw;
    s22_analog_read_injected(&raw);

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

    if (pass_cmd && s4_clear_reaches_converter(&s_s4, &cmd, stop)) {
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
    const s4_aux_t aux = { raw.vin, s_vrefp_v };

    s4_out_t o;
    (void)s4_step(&s_s4, &in, &aux, pass_cmd ? &cmd : NULL, stop, &o);
    if (o.conv_status != CONV_OK) {
        g_s4_debug.conv_errors = g_s4_debug.conv_errors + 1u;
    }
    if (o.cl.internal_stop) {
        g_s4_debug.internal_stops = g_s4_debug.internal_stops + 1u;
    }

    bool moe = false;
    switch (o.action) {
    case CL_ACT_ENABLE:
        s22_pwm_set_ccr(o.ccr);
        moe = s22_pwm_output_on();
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
            g_s4_debug.deferred_cmds = g_s4_debug.deferred_cmds + 1u;
        }
    }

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
    s_tel_t_ms = uwTick;                 /* P3: sample time (HAL tick, written by SysTick only) */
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

/* ---- Non-blocking converter port (p3_conv_ops_t) --------------------------------------------- */
static bool conv_post_(void *ctx, uint32_t type, uint32_t arg)
{
    (void)ctx;
    if (!s_isr_running || (s_st.isr_stall != 0u) || (s_req_seq != s_ack_seq) || (s_req_pending != 0u)) {
        return false;
    }
    const uint32_t seq = s_req_seq + 1u;
    s_req_tag = 0u;
    __DMB();
    s_req_type = type;
    s_req_arg = arg;
    s_req_t0 = s22_cycles();
    __DMB();
    s_req_tag = seq;
    __DMB();
    s_req_seq = seq;
    s_req_pending = 1u;
    s_req_post_cyc = s22_cycles();
    return true;
}

static bool conv_poll_(void *ctx, uint32_t *result, uint32_t *detail)
{
    (void)ctx;
    if (s_req_pending == 0u) {
        return false;
    }
    if (s_ack_seq == s_req_seq) {
        __DMB();
        *result = s_req_result;
        *detail = s_req_detail;
        s_req_pending = 0u;
        return true;
    }
    if ((s22_cycles() - s_req_post_cyc) > (2u * CMD_MAX_AGE_CYC)) {
        /* No ISR answer (stall): the request can never execute (5 ms age rule). */
        *result = S4_RES_NOT_EXECUTED;
        *detail = 0u;
        s_req_pending = 0u;
        return true;
    }
    return false;
}

static void conv_stop_now_(void *ctx)
{
    (void)ctx;
    s_stop_seq = s_stop_seq + 1u;
    __DMB();
    if (s22_pwm_moe()) {
        g_s4_debug.sw_off_main = g_s4_debug.sw_off_main + 1u;
    }
    s22_pwm_emergency_off();
    g_s4_cmd.stop_count = g_s4_cmd.stop_count + 1u;
}

static bool uart_write_(void *ctx, const char *s, uint32_t len)
{
    (void)ctx;
    return p3_uart_write(s, len);
}

/* ---- Stack watermark ------------------------------------------------------------------------- */
extern uint32_t _ebss[];
extern uint32_t _estack[];
#define STACK_PAINT (0xA5C3A5C3u)
#define STACK_GUARD_BYTES (512u)         /* heap reserve + margin below the paint area */

static void stack_paint_(void)
{
    uint32_t *p = (uint32_t *)((uintptr_t)_ebss + STACK_GUARD_BYTES);
    uint32_t *const top = (uint32_t *)(__get_MSP() - 128u);
    while (p < top) {
        *p++ = STACK_PAINT;
    }
}

static uint32_t stack_free_(void)
{
    const uint32_t *p = (const uint32_t *)((uintptr_t)_ebss + STACK_GUARD_BYTES);
    const uint32_t *const top = (const uint32_t *)(uintptr_t)_estack;
    uint32_t n = 0u;
    while ((p < top) && (*p == STACK_PAINT)) {
        ++p;
        ++n;
    }
    return n * 4u;
}

static uint32_t nvic_prio_(IRQn_Type irq)
{
    return NVIC_GetPriority(irq);
}

static void plat_status_(void *ctx, p3_plat_status_t *ps)
{
    (void)ctx;
    ps->isr_cycles_max = s_isr_cycles_max;
    ps->isr_cycles_last = s_isr_cycles_last;
    ps->isr_max_off = g_s4_debug.isr_max_off;
    ps->isr_max_enable = g_s4_debug.isr_max_enable;
    ps->isr_max_update = g_s4_debug.isr_max_update;
    ps->isr_count = s_tel_count;
    ps->reset_flags = s_st.reset_flags;
    ps->wdg_enabled = s_wdg_on ? 1u : 0u;
    ps->halt_reason = g_s4_status.halt_reason;
    ps->init_err = s_init_err;
    ps->stack_free_bytes = g_p3_stack_free;
    ps->nvic_adc = g_p3_nvic[0];
    ps->nvic_systick = g_p3_nvic[1];
    ps->nvic_fdcan = g_p3_nvic[2];
    ps->nvic_usart = g_p3_nvic[3];
    ps->nvic_ok = g_p3_nvic[4];
    p3_uart_counters(&ps->uart_rx_overflow, &ps->uart_rx_errors, &ps->uart_tx_drops);
    gbt_port_g474_diag_t pd;
    if (gbt_port_g474_get_diag(&s_gbt_hal, &pd) == GBT_HAL_OK) {
        ps->can_rx_frames = pd.rx_frames;
        ps->can_tx_frames = pd.tx_frames;
        ps->can_tx_confirmed = pd.tx_confirmed;
        ps->can_bus_off_events = pd.bus_off_events;
    }
    ps->b1_presses = g_s4_debug.b1_presses;
    ps->stop_count = g_s4_cmd.stop_count;
    ps->conv_errors = g_s4_debug.conv_errors;
    ps->output_losses = g_s4_debug.output_losses;
    ps->stale_discards = g_s4_debug.stale_discards;
    ps->raw_iamp = g_s4_adc.raw_iamp;
    ps->raw_vout = g_s4_adc.raw_vout;
    ps->raw_vin = g_s4_adc.raw_vin;
    ps->vrefp_mv = g_s4_adc.vrefp_mv;
    ps->cal_valid = g_s4_adc.cal_valid;
    ps->dac_code = g_s4_adc.dac_code;
    ps->offset_ua = g_s4_adc.offset_ua;
}

static void wdg_refresh_(void)
{
    if (s_wdg_on) {
        IWDG->KR = WDG_KEY_REFRESH;
    }
}

static bool wdg_start_(void)
{
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;
    IWDG->KR = WDG_KEY_START;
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

/* Copies one coherent tick from the ISR and publishes g_s4_status under the seqlock. */
static void tel_publish_(void)
{
    const uint32_t n1 = s_tel_count;
    __DMB();
    const s4_tel_t t = s_tel;
    const uint32_t t_ms = s_tel_t_ms;
    __DMB();
    if (s_tel_count != n1) {
        g_s4_debug.tel_retries = g_s4_debug.tel_retries + 1u;
        return;
    }
    if (n1 != 0u) {
        s4_status_from_tel(&s_st, &t);
        s_tel_ms = t_ms;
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
    (void)meas_cal_init(&s_cal);
    const float avg = ai.iamp_avg_counts * (s_vrefp_v / P2_HW_ADC_VREF_V);
    if (!(avg >= 0.0f) || (avg > (float)P2_HW_ADC_FULL_SCALE_COUNTS) ||
        (meas_cal_set_offset_from_adc(&s_cal, (uint16_t)(avg + 0.5f)) != MEAS_OK)) {
        err |= S22_INIT_ERR_OFFSET;
    }
    g_s4_adc.offset_ua = s4_milli(s_cal.current_offset_a * 1000.0f);
    if (s4_ctrl_init(&s_s4, &k_cfg) != CONV_OK) {
        err |= s4_config_valid(&k_cfg) ? S22_INIT_ERR_CTRL : S4_INIT_ERR_CONFIG;
    }
    return err;
}

/* NVIC configuration as programmed, read back (not assumed). Two stages: before PWM / the control
 * ISR exist (SysTick, FDCAN1_IT0, USART2, grouping, unused lines disabled), and after
 * s22_analog_start_injected() programmed and enabled ADC1_2 (nvic_check_adc_). */
static bool nvic_check_pre_(void)
{
    g_p3_nvic[1] = nvic_prio_(SysTick_IRQn);
    g_p3_nvic[2] = nvic_prio_(FDCAN1_IT0_IRQn);
    g_p3_nvic[3] = nvic_prio_(USART2_IRQn);
    const bool ok = (g_p3_nvic[1] == P3_PRIO_SYSTICK) && (g_p3_nvic[2] == P3_PRIO_FDCAN) &&
                    (g_p3_nvic[3] == P3_PRIO_USART) && (g_p3_nvic[1] < g_p3_nvic[2]) &&
                    (g_p3_nvic[2] < g_p3_nvic[3]) &&
                    (NVIC_GetPriorityGrouping() == (uint32_t)(7u - __NVIC_PRIO_BITS)) &&
                    (NVIC_GetEnableIRQ(FDCAN1_IT0_IRQn) != 0u) && (NVIC_GetEnableIRQ(USART2_IRQn) != 0u) &&
                    (NVIC_GetEnableIRQ(FDCAN1_IT1_IRQn) == 0u) && (NVIC_GetEnableIRQ(EXTI15_10_IRQn) == 0u);
    g_p3_nvic[4] = 0u;                       /* final verdict only after the ADC stage */
    return ok;
}

static bool nvic_check_adc_(bool pre_ok)
{
    g_p3_nvic[0] = nvic_prio_(ADC1_2_IRQn);
    const bool ok = (g_p3_nvic[0] == P3_PRIO_ADC) && (g_p3_nvic[0] < g_p3_nvic[1]) &&
                    (NVIC_GetEnableIRQ(ADC1_2_IRQn) != 0u);
    g_p3_nvic[4] = (pre_ok && ok) ? 1u : 0u;
    return ok;
}

/* Debugger mailbox: stop word and STOP kept; power commands refused (owned by the session). */
static void mailbox_(void)
{
    if (g_s4_cmd.stop != 0u) {
        g_s4_cmd.stop = 0u;
        p3_app_operator_stop(&s_app, P3_SRC_STOPWORD);
    }
    const uint32_t seq_req = g_s4_cmd.seq_req;
    const uint32_t seq_ack = g_s4_cmd.seq_ack;
    const uint32_t ms = s4_mbox_state(seq_req, seq_ack);
    if (ms == S4_MBOX_IDLE) {
        return;
    }
    __DMB();
    const uint32_t code = g_s4_cmd.cmd;
    const uint32_t arg = g_s4_cmd.arg;
    uint32_t res = S4_RES_SEQ_ERROR;
    if (ms == S4_MBOX_NEW) {
        if (code == S4_CMD_STOP) {
            p3_app_operator_stop(&s_app, P3_SRC_STOPWORD);
            res = S4_RES_ACCEPTED;
        } else if ((code == S4_CMD_NONE) || (code >= S4_CMD_COUNT)) {
            res = S4_RES_UNKNOWN;
        } else {
            res = S4_RES_REJ_CAPABILITY;
        }
    } else {
        g_s4_debug.seq_errors = g_s4_debug.seq_errors + 1u;
    }
    g_s4_cmd.result = res;
    g_s4_cmd.detail = 0u;
    g_s4_cmd.done_cmd = code;
    g_s4_cmd.done_arg = arg;
    g_s4_cmd.cmd = 0u;
    g_s4_cmd.arg = 0u;
    __DMB();
    g_s4_cmd.seq_ack = seq_req;
}

int main(void)
{
    stack_paint_();
    (void)*(const volatile char *)&g_s4_build_id[0];
    (void)*(const volatile char *)&g_p3_build_id[0];
    s_st.magic = S4_FW_MAGIC;
    s_st.iface_version = S4_IFACE_VERSION;
    s_st.fw_version = S4_FW_VERSION;
    s_st.profile = k_cfg.profile;
    s_st.caps = k_cfg.caps;
    s_st.ol_duty_max_x1e4 = k_cfg.ol_duty_max_x1e4;
    s_st.reset_flags = RCC->CSR & 0xFF000000u;
    RCC->CSR |= RCC_CSR_RMVF;
    s_st.ccr1 = P2_CCR_OFF;
    g_s4_status.magic = S4_FW_MAGIC;
    g_s4_status.iface_version = S4_IFACE_VERSION;
    g_s4_status.fw_version = S4_FW_VERSION;
    g_s4_status.profile = k_cfg.profile;
    g_s4_status.caps = k_cfg.caps;
    g_s4_status.ol_duty_max_x1e4 = k_cfg.ol_duty_max_x1e4;
    g_s4_status.reset_flags = s_st.reset_flags;

    /* 2-3: HAL time base and the Project 1 clock tree (HSE). Failures -> Error_Handler (halt). */
    if (HAL_Init() != HAL_OK) {
        Error_Handler();
    }
    SystemClock_Config();
    uint32_t err = (SystemCoreClock == P2_SYSCLK_HZ) ? 0u : P3_INIT_ERR_CLOCK;

    io_init_();
    s22_time_init();
    MX_FDCAN1_Init();                       /* Project 1 CubeMX init, unchanged (Error_Handler on failure) */
    p3_uart_init();

    if (err == 0u) {
        err |= init_();                     /* Project 2 analog front end, offset, supervisor */
    }
    const p3_platform_t plat = {
        .conv = { conv_post_, conv_poll_, conv_stop_now_, NULL },
        .uart_write = uart_write_,
        .plat_status = plat_status_,
        .ctx = NULL,
        .build_id = g_p3_build_id,
    };
    gbt_port_g474_cfg_t pc;
    pc.hfdcan = &hfdcan1;
    pc.own_sa = 0x56u;
    pc.peer_sa = 0xF4u;
    if ((err & P3_INIT_ERR_CLOCK) != 0u) {
        err |= P3_INIT_ERR_CAN;             /* no CAN at a wrong bit rate */
    } else if (gbt_port_g474_init(&s_gbt_hal, &pc) != GBT_HAL_OK) {
        err |= P3_INIT_ERR_CAN;
    } else if (p3_app_init(&s_app, &s_gbt_hal, &plat, P3_VMASK_BUILD, HAL_GetTick(), s_st.reset_flags) != GBT_HAL_OK) {
        err |= P3_INIT_ERR_CAN;
    } else {
        /* attached */
    }
    const bool nvic_pre_ok = nvic_check_pre_();
    if (!nvic_pre_ok) {
        err |= P3_INIT_ERR_NVIC;
    }
    if ((err == 0u) && !wdg_start_()) {
        err |= S4_INIT_ERR_WDG;
    }
    s_init_err = err;
    s_st.init_err = err;
    g_s4_status.init_err = err;
    g_s4_adc.cal_valid = (err == 0u) ? 1u : 0u;
    if (err == 0u) {
        s22_pwm_init();                     /* MOE = 0; the converter can start only via a session */
        (void)s22_pwm_try_clear_bif();
        s_isr_running = true;
        s22_analog_start_injected();
        if (!nvic_check_adc_(nvic_pre_ok)) {
            s22_safe_halt(P3_HALT_ERROR_HANDLER);   /* control ISR not configured as required */
        }
    }

    const bool btn_idle = btn_raw_();
    bool btn_down = false;
    uint32_t t_btn = s22_cycles();
    uint32_t last_isr = s_tel_count;
    uint32_t t_isr = s22_cycles();
    uint32_t t_diag = HAL_GetTick();
    const bool app_ok = ((err & P3_INIT_ERR_CAN) == 0u);

    for (;;) {
        wdg_refresh_();
        const uint32_t now = s22_cycles();
        const uint32_t now_ms = HAL_GetTick();

        if (app_ok) {
            mailbox_();
        }

        /* B1: any debounced press -> MOE off immediately and STOP. B1 never starts anything. */
        const bool pressed = (btn_raw_() != btn_idle);
        if (pressed != btn_down) {
            if ((now - t_btn) >= DEBOUNCE_CYC) {
                btn_down = pressed;
                t_btn = now;
                if (pressed) {
                    g_s4_debug.b1_presses = g_s4_debug.b1_presses + 1u;
                    conv_stop_now_(NULL);
                    if (app_ok) {
                        p3_app_operator_stop(&s_app, P3_SRC_B1);
                    }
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
        p3_meas_from_status(&s_meas, &s_st, s_tel_ms);
        /* Application time read AFTER the telemetry snapshot: s_tel_ms is the HAL tick at which
         * the control ISR published the sample, so app_ms >= s_meas.t_ms (uwTick is monotonic).
         * now_ms (read at the top of the pass) can be one tick older than the sample; using it
         * here gave age = 0xFFFFFFFF -> P3_FLT_MEAS_STALE (TC01 hardware run 2026-12-23). */
        const uint32_t app_ms = HAL_GetTick();

        if (app_ok) {
            p3_app_set_meas(&s_app, &s_meas);
            uint8_t c;
            for (uint32_t k = 0u; (k < 16u) && p3_uart_read(&c); ++k) {
                s_app.now_ms = app_ms;
                p3_app_uart_rx(&s_app, c);
            }
            p3_app_step(&s_app, app_ms);
        }

        if ((uint32_t)(now_ms - t_diag) >= 100u) {
            t_diag = now_ms;
            g_p3_stack_free = stack_free_();
            if (app_ok) {
                g_gbt_fi04 = s_app.integ.fi04;
            }
        }

        g_s4_debug.ol_timeouts = s_s4.ol_timeouts;
        g_s4_debug.bench_timeouts = s_s4.bench_timeouts;
        g_s4_debug.vin_interlock_exits = s_s4.vin_interlock_exits;
        g_s4_debug.preempted_cmds = s_s4.preempted;
        g_s4_debug.invariant_errors = s_s4.invariant_errors;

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
