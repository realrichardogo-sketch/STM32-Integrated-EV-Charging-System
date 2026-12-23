/*
 * main.c - S2-1 bare-board firmware: TIM1 50 kHz centre-aligned PWM on PA8, PB5 marker per 100 us
 * control tick, explicit test enable, fixed duties, explicit output disable.
 *
 * BUCK POWER STAGE MUST BE DISCONNECTED. Bare NUCLEO-G474RE only.
 *
 * Operator inputs:
 *   B1 (PC13), long press >= 1 s : STOP -> test enable (D50);  any enabled state -> STOP
 *   B1, short press              : while enabled, cycle D50 -> D10 -> D80 -> ZERO -> D50 ...
 *   Debugger mailbox g_p2_cmd    : write a P2_CMD_* value (works while the core runs, e.g.
 *                                  OpenOCD "mww"); main consumes it and writes the result to
 *                                  g_p2_cmd_result (1 accepted, 2 refused) and sets g_p2_cmd = 0.
 * LD2 (PA5): on = PWM output enabled (MOE = 1); 1 Hz blink = enabled, ZERO; off = STOP.
 * The B1 idle level is sampled at boot (do not hold B1 during reset).
 */
#include <stdbool.h>
#include <stdint.h>

#include "board.h"
#include "clock.h"
#include "pwm_test.h"
#include "stm32g4xx.h"

enum {
    P2_CMD_NONE = 0u,
    P2_CMD_STOP = 1u,
    P2_CMD_ENABLE = 2u,     /* STOP -> D50 */
    P2_CMD_ZERO = 3u,
    P2_CMD_D10 = 4u,
    P2_CMD_D50 = 5u,
    P2_CMD_D80 = 6u
};

/* Debugger-visible (addresses in build/<preset>/p2_s2_1_pwm.map). */
volatile uint32_t g_p2_cmd;
volatile uint32_t g_p2_cmd_result;
volatile uint32_t g_p2_clock_ok;
volatile uint32_t g_p2_mode;        /* pwm_test_mode_t mirror for the debugger */

#define LED_PIN       (5u)          /* PA5, LD2 */
#define BTN_PIN       (13u)         /* PC13, B1 */
#define DEBOUNCE_TK   (200u)        /* 20 ms at 10 kHz */
#define LONG_TK       (10000u)      /* 1 s */

static void led_set_(bool on)
{
    GPIOA->BSRR = on ? (1u << LED_PIN) : (1u << (LED_PIN + 16u));
}

static void io_init_(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOCEN;
    (void)RCC->AHB2ENR;
    led_set_(false);
    GPIOA->MODER = (GPIOA->MODER & ~(3u << (LED_PIN * 2u))) | (1u << (LED_PIN * 2u));
    GPIOC->MODER &= ~(3u << (BTN_PIN * 2u));        /* input, no pull (board circuit) */
}

static bool btn_raw_(void)
{
    return (GPIOC->IDR & (1u << BTN_PIN)) != 0u;
}

static void safe_halt_(void)
{
    pwm_test_emergency_off();
    __disable_irq();
    for (;;) {
    }
}

/* Fault handlers: clear MOE before stopping (overrides the startup file's weak aliases). */
void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void NMI_Handler(void) { safe_halt_(); }
void HardFault_Handler(void) { safe_halt_(); }
void MemManage_Handler(void) { safe_halt_(); }
void BusFault_Handler(void) { safe_halt_(); }
void UsageFault_Handler(void) { safe_halt_(); }

static bool do_cmd_(uint32_t cmd)
{
    switch (cmd) {
    case P2_CMD_STOP:   pwm_test_stop(); return true;
    case P2_CMD_ENABLE: return pwm_test_enable();
    case P2_CMD_ZERO:   return pwm_test_select(PWM_TEST_ZERO);
    case P2_CMD_D10:    return pwm_test_select(PWM_TEST_D10);
    case P2_CMD_D50:    return pwm_test_select(PWM_TEST_D50);
    case P2_CMD_D80:    return pwm_test_select(PWM_TEST_D80);
    default:            return false;
    }
}

static void next_duty_(void)
{
    switch (pwm_test_mode()) {
    case PWM_TEST_D50:  (void)pwm_test_select(PWM_TEST_D10); break;
    case PWM_TEST_D10:  (void)pwm_test_select(PWM_TEST_D80); break;
    case PWM_TEST_D80:  (void)pwm_test_select(PWM_TEST_ZERO); break;
    case PWM_TEST_ZERO: (void)pwm_test_select(PWM_TEST_D50); break;
    case PWM_TEST_STOP:
    default:            break;   /* short press ignored in STOP */
    }
}

int main(void)
{
    io_init_();
    if (!clock_init_hsi16_170mhz()) {
        /* PWM never configured: PA8 stays in its reset (analog, undriven) state. LD2 fast blink. */
        g_p2_clock_ok = 0u;
        for (;;) {
            led_set_(true);
            for (volatile uint32_t n = 0u; n < 200000u; ++n) {
            }
            led_set_(false);
            for (volatile uint32_t n = 0u; n < 200000u; ++n) {
            }
        }
    }
    g_p2_clock_ok = 1u;
    pwm_test_init();                     /* output disabled (STOP), marker running */

    const bool btn_idle = btn_raw_();    /* idle level of B1 at boot */
    bool btn_down = false;
    bool long_done = false;
    uint32_t t_change = pwm_test_ticks();
    uint32_t t_press = 0u;

    for (;;) {
        const uint32_t now = pwm_test_ticks();

        /* Debugger mailbox. */
        const uint32_t cmd = g_p2_cmd;
        if (cmd != P2_CMD_NONE) {
            g_p2_cmd_result = do_cmd_(cmd) ? 1u : 2u;
            g_p2_cmd = P2_CMD_NONE;
        }

        /* B1 with debounce, short/long press. */
        const bool pressed = (btn_raw_() != btn_idle);
        if (pressed != btn_down) {
            if ((now - t_change) >= DEBOUNCE_TK) {
                btn_down = pressed;
                t_change = now;
                if (pressed) {
                    t_press = now;
                    long_done = false;
                } else if (!long_done) {
                    next_duty_();        /* short press released */
                }
            }
        } else {
            t_change = now;
        }
        if (btn_down && !long_done && (now - t_press) >= LONG_TK) {
            long_done = true;
            if (pwm_test_mode() == PWM_TEST_STOP) {
                (void)pwm_test_enable();
            } else {
                pwm_test_stop();
            }
        }

        /* LD2 status. */
        const pwm_test_mode_t m = pwm_test_mode();
        g_p2_mode = (uint32_t)m;
        if (pwm_test_output_enabled()) {
            led_set_(true);
        } else if (m == PWM_TEST_ZERO) {
            led_set_(((now / 5000u) & 1u) != 0u);   /* 1 Hz blink */
        } else {
            led_set_(false);
        }
    }
}
