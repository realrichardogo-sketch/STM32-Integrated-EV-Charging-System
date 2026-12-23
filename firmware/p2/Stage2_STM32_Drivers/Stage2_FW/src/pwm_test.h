/*
 * pwm_test.h - S2-1 TIM1 PWM on PA8 and PB5 control-tick marker (bare board only).
 *
 * Output states (all transitions are explicit; nothing enables the output by itself):
 *   STOP   output disabled: MOE = 0 (PA8 driven to the idle level OIS1 = 0, low, because
 *          OSSI = 1 and CC1E = 1), CCR1 = ARR + 1. State after reset. Test disabled.
 *   ZERO   test enabled but zero duty: same output disable as STOP (MOE = 0, CCR1 = ARR + 1).
 *   D10 / D50 / D80   test enabled, fixed duty 0.10 / 0.50 / 0.80 (CCR1 1530 / 850 / 340).
 * Enabling (STOP -> D50) requires the explicit test-enable command; duty selections are refused
 * in STOP. Disabling (STOP, ZERO) clears MOE immediately, without waiting for the update event.
 * A new duty is written to the CCR1 preload and takes effect at the next update event
 * (every 100 us). When the output is (re-)enabled, MOE is set only after the next update event
 * has loaded the new CCR1, so no stale duty from an earlier state can appear.
 */
#ifndef P2_PWM_TEST_H
#define P2_PWM_TEST_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    PWM_TEST_STOP = 0,
    PWM_TEST_ZERO = 1,
    PWM_TEST_D10 = 2,
    PWM_TEST_D50 = 3,
    PWM_TEST_D80 = 4
} pwm_test_mode_t;

/* TIM1 + PA8 + PB5 set-up. Output disabled (STOP); counter and 10 kHz marker running. */
void pwm_test_init(void);

/* Explicit test enable: STOP -> D50. Returns false if not in STOP. */
bool pwm_test_enable(void);

/* Fixed duty or ZERO while enabled. Returns false in STOP (test not enabled) or for STOP. */
bool pwm_test_select(pwm_test_mode_t mode);

/* STOP from any state: output disabled immediately, test disabled. */
void pwm_test_stop(void);

pwm_test_mode_t pwm_test_mode(void);
bool pwm_test_output_enabled(void);   /* MOE read back */
uint32_t pwm_test_ticks(void);        /* control ticks (update events) since start */

/* For fault handlers: clear MOE, no other action. Safe to call from any context. */
void pwm_test_emergency_off(void);

#endif /* P2_PWM_TEST_H */
