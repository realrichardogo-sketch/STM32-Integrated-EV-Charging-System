/*
 * board.h - S2-1 bare-board constants for NUCLEO-G474RE (STM32G474RETx).
 *
 * Pins (Rev B, S2-0 table):
 *   PA8  TIM1_CH1 AF6   PWM output (Arduino D7). Bare board: logic analyzer / scope only.
 *   PB5  GPIO output    control-tick marker (Arduino D4).
 *   PA5  GPIO output    LD2: on = PWM output enabled (MOE = 1); 1 Hz blink = test enabled with
 *                       output disabled (ZERO); off = STOP.
 *   PC13 GPIO input     B1 user button (active level detected at boot, see pwm_test.c).
 *
 * Timer: 170 MHz TIM1 kernel clock, centre-aligned, ARR = 1700 -> 50 kHz; RCR = 9 -> update
 * event every 5 PWM periods = 10 kHz control tick (100 us).
 */
#ifndef P2_BOARD_H
#define P2_BOARD_H

#include <stdint.h>

#define P2_SYSCLK_HZ        (170000000u)
#define P2_TIM1_ARR         (1700u)              /* f_pwm = 170 MHz / (2 * 1700) = 50 kHz */
#define P2_TIM1_RCR         (9u)                 /* (RCR + 1) / 2 = 5 PWM periods per update */
#define P2_PWM_HZ           (P2_SYSCLK_HZ / (2u * P2_TIM1_ARR))
#define P2_TICK_HZ          (P2_PWM_HZ * 2u / (P2_TIM1_RCR + 1u))

_Static_assert(P2_PWM_HZ == 50000u, "PWM must be 50 kHz");
_Static_assert(P2_TICK_HZ == 10000u, "control tick must be 10 kHz");

/* Duty -> CCR1 for PWM mode 2 in centre-aligned mode: PA8 is high while CNT >= CCR1 (around the
 * counter peak), so high time = 2 * (ARR - CCR1) / f_tim and duty D = (ARR - CCR1) / ARR.
 * CCR1 = ARR + 1 (> ARR) means PA8 never goes high; used for ZERO/STOP in addition to MOE = 0. */
#define P2_CCR_FROM_PERMILLE(pm)  (P2_TIM1_ARR - (P2_TIM1_ARR * (pm)) / 1000u)
#define P2_CCR_OFF                (P2_TIM1_ARR + 1u)
#define P2_CCR_D10                P2_CCR_FROM_PERMILLE(100u)   /* 1530: high 2.000 us */
#define P2_CCR_D50                P2_CCR_FROM_PERMILLE(500u)   /*  850: high 10.000 us */
#define P2_CCR_D80                P2_CCR_FROM_PERMILLE(800u)   /*  340: high 16.000 us */

_Static_assert(P2_CCR_D10 == 1530u && P2_CCR_D50 == 850u && P2_CCR_D80 == 340u, "duty table");
_Static_assert(P2_CCR_D80 >= P2_TIM1_ARR / 5u, "duty must never exceed 0.80 (CCR1 >= 340)");

#endif /* P2_BOARD_H */
