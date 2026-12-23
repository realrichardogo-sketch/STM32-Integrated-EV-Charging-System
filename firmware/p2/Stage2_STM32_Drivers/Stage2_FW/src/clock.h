/*
 * clock.h - system clock set-up for S2-1.
 *
 * Source: HSI16 (internal 16 MHz RC). It needs no board component, so the firmware does not depend
 * on the unverified NUCLEO-G474RE HSE population (see docs/S2_1_BENCH_HANDOFF.md).
 *   HSI16 / M 4 = 4 MHz -> x N 85 = 340 MHz VCO -> / R 2 = 170 MHz SYSCLK, AHB = APB1 = APB2 = /1,
 *   so the TIM1 kernel clock is 170 MHz. Range 1 boost mode, flash latency 4 WS.
 */
#ifndef P2_CLOCK_H
#define P2_CLOCK_H

#include <stdbool.h>

/* Returns false if a step timed out (the caller then keeps PWM disabled). */
bool clock_init_hsi16_170mhz(void);

#endif /* P2_CLOCK_H */
