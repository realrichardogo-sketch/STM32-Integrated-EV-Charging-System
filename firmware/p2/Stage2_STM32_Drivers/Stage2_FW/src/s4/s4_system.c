/*
 * s4_system.c - Stage 4 SystemInit: drive PA8 low as the first action after reset, then run the
 *               unmodified ST SystemInit (FPU access).
 *
 * The vendor startup (startup_stm32g474xx.s, unchanged) calls SystemInit before it copies .data
 * and clears .bss. For the Stage 4 targets only, the vendored system_stm32g4xx.c (unchanged) is
 * compiled with -DSystemInit=p2_vendor_SystemInit (CMake library st_device_s4), so this function
 * is the one the startup calls.
 *
 * Why (DEFECT-S2-001 mitigation, firmware side only): S2-1 / S2-2 / S2-CL leave PA8 in its reset
 * state (analog, undriven; held low only by R4 10 kOhm on the Buck PCB or the 10 kOhm bench
 * pull-down) from reset release until TIM1 takes the pin after the clock and analog
 * initialization, i.e. for milliseconds. Intermittent PA8 high samples were observed in that
 * window (root cause unresolved; pickup on the undriven pin is one unconfirmed explanation).
 * Here PA8 becomes a push-pull output driving LOW (Q1 off) within microseconds of reset release,
 * and stays actively low until s22_pwm_init() hands it to TIM1 with MOE = 0 / OSSI = 1 (TIM1 then
 * drives the idle level, low): MODER 01 -> 10 in one write, both states low.
 *
 * Limits: during NRST low and the reset sequence before this code runs, PA8 is still in its
 * hardware reset state; only R4 holds it. This change can only shorten the undriven window; it
 * does not prove the electrical behaviour of PA8 or Q1 (bench test R1 - R3 decides).
 *
 * Runs before .data / .bss initialization: no global variables may be used here.
 */
#include "stm32g4xx.h"

/* SystemInit is declared by system_stm32g4xx.h (via stm32g4xx.h). */
void p2_vendor_SystemInit(void);   /* ST SystemInit, renamed at compile time (st_device_s4) */

#define PA8_PIN (8u)

void SystemInit(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    (void)RCC->AHB2ENR;                                              /* clock enable delay  */
    GPIOA->BSRR = (1u << (PA8_PIN + 16u));                           /* ODR8 = 0 first      */
    GPIOA->OTYPER &= ~(1u << PA8_PIN);                               /* push-pull           */
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << (PA8_PIN * 2u))) | (2u << (PA8_PIN * 2u));   /* PD */
    GPIOA->MODER = (GPIOA->MODER & ~(3u << (PA8_PIN * 2u))) | (1u << (PA8_PIN * 2u)); /* out */
    p2_vendor_SystemInit();
}
