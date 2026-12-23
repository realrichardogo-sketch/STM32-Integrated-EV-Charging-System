/*
 * s22_time.c - DWT cycle counter time base (170 MHz core clock). See s22_hw.h.
 */
#include "board.h"
#include "s22_hw.h"
#include "stm32g4xx.h"

#define CYCLES_PER_US (P2_SYSCLK_HZ / 1000000u)

void s22_time_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t s22_cycles(void)
{
    return DWT->CYCCNT;
}

void s22_delay_us(uint32_t us)
{
    const uint32_t t0 = DWT->CYCCNT;
    const uint32_t n = us * CYCLES_PER_US;
    while ((DWT->CYCCNT - t0) < n) {
    }
}
