/*
 * clock.c - HSI16 -> PLL -> 170 MHz (see clock.h). Register-level, CMSIS names from the vendored
 * STM32CubeG4 1.6.3 headers. Sequence follows the ST HAL order for range 1 boost:
 * boost mode -> flash latency -> PLL on -> AHB /2 -> switch to PLL -> wait >= 1 us -> AHB /1.
 */
#include "clock.h"

#include <stdint.h>

#include "board.h"
#include "stm32g4xx.h"

#define TIMEOUT_LOOPS (1000000u)

static bool wait_set_(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    for (uint32_t n = 0u; n < TIMEOUT_LOOPS; ++n) {
        if ((*reg & mask) == value) {
            return true;
        }
    }
    return false;
}

bool clock_init_hsi16_170mhz(void)
{
    /* HSI16 is the reset system clock; make sure it is on and ready. */
    RCC->CR |= RCC_CR_HSION;
    if (!wait_set_(&RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY)) {
        return false;
    }

    /* Range 1 boost mode (R1MODE = 0). VOS is range 1 after reset. */
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR5 &= ~PWR_CR5_R1MODE;
    if (!wait_set_(&PWR->SR2, PWR_SR2_VOSF, 0u)) {
        return false;
    }

    /* Flash: 4 wait states for 170 MHz in boost mode, prefetch and caches on. */
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_4WS | FLASH_ACR_PRFTEN |
                 FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    if (!wait_set_(&FLASH->ACR, FLASH_ACR_LATENCY, FLASH_ACR_LATENCY_4WS)) {
        return false;
    }

    /* PLL: source HSI16, M = 4 (field M-1 = 3), N = 85, R = /2 (field 00), R output enabled. */
    RCC->CR &= ~RCC_CR_PLLON;
    if (!wait_set_(&RCC->CR, RCC_CR_PLLRDY, 0u)) {
        return false;
    }
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI | (3u << RCC_PLLCFGR_PLLM_Pos) |
                   (85u << RCC_PLLCFGR_PLLN_Pos) | (0u << RCC_PLLCFGR_PLLR_Pos) | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    if (!wait_set_(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) {
        return false;
    }

    /* AHB /2 during the switch above 80 MHz, then switch SYSCLK to the PLL. APB1/APB2 /1. */
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2 | RCC_CFGR_SW)) |
                RCC_CFGR_HPRE_DIV2 | RCC_CFGR_SW_PLL;
    if (!wait_set_(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL)) {
        return false;
    }
    for (volatile uint32_t n = 0u; n < 200u; ++n) {   /* >= 1 us at 85 MHz HCLK */
    }
    RCC->CFGR &= ~RCC_CFGR_HPRE;                         /* AHB /1 -> 170 MHz */

    SystemCoreClockUpdate();
    return SystemCoreClock == P2_SYSCLK_HZ;
}
