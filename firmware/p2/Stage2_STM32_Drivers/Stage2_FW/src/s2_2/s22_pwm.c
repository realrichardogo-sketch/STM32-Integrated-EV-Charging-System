/*
 * s22_pwm.c - TIM1 CH1 (PA8) centre-aligned 50 kHz PWM with COMP1 hardware break. See s22_hw.h.
 *
 * Timer base, output mode and PA8 hand-over are identical to S2-1 (pwm_test.c, unchanged):
 *   CR1 CMS = 01, ARPE = 1; PSC 0, ARR 1700, RCR 9 (update every 100 us); CCMR1 PWM mode 2 with
 *   CCR1 preload; CCER CC1E = 1, CC1P = 0; CR2 OIS1 = 0; PA8 high = Q1 on (TC4426 inverting,
 *   P-MOSFET); DBGMCU DBG_TIM1_STOP = 1.
 * Added in S2-2 (RM0440 §29.3.18, §29.6.20 TIMx_BDTR, §29.6.27 TIMx_AF1, Table 269):
 *   AF1    BKCMP1E = 1 (tim_brk_cmp1 = comp1_out), BKCMP1P = 0, BKINE = 0 (reset value 1)
 *   BDTR   BKE = 1, BKP = 1 (active high), BKF = 0 (asynchronous), BKBID = 0, AOE = 0 (MOE is
 *          never re-set by hardware: latched safe-OFF), OSSI = 1 (PA8 driven to OIS1 = low while
 *          MOE = 0), MOE = 0, LOCK = 00.
 *          The first BDTR write after reset freezes the LOCK field (RM0440 BDTR.LOCK note), so all
 *          break fields are written in that first write. LOCK stays 00 during bring-up (S2-0).
 *   CR2    MMS2 = 0010: TRGO2 = update event -> ADC1 injected trigger.
 *   SYSCFG_CFGR2.CLL = 1: Cortex-M4 LOCKUP also drives the TIM1 break (system break input).
 * Break response (RM0440 §29.3.18): MOE cleared asynchronously, also without clock; BIF set; the
 * break input is level sensitive: MOE cannot be set and BIF cannot be cleared while COMP1 is high.
 */
#include "board.h"
#include "s22_config.h"
#include "s22_hw.h"
#include "stm32g4xx.h"

#define PA8_PIN   (8u)
#define AF6_TIM1  (6u)

void s22_pwm_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;

    SYSCFG->CFGR2 |= SYSCFG_CFGR2_CLL;

    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << (PA8_PIN * 2u))) | (2u << (PA8_PIN * 2u));

    TIM1->CR1 = 0u;
    TIM1->AF1 = TIM1_AF1_BKCMP1E;                         /* BKINE = 0, BKCMP1P = 0 */
    TIM1->BDTR = TIM_BDTR_OSSI | TIM_BDTR_BKE | TIM_BDTR_BKP;   /* first write: LOCK = 00 */
    TIM1->CR2 = S22_TIM1_MMS2_UPDATE << TIM_CR2_MMS2_Pos;  /* OIS1 = 0 */
    TIM1->PSC = 0u;
    TIM1->ARR = P2_TIM1_ARR;
    TIM1->RCR = P2_TIM1_RCR;
    TIM1->CCR1 = P2_CCR_OFF;
    TIM1->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_0 | TIM_CCMR1_OC1PE;
    TIM1->CCER = TIM_CCER_CC1E;
    TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_ARPE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0u;                                         /* BIF stays set if COMP1 is high */

    DBGMCU->APB2FZ |= DBGMCU_APB2FZ_DBG_TIM1_STOP;

    TIM1->DIER = 0u;
    TIM1->CR1 |= TIM_CR1_CEN;

    /* Hand PA8 to TIM1: from here the timer drives OC1 = OIS1 = low (MOE = 0, OSSI = 1). */
    GPIOA->OSPEEDR |= (3u << (PA8_PIN * 2u));
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~GPIO_AFRH_AFSEL8_Msk) | (AF6_TIM1 << GPIO_AFRH_AFSEL8_Pos);
    GPIOA->MODER = (GPIOA->MODER & ~(3u << (PA8_PIN * 2u))) | (2u << (PA8_PIN * 2u));
}

void s22_pwm_set_ccr(uint32_t ccr)
{
    TIM1->CCR1 = ccr;
}

/* MOE read-back after a 0 -> 1 write (RM0440 §29.3.18): the write acts on the asynchronous MOE
 * signal, the BDTR read returns the resynchronized copy, so MOE may still read 0 right after the
 * write. MOE is written once, then BDTR is polled a bounded number of times. Fail closed: if a
 * break (BIF or COMP1) appears, or MOE does not read back in time, MOE is cleared again. */
#define MOE_READBACK_POLLS (16u)

bool s22_pwm_output_on(void)
{
    if (((TIM1->SR & TIM_SR_BIF) != 0u) || s22_comp1_high()) {
        return false;
    }
    TIM1->BDTR |= TIM_BDTR_MOE;                            /* the only MOE = 1 write */
    for (uint32_t n = 0u; n < MOE_READBACK_POLLS; ++n) {
        if (((TIM1->SR & TIM_SR_BIF) != 0u) || s22_comp1_high()) {
            break;
        }
        if ((TIM1->BDTR & TIM_BDTR_MOE) != 0u) {
            return true;
        }
    }
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    return false;
}

void s22_pwm_output_off(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->CCR1 = P2_CCR_OFF;
}

void s22_pwm_emergency_off(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;
}

bool s22_pwm_moe(void)
{
    return (TIM1->BDTR & TIM_BDTR_MOE) != 0u;
}

bool s22_pwm_bif(void)
{
    return (TIM1->SR & TIM_SR_BIF) != 0u;
}

bool s22_pwm_try_clear_bif(void)
{
    if (!s22_comp1_high()) {
        TIM1->SR = ~TIM_SR_BIF;                            /* rc_w0: clears only BIF */
    }
    return (TIM1->SR & TIM_SR_BIF) == 0u;
}
