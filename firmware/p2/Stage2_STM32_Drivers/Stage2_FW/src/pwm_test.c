/*
 * pwm_test.c - TIM1 CH1 (PA8) centre-aligned PWM, PB5 marker per update event. See pwm_test.h.
 *
 * TIM1 configuration (register names from the vendored CMSIS header):
 *   CR1   CMS = 01 (centre-aligned mode 1), ARPE = 1, CEN = 1 last
 *   PSC   0          ARR 1700        RCR 9 (written before the counter starts, then UG)
 *   CCMR1 OC1M = 0111 (PWM mode 2), OC1PE = 1 (CCR1 preload, transfer at update events)
 *   CCER  CC1E = 1, CC1P = 0 (active high)
 *   CR2   OIS1 = 0 (idle level low)
 *   BDTR  OSSI = 1 (with MOE = 0 the timer keeps driving OC1 at its idle level), MOE = 0 at
 *         start; BKE = 0 (break integration is out of scope for S2-1), DTG = 0, LOCK = 0
 *   DIER  UIE = 1 -> TIM1_UP_TIM16_IRQn at each update event (10 kHz)
 *   DBGMCU APB2FZ.DBG_TIM1_STOP = 1 (counter frozen while the core is halted). Whether this also
 *         forces PA8 low on this board is NOT assumed; see docs/S2_1_BENCH_HANDOFF.md.
 * Only the main context writes BDTR and CCR1; the ISR only clears UIF, pulses PB5 and counts.
 */
#include "pwm_test.h"

#include "board.h"
#include "stm32g4xx.h"

#define PA8_PIN   (8u)
#define PB5_PIN   (5u)
#define AF6_TIM1  (6u)

static volatile uint32_t s_ticks;
static volatile pwm_test_mode_t s_mode = PWM_TEST_STOP;

void TIM1_UP_TIM16_IRQHandler(void);

void TIM1_UP_TIM16_IRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_UIF) != 0u) {
        TIM1->SR = ~TIM_SR_UIF;          /* rc_w0: clear only UIF */
        GPIOB->BSRR = (1u << PB5_PIN);   /* marker high */
        ++s_ticks;
        for (volatile uint32_t n = 0u; n < 16u; ++n) {   /* stretch to roughly 0.5-1 us */
        }
        GPIOB->BSRR = (1u << (PB5_PIN + 16u));   /* marker low */
        __DSB();                         /* UIF clear completes before exception return */
    }
}

void pwm_test_emergency_off(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;
}

void pwm_test_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;

    /* PB5 marker: push-pull output, low, very high speed. */
    GPIOB->BSRR = (1u << (PB5_PIN + 16u));
    GPIOB->OSPEEDR |= (3u << (PB5_PIN * 2u));
    GPIOB->MODER = (GPIOB->MODER & ~(3u << (PB5_PIN * 2u))) | (1u << (PB5_PIN * 2u));

    /* PA8 stays in its reset (analog) mode until TIM1 drives the idle level; weak internal
     * pull-down meanwhile. */
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << (PA8_PIN * 2u))) | (2u << (PA8_PIN * 2u));

    /* TIM1, counter stopped. */
    TIM1->CR1 = 0u;
    TIM1->BDTR = TIM_BDTR_OSSI;          /* MOE = 0, BKE = 0, LOCK = 0, DTG = 0 */
    TIM1->CR2 = 0u;                      /* OIS1 = 0 */
    TIM1->PSC = 0u;
    TIM1->ARR = P2_TIM1_ARR;
    TIM1->RCR = P2_TIM1_RCR;             /* before the counter starts (S2-0: update on underflow) */
    TIM1->CCR1 = P2_CCR_OFF;
    TIM1->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_0 | TIM_CCMR1_OC1PE;
    TIM1->CCER = TIM_CCER_CC1E;          /* CC1P = 0 */
    TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_ARPE;
    TIM1->EGR = TIM_EGR_UG;              /* load PSC/ARR/RCR/CCR1 preloads */
    TIM1->SR = 0u;

    DBGMCU->APB2FZ |= DBGMCU_APB2FZ_DBG_TIM1_STOP;

    TIM1->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 1u);
    NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);
    TIM1->CR1 |= TIM_CR1_CEN;

    /* Hand PA8 to TIM1 (AF6): from here the timer drives OC1 = OIS1 = low (MOE = 0, OSSI = 1). */
    GPIOA->OSPEEDR |= (3u << (PA8_PIN * 2u));
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~GPIO_AFRH_AFSEL8_Msk) | (AF6_TIM1 << GPIO_AFRH_AFSEL8_Pos);
    GPIOA->MODER = (GPIOA->MODER & ~(3u << (PA8_PIN * 2u))) | (2u << (PA8_PIN * 2u));

    s_mode = PWM_TEST_STOP;
}

static void output_off_(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;         /* immediate */
    TIM1->CCR1 = P2_CCR_OFF;             /* and no pulse even if MOE were set */
}

static void output_duty_(uint32_t ccr)
{
    TIM1->CCR1 = ccr;                    /* preload */
    if ((TIM1->BDTR & TIM_BDTR_MOE) == 0u) {
        const uint32_t t0 = s_ticks;     /* wait for the update event that loads CCR1 */
        for (uint32_t n = 0u; n < 2000000u && s_ticks == t0; ++n) {
        }
        if (s_ticks != t0) {
            TIM1->BDTR |= TIM_BDTR_MOE;
        }
    }
}

bool pwm_test_enable(void)
{
    if (s_mode != PWM_TEST_STOP) {
        return false;
    }
    output_duty_(P2_CCR_D50);
    s_mode = PWM_TEST_D50;
    return true;
}

bool pwm_test_select(pwm_test_mode_t mode)
{
    if (s_mode == PWM_TEST_STOP) {
        return false;                    /* explicit test enable required first */
    }
    switch (mode) {
    case PWM_TEST_ZERO: output_off_(); break;
    case PWM_TEST_D10:  output_duty_(P2_CCR_D10); break;
    case PWM_TEST_D50:  output_duty_(P2_CCR_D50); break;
    case PWM_TEST_D80:  output_duty_(P2_CCR_D80); break;
    case PWM_TEST_STOP:
    default:            return false;
    }
    s_mode = mode;
    return true;
}

void pwm_test_stop(void)
{
    output_off_();
    s_mode = PWM_TEST_STOP;
}

pwm_test_mode_t pwm_test_mode(void)
{
    return s_mode;
}

bool pwm_test_output_enabled(void)
{
    return (TIM1->BDTR & TIM_BDTR_MOE) != 0u;
}

uint32_t pwm_test_ticks(void)
{
    return s_ticks;
}
