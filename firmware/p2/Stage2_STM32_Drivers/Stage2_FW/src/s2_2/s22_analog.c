/*
 * s22_analog.c - ADC1, VREF+ measurement, DAC3_CH1, OPAMP3 PGA x16, COMP1. See s22_hw.h.
 *
 * Routing (all verified, see s22_config.h for document references):
 *   PB0 (A3, ISENSE) -> OPAMP3 VINP0, PGA x16 -> PB1 (OPAMP3_VOUT, TP1 "IAMP")
 *   PB1 -> ADC1_IN12 (current) and COMP1_INP (INPSEL = 1)
 *   DAC3_CH1 (internal only) -> COMP1_INM (INMSEL = 100), code for 2.40 V = 1.5 A
 *   PA0 (A0, VSENSE) -> ADC1_IN1, PA1 (A1, VINSENSE) -> ADC1_IN2, VREFINT -> ADC1_IN18
 *
 * ADC: synchronous clock HCLK/4 = 42.5 MHz (CKMODE = 11, RM0440 §21.4.3: no RCC kernel clock
 * needed), 12-bit, single-ended, calibrated once. Regular group (software trigger) is used only
 * during initialization; the injected group is the 10 kHz control acquisition.
 */
#include "s22_config.h"
#include "s22_hw.h"
#include "s22_logic.h"
#include "stm32g4xx.h"

#define TIMEOUT_LOOPS   (200000u)

static bool wait_(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    for (uint32_t n = 0u; n < TIMEOUT_LOOPS; ++n) {
        if ((*reg & mask) == value) {
            return true;
        }
    }
    return false;
}

static void pin_analog_(GPIO_TypeDef *port, uint32_t pin)
{
    port->PUPDR &= ~(3u << (pin * 2u));
    port->MODER |= (3u << (pin * 2u));
}

static bool adc_init_(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN;
    (void)RCC->AHB2ENR;

    ADC12_COMMON->CCR = (S22_ADC_CKMODE_HCLK_DIV4 << ADC_CCR_CKMODE_Pos) | ADC_CCR_VREFEN;

    ADC1->CR = 0u;                        /* DEEPPWD = 0: leave deep power-down */
    ADC1->CR = ADC_CR_ADVREGEN;           /* regulator on */
    s22_delay_us(50u);                    /* t_ADCVREG_STUP <= 20 us (DS12288) */

    ADC1->DIFSEL = 0u;                    /* all channels single-ended */
    ADC1->CR = ADC_CR_ADVREGEN | ADC_CR_ADCAL;   /* ADCALDIF = 0: single-ended calibration */
    if (!wait_(&ADC1->CR, ADC_CR_ADCAL, 0u)) {
        return false;
    }
    s22_delay_us(1u);                     /* >= 4 ADC clocks before ADEN (RM0440 §21.4.9) */
    return true;
}

static bool adc_enable_(void)
{
    /* 12-bit, right aligned, single conversion, regular software trigger, injected queue off. */
    ADC1->CFGR = ADC_CFGR_JQDIS | ADC_CFGR_OVRMOD;
    ADC1->SMPR1 = (S22_ADC_SMP_24C5 << ADC_SMPR1_SMP1_Pos) | (S22_ADC_SMP_24C5 << ADC_SMPR1_SMP2_Pos);
    ADC1->SMPR2 = (S22_ADC_SMP_24C5 << ADC_SMPR2_SMP12_Pos) | (S22_ADC_SMP_640C5 << ADC_SMPR2_SMP18_Pos);
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR = ADC_CR_ADVREGEN | ADC_CR_ADEN;
    return wait_(&ADC1->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY);
}

static bool convert_(uint32_t channel, uint16_t *out)
{
    ADC1->SQR1 = channel << ADC_SQR1_SQ1_Pos;          /* L = 0: one conversion */
    ADC1->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    ADC1->CR = ADC_CR_ADVREGEN | ADC_CR_ADSTART;
    if (!wait_(&ADC1->ISR, ADC_ISR_EOC, ADC_ISR_EOC)) {
        return false;
    }
    *out = (uint16_t)(ADC1->DR & 0xFFFu);
    return true;
}

static bool average_(uint32_t channel, uint32_t n, float *avg)
{
    uint32_t sum = 0u;
    for (uint32_t i = 0u; i < n; ++i) {
        uint16_t v = 0u;
        if (!convert_(channel, &v)) {
            return false;
        }
        sum += v;
    }
    *avg = (float)sum / (float)n;
    return true;
}

static bool dac3_init_(uint32_t code)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_DAC3EN;
    (void)RCC->AHB2ENR;
    DAC3->CR = 0u;
    DAC3->MCR = (S22_DAC_HFSEL_160MHZ << DAC_MCR_HFSEL_Pos) |
                (S22_DAC_MODE_INTERNAL << DAC_MCR_MODE1_Pos);   /* written while EN1 = 0 */
    DAC3->DHR12R1 = code;
    DAC3->CR = DAC_CR_EN1;                                       /* TEN1 = 0: no trigger */
    if (!wait_(&DAC3->SR, DAC_SR_DAC1RDY, DAC_SR_DAC1RDY)) {
        return false;
    }
    DAC3->DHR12R1 = code;
    s22_delay_us(10u);                    /* t_WAKEUP <= 3.5 us (DS12288 Table 76) */
    return true;
}

static void opamp3_init_(void)
{
    /* Keep the factory offset trim loaded at reset (TRIMOFFSETP/N, USERTRIM = 0). */
    const uint32_t trim = OPAMP3->CSR & (OPAMP_CSR_TRIMOFFSETP_Msk | OPAMP_CSR_TRIMOFFSETN_Msk);
    OPAMP3->CSR = trim | (S22_OPAMP_VPSEL_VINP0_PB0 << OPAMP_CSR_VPSEL_Pos) |
                  (S22_OPAMP_VMSEL_PGA << OPAMP_CSR_VMSEL_Pos) |
                  (S22_OPAMP_PGA_X16 << OPAMP_CSR_PGGAIN_Pos);   /* OPAINTOEN = 0: out on PB1 */
    OPAMP3->CSR |= OPAMP_CSR_OPAMPxEN;
    s22_delay_us(10u);                    /* t_WAKEUP <= 3 us (DS12288 Table 80) */
}

static void comp1_init_(void)
{
    COMP1->CSR = (S22_COMP_INMSEL_DAC3_CH1 << COMP_CSR_INMSEL_Pos) |
                 (S22_COMP_INPSEL_PB1 << COMP_CSR_INPSEL_Pos) |
                 (S22_COMP_HYST_20MV << COMP_CSR_HYST_Pos);     /* POL = 0, no blanking */
    COMP1->CSR |= COMP_CSR_EN;
    s22_delay_us(10u);                    /* t_START <= 5 us (DS12288 Table 79) */
}

uint32_t s22_analog_init(s22_analog_info_t *info)
{
    info->vrefint_cal = *(const volatile uint16_t *)S22_VREFINT_CAL_ADDR;
    info->vrefint_avg = 0.0f;
    info->vrefp_v = 0.0f;
    info->dac_code = P2_HW_ADC_FULL_SCALE_COUNTS;
    info->iamp_avg_counts = 0.0f;

    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;          /* COMP and OPAMP registers (RM0440 §24.3.3) */
    (void)RCC->APB2ENR;
    pin_analog_(GPIOA, 0u);
    pin_analog_(GPIOA, 1u);
    pin_analog_(GPIOB, 0u);
    pin_analog_(GPIOB, 1u);

    if (!adc_init_()) {
        return S22_INIT_ERR_ADC_CAL;
    }
    if (!adc_enable_()) {
        return S22_INIT_ERR_ADC_RDY;
    }

    /* VREF+ from VREFINT (VREFEN set above, t_start_vrefint <= 12 us has elapsed). */
    if (!average_(S22_ADC_CH_VREFINT, S22_VREFINT_SAMPLES, &info->vrefint_avg)) {
        return S22_INIT_ERR_ADC_CONV;
    }
    info->vrefp_v = s22_vrefp_from_vrefint(info->vrefint_cal, info->vrefint_avg);
    if (!s22_vrefp_valid(info->vrefp_v)) {
        return S22_INIT_ERR_VREFP;
    }

    info->dac_code = s22_dac_code(S22_OC_TRIP_PIN_V, info->vrefp_v);
    if (!dac3_init_(info->dac_code)) {
        return S22_INIT_ERR_DAC;
    }
    opamp3_init_();
    comp1_init_();

    if (!average_(S22_ADC_CH_IAMP, S22_OFFSET_SAMPLES, &info->iamp_avg_counts)) {
        return S22_INIT_ERR_ADC_CONV;
    }
    return 0u;
}

bool s22_analog_measure_iamp(uint32_t n, float *avg_counts)
{
    return average_(S22_ADC_CH_IAMP, n, avg_counts);
}

void s22_analog_start_injected(void)
{
    ADC1->JSQR = (S22_ADC_JL_3_CONVERSIONS << ADC_JSQR_JL_Pos) |
                 (S22_ADC_JEXTSEL_TIM1_TRGO2 << ADC_JSQR_JEXTSEL_Pos) |
                 (S22_ADC_JEXTEN_RISING << ADC_JSQR_JEXTEN_Pos) |
                 (S22_ADC_CH_IAMP << ADC_JSQR_JSQ1_Pos) |
                 (S22_ADC_CH_VOUT << ADC_JSQR_JSQ2_Pos) |
                 (S22_ADC_CH_VIN << ADC_JSQR_JSQ3_Pos);      /* written with JADSTART = 0 */
    ADC1->ISR = ADC_ISR_JEOC | ADC_ISR_JEOS | ADC_ISR_JQOVF | ADC_ISR_EOC | ADC_ISR_EOS |
                ADC_ISR_OVR;
    ADC1->IER = ADC_IER_JEOSIE;
    NVIC_SetPriority(ADC1_2_IRQn, 0u);
    NVIC_ClearPendingIRQ(ADC1_2_IRQn);
    NVIC_EnableIRQ(ADC1_2_IRQn);
    ADC1->CR = ADC_CR_ADVREGEN | ADC_CR_JADSTART;           /* wait for TIM1 TRGO2 */
}

void s22_analog_read_injected(adc_raw_t *raw)
{
    raw->iout = (uint16_t)(ADC1->JDR1 & 0xFFFu);
    raw->vout = (uint16_t)(ADC1->JDR2 & 0xFFFu);
    raw->vin = (uint16_t)(ADC1->JDR3 & 0xFFFu);
}

bool s22_comp1_high(void)
{
    return (COMP1->CSR & COMP_CSR_VALUE) != 0u;
}
