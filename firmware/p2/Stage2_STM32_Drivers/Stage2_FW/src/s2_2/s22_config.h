/*
 * s22_config.h - S2-2 constants: peripheral routing codes (verified against ST documents), the
 * hardware overcurrent threshold and the analog-reference acceptance window.
 *
 * Pure C11 (no CMSIS): shared by the firmware and the host tests.
 *
 * Document set used for every routing code below (downloaded from st.com, 2026-12-07):
 *   RM0440 Rev 9   STM32G4 reference manual
 *   DS12288 Rev 6  STM32G474xB/xC/xE datasheet
 *   UM2505 Rev 7   STM32G4 Nucleo-64 user manual (MB1367)
 *   MB1367 C-04    NUCLEO-G474RE schematic
 * Cross-checked against ST's STM32CubeG4 LL driver headers (stm32g4xx_ll_{adc,comp,opamp,dac}.h).
 */
#ifndef P2_S22_CONFIG_H
#define P2_S22_CONFIG_H

#include "board.h"    /* S2-1: P2_TIM1_ARR, P2_CCR_OFF, timing static asserts */
#include "config.h"   /* Stage 1 (frozen): P2_HW_*, P2_CFG_* */

/* ---- ADC1 channels (DS12288 Table 12; RM0440 Table 204; DS12288 §3.18.2) ------------------ */
#define S22_ADC_CH_VOUT          (1u)    /* PA0 = ADC12_IN1   (Nucleo A0, J3.2 VSENSE)            */
#define S22_ADC_CH_VIN           (2u)    /* PA1 = ADC12_IN2   (Nucleo A1, J3.3 VINSENSE)          */
#define S22_ADC_CH_IAMP          (12u)   /* PB1 = ADC1_IN12 = OPAMP3_VOUT (OPAINTOEN = 0)         */
#define S22_ADC_CH_VREFINT       (18u)   /* VREFINT = ADC1_IN18                                    */

/* Injected sequence, triggered by TIM1 TRGO2 (RM0440 Table 167: JEXTSEL 01000 = tim1_trgo2). */
#define S22_ADC_JEXTSEL_TIM1_TRGO2 (8u)
#define S22_ADC_JEXTEN_RISING      (1u)  /* RM0440 ADC_JSQR.JEXTEN = 01                           */
#define S22_ADC_JL_3_CONVERSIONS   (2u)  /* JL = number of conversions - 1                        */
/* Ranks: JDR1 = current, JDR2 = output voltage, JDR3 = input voltage (S2-0 plan; M2/M3).       */

/* Sampling time codes (RM0440 ADC_SMPRx: 011 = 24.5 cycles, 111 = 640.5 cycles). */
#define S22_ADC_SMP_24C5         (3u)    /* 0.58 us at 42.5 MHz                                    */
#define S22_ADC_SMP_640C5        (7u)    /* 15.1 us at 42.5 MHz >= 4 us t_S_vrefint (DS12288 T20) */
#define S22_ADC_CKMODE_HCLK_DIV4 (3u)    /* 170 MHz / 4 = 42.5 MHz <= 60 MHz (DS12288)            */

/* TIM1 TRGO2 = update event (RM0440 TIM1_CR2.MMS2 = 0010). */
#define S22_TIM1_MMS2_UPDATE     (2u)

/* ---- OPAMP3 (RM0440 Table 204, OPAMPx_CSR) ------------------------------------------------- */
#define S22_OPAMP_VPSEL_VINP0_PB0 (0u)   /* VP_SEL 00: VINP0 = PB0 (Nucleo A3, J3.4 ISENSE)       */
#define S22_OPAMP_VMSEL_PGA      (2u)    /* VM_SEL 10: internal feedback resistors (PGA mode)     */
#define S22_OPAMP_PGA_X16        (3u)    /* PGA_GAIN 00011: non-inverting x16, no VINM pin used   */

/* ---- DAC3 channel 1 -> COMP1_INM (RM0440 Tables 183, 191, 200; DAC_MCR) --------------------- */
#define S22_DAC_MODE_INTERNAL    (3u)    /* MODE1 011: on-chip peripherals, buffer off (DAC3 has  */
                                         /* no buffer and no GPIO, RM0440 Table 183)              */
#define S22_DAC_HFSEL_160MHZ     (2u)    /* HFSEL 10: AHB >= 160 MHz (RM0440 Table 191)            */

/* ---- COMP1 (RM0440 Tables 199/200, COMP_C1CSR) ---------------------------------------------- */
#define S22_COMP_INPSEL_PB1      (1u)    /* INPSEL 1: PB1 (= OPAMP3 output). INPSEL 0 would be PA1 */
                                         /* (VINSENSE) - wrong signal.                            */
#define S22_COMP_INMSEL_DAC3_CH1 (4u)    /* INMSEL 100: DAC3_CH1                                   */
#define S22_COMP_HYST_20MV       (2u)    /* HYST 010: 20 mV nominal (7..32 mV, DS12288 Table 79)   */
/* POL = 0 (non-inverted): COMP1 output high while I > threshold. BLANKSEL = 000 (no blanking). */

/* TIM1 break: tim_brk_cmp1 = comp1_out (RM0440 Table 269). BKP = 1 (active high) and
 * BKCMP1P = 0 (not inverted) -> break while COMP1 output is high (RM0440 TIMx_AF1, TIMx_BDTR).
 * BKINE = 0: the TIM1_BKIN pin input (reset value 1) is disabled.                              */

/* ---- Hardware overcurrent threshold ---------------------------------------------------------- */
#define S22_OC_TRIP_PIN_V        (P2_HW_OC_HW_TRIP_A * P2_HW_ISENSE_GAIN_V_PER_A)   /* 2.40 V    */

/* ---- Analog reference (VREF+) ---------------------------------------------------------------- */
/* UM2505 Rev 7 §7.6.3 / Table 12: VREF+ = TL1431 reference, 3.25 V by default (JP8 [1-2], SB14
 * OFF), NOT 3.3 V. VREF+ is measured at start-up from VREFINT and its factory calibration value
 * (DS12288 §3.18.2: VREFINT_CAL at 0x1FFF75AA, acquired at VREF+ = 3.0 V).
 * Window: lower bound keeps the VIN full scale (VREF+ / 0.2326) above the 13.5 V input OV
 * threshold with margin; upper bound is VDD (3.3 V) plus tolerance.                            */
#define S22_VREFINT_CAL_ADDR     (0x1FFF75AAu)
#define S22_VREFINT_CAL_VREF_V   (3.0f)
#define S22_VREFINT_CAL_MIN      (1500u)  /* plausibility of the factory value (nominal 1654)     */
#define S22_VREFINT_CAL_MAX      (1800u)
#define S22_VREFP_MIN_V          (3.15f)
#define S22_VREFP_MAX_V          (3.40f)

#define S22_VREFINT_SAMPLES      (32u)
#define S22_OFFSET_SAMPLES       (64u)

#endif /* P2_S22_CONFIG_H */
