/*
 * main.h - Project 3 replacement of the Project 1 CubeMX Core/Inc/main.h.
 *
 * Included by the unchanged Project 1 files Core/Src/fdcan.c and Core/Src/stm32g4xx_hal_msp.c
 * (through cube/fdcan.h, a verbatim copy). Differences to the CubeMX file: no Nucleo BSP include
 * (PA5 / PC13 belong to Project 2: LD2 status and B1 stop), and the SystemClock_Config prototype.
 */
#ifndef P3_MAIN_H
#define P3_MAIN_H

#include "stm32g4xx_hal.h"

void Error_Handler(void);       /* main_p3.c: s22_safe_halt (PWM off, no automatic restart) */
void SystemClock_Config(void);  /* p3_hal_glue.c: Project 1 clock tree (HSE 24 MHz -> 170 MHz) */

#endif /* P3_MAIN_H */
