# Resource map - p3_fw.elf on NUCLEO-G474RE

## Pins

| Pin | Function | Owner | Configured by |
|---|---|---|---|
| PA8 | TIM1_CH1 PWM (Q1 via TC4426), driven low from SystemInit until TIM1 | P2 | `s4_system.c`, `s22_pwm_init` |
| PA0 / PA1 | ADC12_IN1 VOUT / ADC12_IN2 VIN | P2 | `s22_analog_init` |
| PB0 / PB1 | OPAMP3 VINP (shunt) / OPAMP3 out = ADC1_IN12 = COMP1 INP | P2 | `s22_analog_init` |
| PB5 | control-ISR timing marker | P2 | `io_init_` |
| PA5 | LD2 (on = MOE, 1 Hz = FAULT, 4 Hz = init error / ISR stall) | P2 | `io_init_` |
| PC13 | B1 user button = STOP (polled, debounced) | P2 | `io_init_` |
| PA11 / PA12 | FDCAN1 RX / TX (AF9), to the external transceiver | P1 | `HAL_FDCAN_MspInit` (P1 `fdcan.c`) |
| PA2 / PA3 | USART2 TX / RX (AF7), ST-LINK V3 VCP | P3 | `p3_uart_init` |
| PF0 / PF1 | HSE 24 MHz (on-board) | P1 | `SystemClock_Config` |
| PA13 / PA14 | SWD | debug | reset default |

Removed from the Project 1 application: `BSP_LED_Init` (PA5) and `BSP_PB_Init` (PC13 EXTI).

## Peripherals and clocks

| Resource | Setting |
|---|---|
| SYSCLK / HCLK / PCLK1 / PCLK2 | 170 MHz from HSE 24 MHz (PLL M=6 N=85 R=2), range 1 boost, flash 4 WS, prefetch + I/D cache |
| FDCAN1 | kernel PCLK1 170 MHz, classic, prescaler 40, seg1 14, seg2 2, SJW 2 -> 250 kbit/s, sample point 88.2 %, extended filter (own 0x56 / peer 0xF4), auto retransmission |
| USART2 | PCLK1, BRR 1476 (115176 Bd, -0.02 %), 8N1, RXNE/TXE interrupts, overrun counted |
| TIM1 | centre-aligned 50 kHz, RCR 9 -> update/TRGO2 10 kHz, break from COMP1 (AOE=0), MOE only by the ISR |
| ADC1 | injected IAMP/VOUT/VIN on TIM1 TRGO2, HCLK/4, JEOS interrupt |
| OPAMP3 PGA x16, DAC3_CH1 (1.5 A threshold), COMP1 | P2 unchanged |
| IWDG | LSI/8, reload 200 (~50 ms), refreshed by the foreground loop, frozen in debug halt |
| DWT CYCCNT | P2 time base (cycles) |
| SysTick | 1 kHz HAL tick (`HAL_GetTick` = Project 1 protocol time) |
| DMA, EXTI, other timers | not used |

## NVIC (group 4: 4 preemption bits, 0 = most urgent) - verified at start-up from the registers

| IRQ | Priority | Handler | Check |
|---|---|---|---|
| ADC1_2 (18) | 0 | `ADC1_2_IRQHandler` (CCM SRAM) | after `s22_analog_start_injected`: prio 0 and enabled, else `s22_safe_halt` |
| SysTick (-1) | 4 | `SysTick_Handler` -> `HAL_IncTick` | before PWM init: must be 4 |
| FDCAN1_IT0 (21) | 5 | `HAL_FDCAN_IRQHandler` -> P1 port callbacks | before PWM init: 5 and enabled |
| USART2 (38) | 6 | `USART2_IRQHandler` | before PWM init: 6 and enabled |
| FDCAN1_IT1 (22), EXTI15_10 (40), all others | - | `p2_unexpected_irq` -> `s22_safe_halt` | must be disabled; vector = safe alias (inspection V03/V04) |

A failed pre-PWM check sets `init_err` bit 11 (converter never configured). Values readable with
`NVIC` / `STATUS` (`nvic_ok`). The ADC ISR preempts everything; SysTick is delayed by at most one
control-ISR run (<= 2566 cycles = 15 us measured on S5-05 [R]).

## Memory (inspection M01-M03, K01)

| Region | Use |
|---|---|
| Flash 512 KiB | 55 060 B (10.5 %) incl. the CCM load image |
| SRAM1+SRAM2 96 KiB (0x20000000-0x20017FFF) | .data+.bss 9 096 B; heap 512 B + minimum stack 4 KiB reserved; MSP 0x20018000; 89 208 B between `_ebss` and MSP |
| CCM SRAM 32 KiB (0x10000000) | 10 024 B control-ISR call tree, copied by the S5-03C constructor, pages write-protected (SYSCFG_SWPR) |
| Static stack bound | main 932 B + ADC 484 + FDCAN 144 + USART 8 + SysTick 0 + 4 FPU exception frames = 1 984 B (indirect calls resolved by hand); runtime watermark `STATUS stack_free` |
