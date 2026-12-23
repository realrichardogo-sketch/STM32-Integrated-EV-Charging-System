/*
 * p3_uart.h - USART2 (PA2 TX / PA3 RX, AF7, ST-LINK V3 virtual COM port) diagnostic driver.
 * 115200 baud, 8N1, PCLK1 = 170 MHz. Register level (the HAL UART module is not used).
 *
 * Interrupt driven (USART2_IRQn, priority P3_UART_IRQ_PRIO, below the control ISR and FDCAN):
 *   RX: every received byte goes into a bounded ring (overflow counted, byte dropped);
 *   TX: p3_uart_write() copies a complete line into the TX ring or refuses it (no partial line,
 *       never waits); the TXE interrupt drains the ring.
 * Single producer / single consumer per ring (ISR <-> foreground); no locks, no allocation.
 */
#ifndef P3_UART_H
#define P3_UART_H

#include <stdbool.h>
#include <stdint.h>

#define P3_UART_BAUD      (115200u)
#define P3_UART_IRQ_PRIO  (6u)
#define P3_UART_RX_SIZE   (256u)     /* power of two */
#define P3_UART_TX_SIZE   (2048u)    /* power of two */

void p3_uart_init(void);
bool p3_uart_write(const char *s, uint32_t len);   /* all or nothing */
bool p3_uart_read(uint8_t *c);
void p3_uart_counters(uint32_t *rx_overflow, uint32_t *rx_errors, uint32_t *tx_drops);
void USART2_IRQHandler(void);

#endif /* P3_UART_H */
