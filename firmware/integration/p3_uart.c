/* p3_uart.c - see p3_uart.h */
#include "p3_uart.h"

#include "stm32g4xx.h"

#define PCLK1_HZ (170000000u)
#define TX_PIN   (2u)    /* PA2 */
#define RX_PIN   (3u)    /* PA3 */
#define AF7      (7u)

_Static_assert((P3_UART_RX_SIZE & (P3_UART_RX_SIZE - 1u)) == 0u, "RX ring size");
_Static_assert((P3_UART_TX_SIZE & (P3_UART_TX_SIZE - 1u)) == 0u, "TX ring size");

static uint8_t s_rx[P3_UART_RX_SIZE];
static uint8_t s_tx[P3_UART_TX_SIZE];
static volatile uint32_t s_rx_head;   /* ISR writes  */
static volatile uint32_t s_rx_tail;   /* main writes */
static volatile uint32_t s_tx_head;   /* main writes */
static volatile uint32_t s_tx_tail;   /* ISR writes  */
static volatile uint32_t s_rx_overflow;
static volatile uint32_t s_rx_errors;
static uint32_t s_tx_drops;

void p3_uart_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    (void)RCC->APB1ENR1;
    RCC->CCIPR &= ~RCC_CCIPR_USART2SEL;                         /* 00 = PCLK1 */
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~((0xFu << (TX_PIN * 4u)) | (0xFu << (RX_PIN * 4u)))) |
                    (AF7 << (TX_PIN * 4u)) | (AF7 << (RX_PIN * 4u));
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << (RX_PIN * 2u))) | (1u << (RX_PIN * 2u));   /* RX pull-up */
    GPIOA->MODER = (GPIOA->MODER & ~((3u << (TX_PIN * 2u)) | (3u << (RX_PIN * 2u)))) |
                   (2u << (TX_PIN * 2u)) | (2u << (RX_PIN * 2u));
    USART2->CR1 = 0u;
    USART2->BRR = (PCLK1_HZ + (P3_UART_BAUD / 2u)) / P3_UART_BAUD;   /* 1476 -> 115176 Bd, -0.02 % */
    USART2->CR2 = 0u;
    USART2->CR3 = USART_CR3_OVRDIS;                             /* overrun: keep receiving, count */
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_UE;
    NVIC_SetPriority(USART2_IRQn, P3_UART_IRQ_PRIO);
    NVIC_ClearPendingIRQ(USART2_IRQn);
    NVIC_EnableIRQ(USART2_IRQn);
}

void USART2_IRQHandler(void)
{
    const uint32_t isr = USART2->ISR;
    if ((isr & (USART_ISR_FE | USART_ISR_NE | USART_ISR_PE | USART_ISR_ORE)) != 0u) {
        USART2->ICR = USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF | USART_ICR_ORECF;
        s_rx_errors = s_rx_errors + 1u;
    }
    if ((isr & USART_ISR_RXNE_RXFNE) != 0u) {
        const uint8_t c = (uint8_t)(USART2->RDR & 0xFFu);
        const uint32_t h = s_rx_head;
        if ((h - s_rx_tail) < P3_UART_RX_SIZE) {
            s_rx[h & (P3_UART_RX_SIZE - 1u)] = c;
            __DMB();
            s_rx_head = h + 1u;
        } else {
            s_rx_overflow = s_rx_overflow + 1u;
        }
    }
    if (((USART2->CR1 & USART_CR1_TXEIE_TXFNFIE) != 0u) && ((isr & USART_ISR_TXE_TXFNF) != 0u)) {
        const uint32_t t = s_tx_tail;
        if (t != s_tx_head) {
            USART2->TDR = s_tx[t & (P3_UART_TX_SIZE - 1u)];
            s_tx_tail = t + 1u;
        } else {
            USART2->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
        }
    }
}

bool p3_uart_write(const char *s, uint32_t len)
{
    const uint32_t h = s_tx_head;
    const uint32_t used = h - s_tx_tail;
    if ((len > P3_UART_TX_SIZE) || ((P3_UART_TX_SIZE - used) < len)) {
        s_tx_drops++;
        return false;
    }
    for (uint32_t i = 0u; i < len; ++i) {
        s_tx[(h + i) & (P3_UART_TX_SIZE - 1u)] = (uint8_t)s[i];
    }
    __DMB();
    s_tx_head = h + len;
    const uint32_t pm = __get_PRIMASK();    /* CR1 read-modify-write shared with the ISR:  */
    __disable_irq();                        /* masked for a few cycles only                 */
    USART2->CR1 |= USART_CR1_TXEIE_TXFNFIE;
    __set_PRIMASK(pm);
    return true;
}

bool p3_uart_read(uint8_t *c)
{
    const uint32_t t = s_rx_tail;
    if (t == s_rx_head) {
        return false;
    }
    __DMB();
    *c = s_rx[t & (P3_UART_RX_SIZE - 1u)];
    s_rx_tail = t + 1u;
    return true;
}

void p3_uart_counters(uint32_t *rx_overflow, uint32_t *rx_errors, uint32_t *tx_drops)
{
    *rx_overflow = s_rx_overflow;
    *rx_errors = s_rx_errors;
    *tx_drops = s_tx_drops;
}
