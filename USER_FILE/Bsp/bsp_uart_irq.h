#ifndef BSP_UART_IRQ_H
#define BSP_UART_IRQ_H
#include <stdint.h>
/* Private interface between the HAL callback dispatcher and port owners. */
enum { BSP_UART_TX_DONE = 1u, BSP_UART_TX_ERROR = 2u, BSP_UART_TX_ABORTED = 4u };
void bsp_uart_tx_event(uint32_t event);
void bsp_sbus_rx_event(uint16_t size);
void bsp_sbus_rx_error(void);
#endif
