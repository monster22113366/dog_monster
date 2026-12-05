#include "bsp_uart_irq.h"
#include "usart.h"

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart && uart->Instance == UART5) bsp_sbus_rx_event(size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart && uart->Instance == UART5) bsp_sbus_rx_error();
    else if (uart == &huart7) bsp_uart_tx_event(BSP_UART_TX_ERROR);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart7) bsp_uart_tx_event(BSP_UART_TX_DONE);
}

void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart7) bsp_uart_tx_event(BSP_UART_TX_ABORTED);
}
