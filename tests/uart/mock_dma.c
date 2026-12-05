#include "stm32h7xx_hal.h"

/* Separate translation unit, matching the UART HAL -> DMA HAL linker boundary. */
HAL_StatusTypeDef HAL_DMA_Start_IT(DMA_HandleTypeDef *dma, uint32_t source,
                                   uint32_t destination, uint32_t length)
{
    (void)source;
    (void)destination;
    (void)length;
    dma->Instance->CR = DMA_SxCR_EN | DMA_IT_HT;
    return HAL_OK;
}
