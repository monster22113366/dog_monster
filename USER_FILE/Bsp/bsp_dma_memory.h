#ifndef BSP_DMA_MEMORY_H
#define BSP_DMA_MEMORY_H
#include "stm32h7xx_hal.h"

/* Each owner writes before use. NOLOAD, DMA1-accessible SRAM1, D-cache off.
 * With cache enabled, map this entire region non-cacheable before DMA use. */
#define BSP_DMA_BUFFER(name) __attribute__((section(".dma_buffer." #name), aligned(32)))
static inline void bsp_dma_memory_enable(void)
{
    __HAL_RCC_D2SRAM1_CLK_ENABLE();
}
#endif
