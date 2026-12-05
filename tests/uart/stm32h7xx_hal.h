#pragma once
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef struct { unsigned CR; } DMA_Stream_TypeDef;
typedef struct { unsigned CR1, CR3; } USART_TypeDef;
typedef struct {
    DMA_Stream_TypeDef *Instance;
    struct { unsigned Mode; } Init;
    unsigned State;
} DMA_HandleTypeDef;
typedef struct {
    USART_TypeDef *Instance;
    struct { unsigned BaudRate; } Init;
    DMA_HandleTypeDef *hdmatx, *hdmarx;
    unsigned gState;
} UART_HandleTypeDef;
extern DMA_Stream_TypeDef fake_stream;
extern USART_TypeDef fake_u5, fake_u7;
extern unsigned clock_enables, basepri, primask;
#define UART5 (&fake_u5)
#define UART7 (&fake_u7)
#define DMA1_Stream1 (&fake_stream)
enum { DMA_SxCR_EN=1, DMA_NORMAL=0, DMA_IT_HT=16, USART_CR1_TCIE=64, USART_CR3_DMAT=128,
       HAL_UART_STATE_READY=1, HAL_DMA_STATE_READY=1, __NVIC_PRIO_BITS=4 };
#define __HAL_RCC_D2SRAM1_CLK_ENABLE() (++clock_enables)
#define __HAL_DMA_DISABLE_IT(h,i) ((h)->Instance->CR &= ~(i))
#define __DMB() ((void)0)
#define __DSB() ((void)0)
#define __ISB() ((void)0)
static inline unsigned __get_BASEPRI(void) { return basepri; }
static inline void __set_BASEPRI(unsigned x) { basepri=x; }
static inline void __set_BASEPRI_MAX(unsigned x) { if (!basepri || x<basepri) basepri=x; }
static inline unsigned __get_PRIMASK(void) { return primask; }
static inline void __disable_irq(void) { primask=1; }
static inline void __enable_irq(void) { primask=0; }
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *, const uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *, uint16_t);
HAL_StatusTypeDef HAL_DMA_Start_IT(DMA_HandleTypeDef *, uint32_t, uint32_t, uint32_t);
