/* 仅替代本次 BSP 使用的 HAL 边界，不模拟控制器内部实现。 */
#ifndef TEST_FDCAN_H
#define TEST_FDCAN_H
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t CCCR; } FDCAN_GlobalTypeDef;
typedef struct { FDCAN_GlobalTypeDef *Instance; } FDCAN_HandleTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator;
    uint32_t BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker;
} FDCAN_TxHeaderTypeDef;
typedef struct {
    uint32_t Identifier, IdType, RxFrameType, DataLength, ErrorStateIndicator;
    uint32_t BitRateSwitch, FDFormat;
} FDCAN_RxHeaderTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
/* 与工程所带 HAL 的常量一致，DLC 是未移位的 0..15。 */
#define FDCAN_STANDARD_ID 0u
#define FDCAN_EXTENDED_ID 0x40000000u
#define FDCAN_DATA_FRAME 0u
#define FDCAN_REMOTE_FRAME 0x20000000u
#define FDCAN_ESI_ACTIVE 0u
#define FDCAN_BRS_OFF 0u
#define FDCAN_BRS_ON 0x00100000u
#define FDCAN_CLASSIC_CAN 0u
#define FDCAN_FD_CAN 0x00200000u
#define FDCAN_NO_TX_EVENTS 0u
#define FDCAN_RX_FIFO0 0x40u
#define FDCAN_ACCEPT_IN_RX_FIFO0 0u
#define FDCAN_REJECT_REMOTE 1u
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE 1u
#define FDCAN_IT_BUS_OFF 0x02000000u
#define FDCAN_CCCR_INIT 1u
#define FDCAN_DLC_BYTES_8 8u
extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
void Error_Handler(void);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, uint32_t, uint32_t, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *, const FDCAN_TxHeaderTypeDef *, uint8_t *);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t, FDCAN_RxHeaderTypeDef *, uint8_t *);
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *, uint32_t);
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *, uint32_t);
#endif
