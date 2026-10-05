/*
 * 本文件属于 Bsp 硬件层，为 Motorevo 轮电机适配 FDCAN3 CANFD 收发。
 * 依赖 CubeMX hfdcan3、STM32 HAL 和 app_motorevo port/recv 合约。
 * 硬件为正常模式，无 TX 回环；仅实际 RX 帧投递给 App。
 */
#include "bsp_can_fd.h"
#include "main.h"
#include <string.h>

static bsp_can_fd_stats_t s_stats;

/* can_fd_tx：非阻塞提交 8 字节单播帧，1 表示完整入队。 */
static int can_fd_tx(void *user, uint8_t bus, const mr_frame_t *frame) {
    FDCAN_TxHeaderTypeDef h = {0};
    (void)user;
    if (bus != BSP_CAN_FD_BUS || frame == NULL || frame->len != 8u)
        return 0;
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3) == 0u) {
        s_stats.tx_drop++;
        return 0;
    }
    h.Identifier = frame->id;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = FDCAN_DLC_BYTES_8;
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch = frame->brs ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    h.FDFormat = frame->format == MR_CAN_FD ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    /* FIFO 模式下 AddMessageToTxFifoQ 按提交顺序入队，不按 ID 重排；
     * 这是 App “中性目标 → 使能”顺序要求的依据。 */
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &h, (uint8_t *)frame->data) != HAL_OK) {
        s_stats.tx_drop++;
        return 0;
    }
    s_stats.tx++;
    return 1;
}

/* can_fd_millis：提供 ISR 中可读的 HAL 毫秒时基。 */
static uint32_t can_fd_millis(void *user) {
    (void)user;
    return HAL_GetTick();
}

/* can_fd_enter：保存 PRIMASK 后关闭中断。 */
static uint32_t can_fd_enter(void *user) {
    uint32_t key = __get_PRIMASK();
    (void)user;
    __disable_irq();
    return key;
}

/* can_fd_leave：仅恢复进入前已开启的中断，支持嵌套临界区。 */
static void can_fd_leave(void *user, uint32_t key) {
    (void)user;
    if (key == 0u)
        __enable_irq();
}

/* bsp_can_motorevo_port：强符号覆盖 app_wheel.c 的 weak 默认实现。 */
const app_motorevo_port_t *bsp_can_motorevo_port(void) {
    static const app_motorevo_port_t port = {
        can_fd_tx, can_fd_millis, can_fd_enter, can_fd_leave, NULL
    };
    return &port;
}

/* bsp_can_fd_init：依次设置过滤、TDC、通知并启动，失败进入 Error_Handler。 */
void bsp_can_fd_init(void) {
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
        Error_Handler();
    if (HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan3, BSP_CAN_FD_TDC_OFFSET,
                                           BSP_CAN_FD_TDC_FILTER) != HAL_OK)
        Error_Handler();
    if (HAL_FDCAN_EnableTxDelayCompensation(&hfdcan3) != HAL_OK)
        Error_Handler();
    if (HAL_FDCAN_ActivateNotification(&hfdcan3,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF, 0u) != HAL_OK)
        Error_Handler();
    if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK)
        Error_Handler();
}

/* bsp_can_fd_rx：排空 FIFO0，64 字节缓存防止长 FD 帧覆盖栈。 */
void bsp_can_fd_rx(FDCAN_HandleTypeDef *h) {
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64];
    if (h != &hfdcan3)
        return;
    while (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &header, data) == HAL_OK) {
        mr_frame_t frame = {0};
        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
            header.DataLength != FDCAN_DLC_BYTES_8) {
            s_stats.rx_reject++;
            continue;
        }
        frame.id = (uint16_t)header.Identifier;
        frame.len = 8u;
        frame.format = header.FDFormat == FDCAN_FD_CAN ? MR_CAN_FD : MR_CLASSIC_CAN;
        frame.brs = frame.format == MR_CAN_FD && header.BitRateSwitch == FDCAN_BRS_ON;
        memcpy(frame.data, data, 8u);
        if (app_motorevo_recv(BSP_CAN_FD_BUS, &frame))
            s_stats.rx++;
        else
            s_stats.rx_unmatched++;
    }
}

/* bsp_can_fd_on_error：统计 bus-off，清 INIT 请求恢复，与 bsp_can 保持一致。 */
void bsp_can_fd_on_error(FDCAN_HandleTypeDef *h, uint32_t error) {
    if (h == &hfdcan3 && (error & FDCAN_IT_BUS_OFF) != 0u) {
        s_stats.bus_off++;
        h->Instance->CCCR &= ~FDCAN_CCCR_INIT;
    }
}

/* bsp_can_fd_stats：返回静态统计对象的只读地址。 */
const bsp_can_fd_stats_t *bsp_can_fd_stats(void) {
    return &s_stats;
}
