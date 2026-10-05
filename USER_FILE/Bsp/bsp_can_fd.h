/*
 * 本文件属于 Bsp 硬件层，声明 FDCAN3 Motorevo 收发适配。
 * 依赖 STM32 HAL FDCAN 和 app_motorevo port 合约。
 */
#ifndef BSP_CAN_FD_H
#define BSP_CAN_FD_H
#include "fdcan.h"
#include "app_motorevo.h"
/* App 逻辑总线号，与 app_wheel 一致；与 bsp_can 总线号空间互不相关。 */
#define BSP_CAN_FD_BUS 0u
/* 数据段 >2.5 Mbps 需要 TDC；偏移取数据段采样点位置的估计值，
 * 未经示波器验证，上板按错误计数调整。 */
#ifndef BSP_CAN_FD_TDC_OFFSET
#define BSP_CAN_FD_TDC_OFFSET 12u
#endif
#ifndef BSP_CAN_FD_TDC_FILTER
#define BSP_CAN_FD_TDC_FILTER 0u
#endif
typedef struct {
    uint32_t rx, rx_reject, rx_unmatched, tx, tx_drop, bus_off;
} bsp_can_fd_stats_t;
/* bsp_can_fd_init：初始化 FDCAN3，不依赖 App 初始化。 */
void bsp_can_fd_init(void);
/* bsp_can_motorevo_port：强符号覆盖 App 默认 NULL port。 */
const app_motorevo_port_t *bsp_can_motorevo_port(void);
/* bsp_can_fd_rx：由 HAL FIFO0 回调分发接收。 */
void bsp_can_fd_rx(FDCAN_HandleTypeDef *h);
/* bsp_can_fd_on_error：由 HAL 错误回调分发 bus-off。 */
void bsp_can_fd_on_error(FDCAN_HandleTypeDef *h, uint32_t error);
/* bsp_can_fd_stats：返回统计对象的只读地址。 */
const bsp_can_fd_stats_t *bsp_can_fd_stats(void);
#endif
