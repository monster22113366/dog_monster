/*
 * 本文件声明 Bsp 硬件层的 CAN 接口，为 mw_can 协议层提供收发底座和反馈快照。
 * 对外提供初始化、节点状态快照及总线统计信息查询。
 * 系统启动时由硬件初始化流程调用 bsp_can_init；mw_can 经注册回调请求发送。
 * 本层依赖 STM32 HAL FDCAN 驱动，应用层通过协议层和快照接口使用它。
 * 当前支持两条总线：总线 0 = FDCAN1，总线 1 = FDCAN2。
 */
#ifndef BSP_CAN_H
#define BSP_CAN_H
#include <stdint.h>
#include "mw_can.h"
#define BSP_CAN_BUS_NUM 2u
typedef struct {
    uint32_t rx;      /* 已交给协议层处理的有效接收帧数。 */
    uint32_t tx;      /* 已成功加入硬件发送队列的帧数。 */
    uint32_t tx_drop; /* 发送队列满而放弃的发送请求数。 */
    uint32_t bus_off; /* 检测到总线关闭错误状态的次数。 */
} bsp_can_stats_t;
/* bsp_can_init：初始化 CAN 硬件并注册协议层发送回调
 * 说明：系统启动时由硬件初始化流程调用一次。
 */
void bsp_can_init(void);
/* bsp_can_snapshot：复制指定节点的最新协议反馈
 * 参数：bus 为总线号，node 为节点号，out 为输出快照。
 */
void bsp_can_snapshot(uint8_t bus, uint8_t node, mw_motor_t *out);
/* bsp_can_stats：查询指定总线的统计数据
 * 参数：bus 为总线号。
 * 返回：统计结构地址；bus 无效时返回 NULL。
 */
const bsp_can_stats_t *bsp_can_stats(uint8_t bus);
#endif
