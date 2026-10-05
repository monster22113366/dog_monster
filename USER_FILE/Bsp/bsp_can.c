/*
 * 本文件实现 Bsp 硬件层 CAN 驱动适配，为 mw_can 协议层收发帧并缓存节点状态。
 * 对外实现总线初始化、原子反馈快照和统计数据查询接口。
 * FDCAN3（Motorevo 轮电机）由 bsp_can_fd.c 处理，本文件仅保留 HAL 回调分发。
 * 由系统启动流程调用初始化；HAL 在接收或错误中断中调用本文件的回调。
 * 依赖 STM32 HAL FDCAN、mw_can 的接收解析和发送回调接口。
 */
#include "bsp_can.h"
#include "bsp_can_fd.h"
#include "main.h"
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
/* 每项对应一条硬件 CAN 总线；下标 0 为 FDCAN1，1 为 FDCAN2。 */
static FDCAN_HandleTypeDef *const s_bus[] = {&hfdcan1, &hfdcan2};
_Static_assert(BSP_CAN_BUS_NUM == (sizeof(s_bus) / sizeof(s_bus[0])), "BSP_CAN_BUS_NUM mismatch");
static bsp_can_stats_t s_stats[sizeof(s_bus) / sizeof(s_bus[0])]; /* 各总线收发、丢帧及 bus-off 计数。 */
static uint8_t s_type[sizeof(s_bus) / sizeof(s_bus[0])][64]; /* 各节点已学习帧类型：0 未知、1 标准帧、2 扩展帧。 */

/* 将 HAL 回调中的硬件句柄映射为应用使用的总线编号，未知句柄返回无效编号。 */
/* bus_of：把 HAL 硬件句柄转换为本层总线编号
 * 参数：handle 为 HAL 提供的 FDCAN 控制器句柄
 * 返回：对应总线编号；未登记句柄返回 0xff。
 */
static uint8_t bus_of(FDCAN_HandleTypeDef *handle) {
    for (uint8_t i = 0u; i < (uint8_t)(sizeof(s_bus) / sizeof(s_bus[0])); i++) {
        if (handle == s_bus[i])
            return i;
    }
    return 0xffu;
}

/* can_tx：将 mw_can 协议层生成的数据帧放入对应硬件发送队列
 * 参数：bus 为总线号，id 为协议帧标识符，data 为 8 字节载荷
 * 说明：由 mw_send 通过 mw_init 注册的发送回调调用。帧类型按节点自学习，因为不同电调可能使用标准帧或扩展帧，参考工程中两种格式都出现过；未知时两种各尝试发送一次。FIFO 满时丢弃并计数，不等待空间，以免阻塞主循环。
 */
static void can_tx(uint8_t bus, uint16_t id, const uint8_t data[8]) {
    FDCAN_TxHeaderTypeDef h;
    uint8_t type;
    if (bus >= (sizeof(s_bus) / sizeof(s_bus[0])))
        return;
    if (HAL_FDCAN_GetTxFifoFreeLevel(s_bus[bus]) == 0u) {
        s_stats[bus].tx_drop++;
        return;
    }
    memset(&h, 0, sizeof(h));
    h.Identifier = id;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = FDCAN_DLC_BYTES_8;
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    /* 类型值 0/1/2 分别为未知/标准/扩展；按节点缓存学习结果。 */
    type = (id >> 5) < 64u ? s_type[bus][id >> 5] : 0u;
    if (type == 2u)
        h.IdType = FDCAN_EXTENDED_ID;
    if (HAL_FDCAN_AddMessageToTxFifoQ(s_bus[bus], &h, (uint8_t *)data) == HAL_OK)
        s_stats[bus].tx++;
    if (type == 0u) {
        h.IdType = FDCAN_EXTENDED_ID;
        if (HAL_FDCAN_GetTxFifoFreeLevel(s_bus[bus]) != 0u &&
            HAL_FDCAN_AddMessageToTxFifoQ(s_bus[bus], &h, (uint8_t *)data) == HAL_OK)
            s_stats[bus].tx++;
    }
}

/* bsp_can_init：设置接收过滤、激活通知并启动 CAN，再把发送回调交给协议层
 * 说明：系统启动时调用一次；HAL 配置失败视为不可恢复初始化错误并进入 Error_Handler。
 */
void bsp_can_init(void) {
    for (uint8_t i = 0u; i < BSP_CAN_BUS_NUM; i++) {
        if (HAL_FDCAN_ConfigGlobalFilter(s_bus[i], FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                         FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
            Error_Handler();
        if (HAL_FDCAN_ActivateNotification(s_bus[i], FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF,
                                           0) != HAL_OK)
            Error_Handler();
        if (HAL_FDCAN_Start(s_bus[i]) != HAL_OK)
            Error_Handler();
    }
    mw_init(can_tx);
}

/* bsp_can_snapshot：取得协议层维护的指定电机反馈快照
 * 参数：bus 为总线号，node 为节点号，out 为接收快照的结构体
 * 说明：由主循环调用。接收中断可能同时更新数据，因此关中断拷贝以免读到前后不一致的半新半旧内容；保存并恢复 PRIMASK，避免原本已关闭中断时误将其打开。
 */
void bsp_can_snapshot(uint8_t bus, uint8_t node, mw_motor_t *out) {
    uint32_t primask;
    if (out == NULL)
        return;
    if (bus >= BSP_CAN_BUS_NUM || node >= 64u) {
        memset(out, 0, sizeof(*out));
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    const mw_motor_t *src = mw_get(bus, node);
    if (src == NULL)
        memset(out, 0, sizeof(*out));
    else
        memcpy(out, src, sizeof(*out));
    if (!primask)
        __enable_irq();
}

/* bsp_can_stats：返回指定总线统计计数的只读地址
 * 参数：bus 为总线号
 * 返回：有效总线的统计结构地址；总线号无效时返回 NULL。
 */
const bsp_can_stats_t *bsp_can_stats(uint8_t bus) {
    return bus < BSP_CAN_BUS_NUM ? &s_stats[bus] : NULL;
}

/* HAL_FDCAN_RxFifo0Callback：在接收中断中取出 FIFO0 帧并交协议层解析
 * 参数：handle 为产生中断的 FDCAN 句柄，flags 为 HAL 提供的事件标志
 * 说明：HAL 在中断上下文调用；循环读取直至 FIFO 空，避免一次中断只取一帧造成积压。DataLength 与 FDCAN_DLC_BYTES_8 比较，因为 HAL 字段保存的是 DLC 编码值而非字节数。只从心跳和编码器帧学习节点帧类型，避免其他命令标识被误认为节点类型证据。
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *handle, uint32_t flags) {
    if (handle == &hfdcan3) {
        bsp_can_fd_rx(handle);
        return;
    }
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[8];
    uint8_t bus = bus_of(handle);
    (void)flags;
    if (bus >= BSP_CAN_BUS_NUM)
        return;
    while (HAL_FDCAN_GetRxMessage(handle, FDCAN_RX_FIFO0, &header, data) == HAL_OK) {
        uint32_t id = header.Identifier;
        if (header.RxFrameType == FDCAN_DATA_FRAME && header.DataLength == FDCAN_DLC_BYTES_8 &&
            id <= 0x7ffu) {
            uint8_t node = (uint8_t)(id >> 5);
            uint8_t cmd = (uint8_t)(id & 0x1fu);
            /* 心跳和编码器响应的节点标识明确，可作为标准帧/扩展帧格式的学习依据。 */
            if (cmd == MW_CMD_HEARTBEAT || cmd == MW_CMD_ENCODER)
                s_type[bus][node] = header.IdType == FDCAN_STANDARD_ID ? 1u : 2u;
            mw_recv(bus, (uint16_t)id, data, 8u);
            s_stats[bus].rx++;
        }
    }
}

/* HAL_FDCAN_ErrorStatusCallback：统计 bus-off 并请求 FDCAN 控制器恢复
 * 参数：handle 为发生错误的 FDCAN 句柄，error 为 HAL 错误标志
 * 说明：HAL 在错误状态回调中调用。bus-off 表示发送/接收错误累计过多，控制器为避免继续干扰总线而自行退出；硬件已置位 INIT，清除 INIT 位即可请求控制器重新加入总线。
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *handle, uint32_t error) {
    if (handle == &hfdcan3) {
        bsp_can_fd_on_error(handle, error);
        return;
    }
    uint8_t bus = bus_of(handle);
    if (bus < BSP_CAN_BUS_NUM && (error & FDCAN_IT_BUS_OFF) != 0u) {
        s_stats[bus].bus_off++;
        /* 硬件进入 bus-off 时已置位 INIT，这里仅清除它以请求恢复。 */
        handle->Instance->CCCR &= ~FDCAN_CCCR_INIT;
    }
}
