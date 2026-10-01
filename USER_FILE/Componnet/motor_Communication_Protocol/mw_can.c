/*
 * mw全程Motor Wire，意为电机总线;motor_communication_protocol意为电调通信协议
 * 本文件属于 Componnet 组件层，实现 MW 电调 CAN 帧编解码与节点状态缓存。
 * 对外提供回调注册、组帧发送、接收解析及状态查询；由 Bsp 收发路径和 App 命令封装调用。
 * 依赖 mw_can.h、<stdint.h>、<string.h>；无 HAL 依赖，假设小端 MCU、32 位 IEEE-754 float。
 * 发送回调及状态表为文件静态变量；中断写、主循环读的并发保护由调用方负责。
 */
#include "mw_can.h"

static mw_tx_fn sender;
static mw_motor_t table[MW_BUS_NUM][MW_NODE_NUM];

/* mw_init：清空状态表并保存发送回调
 * 参数：tx 为发送回调，可为 NULL
 * 返回：无
 * 说明：tx 为 NULL 时，此后 mw_send 不发送。
 */
void mw_init(mw_tx_fn tx)
{ memset(table, 0, sizeof(table)); sender = tx; }

/* mw_get：返回节点状态表项的只读指针
 * 参数：bus 为总线号；node 为节点号
 * 返回：内部表项指针；bus/node 越界返回 NULL
 * 说明：中断可能同时写入，调用方需保护读取，参考 bsp_can_snapshot。
 */
const mw_motor_t *mw_get(uint8_t bus, uint8_t node)
{ return bus < MW_BUS_NUM && node < MW_NODE_NUM ? &table[bus][node] : NULL; }


/* mw_send：组 8 字节帧并调用发送回调
 * 参数：bus、node 为总线号、节点号；cmd 为命令；payload 为载荷；len 为载荷字节数
 * 返回：无
 * 说明：payload 为 NULL 时全 0；len 超过 8 截断，不足补 0。
 *       未注册回调、bus/node 越界或 cmd>31 时直接返回。
 */
void mw_send(uint8_t bus, uint8_t node, uint8_t cmd, const void *payload, uint8_t len)
{
    uint8_t data[8] = {0};
    if (!sender || bus >= MW_BUS_NUM || node >= MW_NODE_NUM || cmd > 31) return;
    if (payload) memcpy(data, payload, len > 8 ? 8 : len);
    sender(bus, ((uint16_t)node << 5) | cmd, data);
}

/* read_pair：把 8 字节拆成两个 4 字节字段
 * 参数：a、b 为 float/u32/i32 字段的目标地址；data 指向 8 字节数据
 * 返回：无
 * 说明：用 memcpy 避免未对齐访问；按本机小端表示直接拷贝。
 */
static void read_pair(void *a, void *b, const uint8_t *data)
{ memcpy(a, data, 4); memcpy(b, data + 4, 4); }

/* mw_recv：按 cmd 解析一帧并更新节点状态
 * 参数：bus 为总线号；can_id 为 11 位 ID；data 为帧数据；len 为数据字节数
 * 返回：无
 * 说明：成功解析时 rx_count 加 1；data 为空、len≠8、bus/node 越界或未知 cmd 时忽略。
 *       通常在 CAN 接收中断中调用，调用方负责状态读取的并发保护。
 */
void mw_recv(uint8_t bus, uint16_t can_id, const uint8_t *data, uint8_t len)
{
    uint16_t node = can_id >> 5;
    mw_motor_t *m;
    if (!data || len != 8 || bus >= MW_BUS_NUM || node >= MW_NODE_NUM) return;
    m = &table[bus][node];
    switch (can_id & 31) {
    /* 心跳：B0~B3 轴错误、B4 状态、B5 错误/轨迹完成位、B7 心跳计数。 */
    case MW_CMD_HEARTBEAT:
        memcpy(&m->axis_error, data, 4); m->state = data[4];
        m->motor_err = data[5] & 1; m->encoder_err = (data[5] >> 1) & 1;
        m->controller_err = (data[5] >> 2) & 1; m->system_err = (data[5] >> 3) & 1;
        m->traj_done = data[5] >> 7; m->life = data[7];
        break;
    /* 错误：B0~B3 为 u32 错误码，含义【需向厂商确认】，类型由调用方记录。 */
    case MW_CMD_ERROR: memcpy(&m->error, data, 4); break;
    /* 编码器：转子侧位置 turns、速度 turns/s。 */
    case MW_CMD_ENCODER: read_pair(&m->pos, &m->vel, data); break;
    /* 编码器计数：多圈、单圈，均为 i32 counts。 */
    case MW_CMD_COUNT: read_pair(&m->shadow_count, &m->count_in_cpr, data); break;
    /* 电流：设定值、实测值，单位 A。 */
    case MW_CMD_IQ: read_pair(&m->iq_set, &m->iq_meas, data); break;
    /* 母线：电压 V、电流 A。 */
    case MW_CMD_BUS: read_pair(&m->bus_v, &m->bus_i, data); break;
    /* 力矩：设定值、实测值，单位 Nm。 */
    case MW_CMD_TORQUES: read_pair(&m->torque_set, &m->torque, data); break;
    /* 功率：电功率、机械功率，单位【需向厂商确认】，按 ODrive 惯例 W。 */
    case MW_CMD_POWERS: read_pair(&m->elec_power, &m->mech_power, data); break;
    /* 未实现解析的命令直接忽略，不累计接收计数。 */
    default: return;
    }
    ++m->rx_count;
}
