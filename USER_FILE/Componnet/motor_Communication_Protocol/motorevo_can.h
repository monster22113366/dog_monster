/*
 * 本工程 Motorevo 走 FDCAN3（CANFD），Bsp 适配见 bsp_can（后续接入）。
 * Motorevo CAN / CAN FD 协议组件层：只负责字节编解码，不依赖 BSP/HAL、
 * 时钟、发送回调或全局电机缓存。单位：输出端 rad、rad/s、Nm、摄氏度。
 *
 * 所有帧均为 11 位标准数据帧；len 是字节数，不是 STM32 HAL 的 DLC 常量。
 * BSP 必须先过滤扩展帧/RTR，再转换为 mr_frame_t；CAN FD 构帧默认 BRS=1。
 * 单播控制/状态：node=1..255，CAN FD 需要 260617 及之后固件；
 * 旧固件可由 mr_pack_* + mr_make_broadcast 构造 node=1..8 的 64 字节广播。
 * 本组件不自动切换电机 Control Mode：它必须与 mr_mode_t 一致。
 * 所有量程必须与电机参数 24..35 一致，不能按不同型号共用默认量程。
 *
 * 依赖 C99、8 位字节和 IEEE-754 binary32 float。函数失败时保持输出不变。
 */
#ifndef MOTOREVO_CAN_H
#define MOTOREVO_CAN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MR_STD_ID_MAX             0x7FFu
#define MR_STATE_ID_BASE          0x100u
#define MR_CONTROL_ID_BASE        0x200u
#define MR_PARAM_ID_BASE          0x600u
#define MR_BROADCAST_STATE_ID     0x010u
#define MR_BROADCAST_CONTROL_ID   0x020u
#define MR_PAYLOAD_SIZE           8u
#define MR_BROADCAST_SLOTS        8u
#define MR_BROADCAST_SIZE         64u

/* feedback.status 的 bit 0 为使能；仅已定义故障位参与故障判定。 */
#define MR_STATUS_ENABLED         0x0001u
#define MR_ERROR_BUS_OVERVOLTAGE   0x0002u
#define MR_ERROR_PHASE_OVERCURRENT 0x0004u
#define MR_ERROR_MOTOR_OVERTEMP    0x0008u
#define MR_ERROR_OVERSPEED         0x0010u
#define MR_ERROR_STALL             0x0100u
#define MR_ERROR_PCB_OVERTEMP      0x0400u
#define MR_ERROR_BUS_UNDERVOLTAGE  0x0800u
#define MR_ERROR_POSITION_LIMIT    0x1000u
#define MR_ERROR_CAN_TIMEOUT       0x2000u
#define MR_ERROR_MASK              0xFFFEu /* 除使能位外的全部位（含未定义位）。 */
#ifndef MR_FAULT_MASK
#define MR_FAULT_MASK              0x3D1Eu
#endif

/* 参数索引为十进制；raw 保留 Int32 / Float32 原始位，不自动转换类型。 */
#define MR_PARAM_FIRMWARE          10u
#define MR_PARAM_CONTROL_MODE      11u
#define MR_PARAM_ID_KP             12u
#define MR_PARAM_ID_KI             13u
#define MR_PARAM_IQ_KP             14u
#define MR_PARAM_IQ_KI             15u
#define MR_PARAM_TORQUE_LIMIT      21u
#define MR_PARAM_MACHINE_ZERO      23u
#define MR_PARAM_POS_MIN           24u
#define MR_PARAM_POS_MAX           25u
#define MR_PARAM_VEL_MIN           26u
#define MR_PARAM_VEL_MAX           27u
#define MR_PARAM_KP_MIN            28u
#define MR_PARAM_KP_MAX            29u
#define MR_PARAM_KD_MIN            30u
#define MR_PARAM_KD_MAX            31u
#define MR_PARAM_KI_MIN            32u
#define MR_PARAM_KI_MAX            33u
#define MR_PARAM_TORQUE_MIN        34u
#define MR_PARAM_TORQUE_MAX        35u
#define MR_PARAM_NODE_ID           36u
#define MR_PARAM_CAN_TIMEOUT       37u
#define MR_PARAM_ACCELERATION      42u
#define MR_PARAM_TORQUE_SLOPE      43u
#define MR_PARAM_GEAR_RATIO        45u
#define MR_PARAM_TORQUE_CONSTANT   46u
#define MR_PARAM_PROTECT_SWITCHES  56u
#define MR_PARAM_MOTOR_OT_LOCK     66u
#define MR_PARAM_CAN_MASTER        67u
#define MR_PARAM_PROTOCOL_TYPE     69u
#define MR_PARAM_ERROR_CODE        70u
#define MR_PARAM_ERROR_INFO        71u
#define MR_PARAM_BOOT_VERSION      76u

/* 参数 69 的原始 Int32 值；独立于 mr_format_t，不可直接强转代替。 */
#define MR_PROTOCOL_CAN_FD_5M      0u
#define MR_PROTOCOL_CAN_FD_4M      1u
#define MR_PROTOCOL_CLASSIC_CAN    2u

typedef enum {
    MR_OK = 0,
    MR_BAD_ARG = -1,
    MR_BAD_RANGE = -2,
    MR_BAD_FRAME = -3
} mr_result_t;

typedef enum {
    MR_CLASSIC_CAN = 0,
    MR_CAN_FD = 1
} mr_format_t;

typedef enum {
    MR_MODE_SERVO = 1,
    MR_MODE_MIT = 2,
    MR_MODE_VELOCITY = 3
} mr_mode_t;

typedef enum {
    MR_STATE_QUERY = 0xFA,   /* 查询需要 260617 及之后固件。 */
    MR_STATE_CLEAR = 0xFB,
    MR_STATE_ENABLE = 0xFC,
    MR_STATE_DISABLE = 0xFD,
    MR_STATE_ZERO = 0xFE     /* 会写 Flash；供电须稳定至少 1 s，不可周期发送。 */
} mr_state_cmd_t;

typedef struct {
    uint16_t id;
    uint8_t len;
    mr_format_t format;
    uint8_t brs;            /* 0 或 1；Classic CAN 必须为 0。 */
    uint8_t data[64];
} mr_frame_t;

typedef struct {
    float min;
    float max;
} mr_range_t;

typedef struct {
    mr_range_t pos;
    mr_range_t vel;
    mr_range_t kp;
    mr_range_t kd;
    mr_range_t ki;
    mr_range_t torque;
} mr_limits_t;

/* 请先零初始化整个结构再填目标。
 * MIT：pos / vel / torque / kp / kd。
 * Servo：pos，vel 为非负速度限幅，kp/kd 为位置环，vel_kp/vel_kd/ki 为速度环。
 * Velocity：vel / kp / kd / ki。无模式中的字段不参与编码。
 */
typedef struct {
    float pos;
    float vel;
    float torque;
    float kp;
    float kd;
    float ki;
    float vel_kp;
    float vel_kd;
} mr_command_t;

typedef struct {
    float pos;
    float vel;
    float torque;
    int16_t temperature;    /* -40..215 摄氏度，不能使用 int8_t。 */
    uint16_t status;        /* Byte6:Byte7，完整原始状态。 */
    uint16_t error;         /* status & MR_FAULT_MASK。 */
    uint16_t undefined_bits; /* status & 0xC2E0：手册未定义位，原样保留，只统计不判故障 */
    uint8_t enabled;
} mr_feedback_t;

typedef struct {
    uint8_t node;
    uint8_t index;
    uint32_t raw;
} mr_param_t;

/* 六组范围均为有限数，min < max 且 max-min 可由 float 表示时返回 1。 */
uint8_t mr_limits_valid(const mr_limits_t *limits);

/* 只编码 8 字节槽位；有限超范围目标按量程饱和，参与编码的 NaN/Inf 拒绝。
 * Servo 的 vel < 0 拒绝，且 vel.max 必须 >= 0；vel 仍按电机完整速度量程映射。
 * 映射按手册表格使用 65535/4095/255，截断到整数。
 */
mr_result_t mr_pack_control(uint8_t data[8], mr_mode_t mode,
                            const mr_limits_t *limits, const mr_command_t *command);
mr_result_t mr_pack_state(uint8_t data[8], mr_state_cmd_t state);

/* 生成单播帧，node=1..255；不会发送帧或改变电机本地状态。 */
mr_result_t mr_make_state(mr_frame_t *frame, mr_format_t format, uint8_t node,
                          mr_state_cmd_t state);
mr_result_t mr_make_control(mr_frame_t *frame, mr_format_t format, uint8_t node,
                            mr_mode_t mode, const mr_limits_t *limits,
                            const mr_command_t *command);

/* is_state=1 -> 0x10，=0 -> 0x20，固定 FD+BRS、64 字节。
 * slots[0] 对应 node 1，slots[7] 对应 node 8；调用方必须明确填满所有槽位。
 * 控制广播支持每槽不同控制模式，不存在通用的“全零即无动作”控制槽位。
 */
mr_result_t mr_make_broadcast(mr_frame_t *frame, uint8_t is_state,
                              const uint8_t slots[8][8]);

/* 参数帧 raw 按小端序编码；普通 read/write 拒绝 index<10，避免误触保存/OTA。
 * 修改参数只写 RAM；需要持久化时由调用方显式调用 save，不自动擦写 Flash。
 */
mr_result_t mr_make_param_read(mr_frame_t *frame, mr_format_t format, uint8_t node,
                               uint8_t index);
mr_result_t mr_make_param_write(mr_frame_t *frame, mr_format_t format, uint8_t node,
                                uint8_t index, uint32_t raw);
/* 保存命令 index=0；发出后供电稳定至少 1 s，不要周期重复发送。 */
mr_result_t mr_make_param_save(mr_frame_t *frame, mr_format_t format, uint8_t node);

/* 仅接受合法 8 字节标准数据帧描述；expected_id 允许 CAN Master=0。
 * 反馈不包含 Motor ID，必须以已配置的反馈 CAN ID 路由，不能读 data[0] 作为节点号。
 * 可解 Classic/FD；与具体电机配置的 format 匹配由 App 层检查。
 */
mr_result_t mr_decode_feedback(mr_feedback_t *feedback, const mr_frame_t *frame,
                               uint16_t expected_id, const mr_limits_t *limits);
/* 校验 0x600+node、Byte0=node、Byte6=0、Byte7=0xFF，然后读取小端 raw。 */
mr_result_t mr_decode_param(mr_param_t *param, const mr_frame_t *frame,
                            uint8_t expected_node);

/* IEEE-754 位拷贝，使用 memcpy 避免严格别名问题；并非整数数值转换。 */
uint32_t mr_float_to_raw(float value);
float mr_raw_to_float(uint32_t raw);

#ifdef __cplusplus
}
#endif
#endif /* MOTOREVO_CAN_H */
