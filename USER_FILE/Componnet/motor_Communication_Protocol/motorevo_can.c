/* Motorevo 协议组件层纯编解码实现，依赖见 motorevo_can.h。
 * 本工程 Motorevo 走 FDCAN3（CANFD），Bsp 适配见 bsp_can（后续接入）。 */
#include "motorevo_can.h"

#include <float.h>
#include <limits.h>
#include <string.h>

#if CHAR_BIT != 8 || FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128
#error "Motorevo requires 8-bit bytes and IEEE-754 binary32 float"
#endif
typedef char mr_float_must_be_32_bits[(sizeof(float) == sizeof(uint32_t)) ? 1 : -1];

static uint8_t finite_value(float value)
{
    /* 不依赖 libm；NaN 的两个比较均为假，正负无穷也会被拒绝。 */
    return (uint8_t)((value >= -FLT_MAX) && (value <= FLT_MAX));
}

static uint8_t range_valid(const mr_range_t *range)
{
    return (uint8_t)(finite_value(range->min) && finite_value(range->max) &&
                     (range->min < range->max) &&
                     finite_value(range->max - range->min));
}

uint8_t mr_limits_valid(const mr_limits_t *limits)
{
    if (limits == NULL) {
        return 0u;
    }
    return (uint8_t)(range_valid(&limits->pos) && range_valid(&limits->vel) &&
                     range_valid(&limits->kp) && range_valid(&limits->kd) &&
                     range_valid(&limits->ki) && range_valid(&limits->torque));
}

/* 前置条件：range 已验证，value 有限。先饱和再量化，防止浮点转整数越界。 */
static uint16_t quantize(float value, const mr_range_t *range, uint16_t scale)
{
    float raw;
    if (value <= range->min) {
        return 0u;
    }
    if (value >= range->max) {
        return scale;
    }
    raw = ((value - range->min) / (range->max - range->min)) * (float)scale;
    /* 浮点舍入可能恰好产生端点；转换前再次限制范围。 */
    if (raw >= (float)scale) {
        return scale;
    }
    if (raw <= 0.0f) {
        return 0u;
    }
    return (uint16_t)raw;
}

static float dequantize(uint16_t raw, const mr_range_t *range, uint16_t scale)
{
    if (raw == 0u) {
        return range->min;
    }
    if (raw == scale) {
        return range->max;
    }
    return ((float)raw / (float)scale) * (range->max - range->min) + range->min;
}

static uint8_t format_valid(mr_format_t format)
{
    return (uint8_t)((format == MR_CLASSIC_CAN) || (format == MR_CAN_FD));
}

static uint8_t state_valid(mr_state_cmd_t state)
{
    return (uint8_t)((state == MR_STATE_QUERY) || (state == MR_STATE_CLEAR) ||
                     (state == MR_STATE_ENABLE) || (state == MR_STATE_DISABLE) ||
                     (state == MR_STATE_ZERO));
}

/* 所有 public 构帧函数在局部临时帧中操作，成功后一次性提交输出。 */
static mr_result_t init_unicast(mr_frame_t *frame, mr_format_t format,
                                 uint8_t node, uint16_t base)
{
    if ((node == 0u) || !format_valid(format)) {
        return MR_BAD_ARG;
    }
    memset(frame, 0, sizeof(*frame));
    frame->id = (uint16_t)(base + (uint16_t)node);
    frame->len = MR_PAYLOAD_SIZE;
    frame->format = format;
    frame->brs = (uint8_t)(format == MR_CAN_FD);
    return MR_OK;
}

static uint8_t frame8_valid(const mr_frame_t *frame)
{
    return (uint8_t)((frame->id <= MR_STD_ID_MAX) &&
                     (frame->len == MR_PAYLOAD_SIZE) &&
                     format_valid(frame->format) && (frame->brs <= 1u) &&
                     ((frame->format == MR_CAN_FD) || (frame->brs == 0u)));
}

mr_result_t mr_pack_control(uint8_t data[8], mr_mode_t mode,
                            const mr_limits_t *limits, const mr_command_t *command)
{
    uint8_t packed[8];
    uint16_t p, v, kp, kd, ki, torque;
    if ((data == NULL) || (limits == NULL) || (command == NULL)) {
        return MR_BAD_ARG;
    }
    if ((mode != MR_MODE_MIT) && (mode != MR_MODE_SERVO) &&
        (mode != MR_MODE_VELOCITY)) {
        return MR_BAD_ARG;
    }
    if (!mr_limits_valid(limits)) {
        return MR_BAD_RANGE;
    }
    if (!finite_value(command->vel) || !finite_value(command->kp) ||
        !finite_value(command->kd)) {
        return MR_BAD_RANGE;
    }

    switch (mode) {
    case MR_MODE_MIT:
        if (!finite_value(command->pos) || !finite_value(command->torque)) {
            return MR_BAD_RANGE;
        }
        p = quantize(command->pos, &limits->pos, 65535u);
        v = quantize(command->vel, &limits->vel, 4095u);
        kp = quantize(command->kp, &limits->kp, 4095u);
        kd = quantize(command->kd, &limits->kd, 4095u);
        torque = quantize(command->torque, &limits->torque, 4095u);
        packed[0] = (uint8_t)(p >> 8);
        packed[1] = (uint8_t)(p & 0xFFu);
        packed[2] = (uint8_t)(v >> 4);
        packed[3] = (uint8_t)(((v & 0x0Fu) << 4) | (kp >> 8));
        packed[4] = (uint8_t)(kp & 0xFFu);
        packed[5] = (uint8_t)(kd >> 4);
        packed[6] = (uint8_t)(((kd & 0x0Fu) << 4) | (torque >> 8));
        packed[7] = (uint8_t)(torque & 0xFFu);
        break;
    case MR_MODE_SERVO:
        if (!finite_value(command->pos) || !finite_value(command->ki) ||
            !finite_value(command->vel_kp) || !finite_value(command->vel_kd) ||
            (command->vel < 0.0f) || (limits->vel.max < 0.0f)) {
            return MR_BAD_RANGE;
        }
        p = quantize(command->pos, &limits->pos, 65535u);
        packed[0] = (uint8_t)(p >> 8);
        packed[1] = (uint8_t)(p & 0xFFu);
        packed[2] = (uint8_t)quantize(command->vel, &limits->vel, 255u);
        packed[3] = (uint8_t)quantize(command->kp, &limits->kp, 255u);
        packed[4] = (uint8_t)quantize(command->kd, &limits->kd, 255u);
        packed[5] = (uint8_t)quantize(command->vel_kp, &limits->kp, 255u);
        packed[6] = (uint8_t)quantize(command->vel_kd, &limits->kd, 255u);
        packed[7] = (uint8_t)quantize(command->ki, &limits->ki, 255u);
        /* 手册“增益全零”示例 Byte3=F0 与表格不符；这里按表格映射 Kp。 */
        break;
    case MR_MODE_VELOCITY:
        if (!finite_value(command->ki)) {
            return MR_BAD_RANGE;
        }
        v = quantize(command->vel, &limits->vel, 65535u);
        kp = quantize(command->kp, &limits->kp, 4095u);
        kd = quantize(command->kd, &limits->kd, 4095u);
        ki = quantize(command->ki, &limits->ki, 4095u);
        packed[0] = (uint8_t)(v >> 8);
        packed[1] = (uint8_t)(v & 0xFFu);
        packed[2] = (uint8_t)(kp >> 4);
        /* 单播表描述误写 Kp 低位在 Byte4；按位栏和广播表取 Byte3[7:4]。 */
        packed[3] = (uint8_t)(((kp & 0x0Fu) << 4) | (kd >> 8));
        packed[4] = (uint8_t)(kd & 0xFFu);
        packed[5] = (uint8_t)(ki >> 4);
        packed[6] = (uint8_t)((ki & 0x0Fu) << 4);
        packed[7] = 0xACu;
        break;
    default:
        return MR_BAD_ARG;
    }
    memcpy(data, packed, sizeof(packed));
    return MR_OK;
}

mr_result_t mr_pack_state(uint8_t data[8], mr_state_cmd_t state)
{
    if ((data == NULL) || !state_valid(state)) {
        return MR_BAD_ARG;
    }
    memset(data, 0xFF, MR_PAYLOAD_SIZE);
    data[7] = (uint8_t)state;
    return MR_OK;
}

mr_result_t mr_make_state(mr_frame_t *frame, mr_format_t format, uint8_t node,
                          mr_state_cmd_t state)
{
    mr_frame_t packed;
    mr_result_t result;
    if (frame == NULL) {
        return MR_BAD_ARG;
    }
    result = init_unicast(&packed, format, node, MR_STATE_ID_BASE);
    if (result == MR_OK) {
        result = mr_pack_state(packed.data, state);
    }
    if (result == MR_OK) {
        *frame = packed;
    }
    return result;
}

mr_result_t mr_make_control(mr_frame_t *frame, mr_format_t format, uint8_t node,
                            mr_mode_t mode, const mr_limits_t *limits,
                            const mr_command_t *command)
{
    mr_frame_t packed;
    mr_result_t result;
    if (frame == NULL) {
        return MR_BAD_ARG;
    }
    result = init_unicast(&packed, format, node, MR_CONTROL_ID_BASE);
    if (result == MR_OK) {
        result = mr_pack_control(packed.data, mode, limits, command);
    }
    if (result == MR_OK) {
        *frame = packed;
    }
    return result;
}

mr_result_t mr_make_broadcast(mr_frame_t *frame, uint8_t is_state,
                              const uint8_t slots[8][8])
{
    mr_frame_t packed;
    if ((frame == NULL) || (slots == NULL) || (is_state > 1u)) {
        return MR_BAD_ARG;
    }
    memset(&packed, 0, sizeof(packed));
    packed.id = (uint16_t)((is_state != 0u) ? MR_BROADCAST_STATE_ID :
                                                 MR_BROADCAST_CONTROL_ID);
    packed.len = MR_BROADCAST_SIZE;
    packed.format = MR_CAN_FD;
    packed.brs = 1u;
    memcpy(packed.data, slots, MR_BROADCAST_SIZE);
    *frame = packed;
    return MR_OK;
}

static mr_result_t make_param(mr_frame_t *frame, mr_format_t format, uint8_t node,
                               uint8_t index, uint32_t raw, uint8_t operation)
{
    mr_frame_t packed;
    mr_result_t result;
    if (frame == NULL) {
        return MR_BAD_ARG;
    }
    result = init_unicast(&packed, format, node, MR_PARAM_ID_BASE);
    if (result != MR_OK) {
        return result;
    }
    packed.data[0] = 0x67u;
    packed.data[1] = index;
    packed.data[2] = (uint8_t)(raw & 0xFFu);
    packed.data[3] = (uint8_t)((raw >> 8) & 0xFFu);
    packed.data[4] = (uint8_t)((raw >> 16) & 0xFFu);
    packed.data[5] = (uint8_t)((raw >> 24) & 0xFFu);
    packed.data[6] = operation;
    packed.data[7] = 0x76u;
    *frame = packed;
    return MR_OK;
}

mr_result_t mr_make_param_read(mr_frame_t *frame, mr_format_t format, uint8_t node,
                               uint8_t index)
{
    if (index < MR_PARAM_FIRMWARE) {
        return MR_BAD_ARG;
    }
    return make_param(frame, format, node, index, 0u, 0x04u);
}

mr_result_t mr_make_param_write(mr_frame_t *frame, mr_format_t format, uint8_t node,
                                uint8_t index, uint32_t raw)
{
    if (index < MR_PARAM_FIRMWARE) {
        return MR_BAD_ARG;
    }
    return make_param(frame, format, node, index, raw, 0x15u);
}

mr_result_t mr_make_param_save(mr_frame_t *frame, mr_format_t format, uint8_t node)
{
    return make_param(frame, format, node, 0u, 0u, 0x15u);
}

mr_result_t mr_decode_feedback(mr_feedback_t *feedback, const mr_frame_t *frame,
                               uint16_t expected_id, const mr_limits_t *limits)
{
    mr_feedback_t decoded;
    uint16_t p, v, torque;
    if ((feedback == NULL) || (frame == NULL) || (limits == NULL) ||
        (expected_id > MR_STD_ID_MAX)) {
        return MR_BAD_ARG;
    }
    if (!frame8_valid(frame) || (frame->id != expected_id)) {
        return MR_BAD_FRAME;
    }
    if (!mr_limits_valid(limits)) {
        return MR_BAD_RANGE;
    }
    p = (uint16_t)(((uint16_t)frame->data[0] << 8) | frame->data[1]);
    v = (uint16_t)(((uint16_t)frame->data[2] << 4) | (frame->data[3] >> 4));
    torque = (uint16_t)(((uint16_t)(frame->data[3] & 0x0Fu) << 8) | frame->data[4]);
    /* 以反馈表格为准：扭矩 Byte3[3:0]+Byte4；示例误写 Byte6/7。
     * 表格明确全 1 对应量程最大值，不能沿用示例中的 65536/4096 除数。
     */
    decoded.pos = dequantize(p, &limits->pos, 65535u);
    decoded.vel = dequantize(v, &limits->vel, 4095u);
    decoded.torque = dequantize(torque, &limits->torque, 4095u);
    decoded.temperature = (int16_t)((int16_t)frame->data[5] - 40);
    decoded.status = (uint16_t)(((uint16_t)frame->data[6] << 8) | frame->data[7]);
    decoded.error = (uint16_t)(decoded.status & MR_FAULT_MASK);
    decoded.undefined_bits = (uint16_t)(decoded.status & 0xC2E0u);
    decoded.enabled = (uint8_t)((decoded.status & MR_STATUS_ENABLED) != 0u);
    *feedback = decoded;
    return MR_OK;
}

mr_result_t mr_decode_param(mr_param_t *param, const mr_frame_t *frame,
                            uint8_t expected_node)
{
    mr_param_t decoded;
    if ((param == NULL) || (frame == NULL) || (expected_node == 0u)) {
        return MR_BAD_ARG;
    }
    if (!frame8_valid(frame) ||
        (frame->id != (uint16_t)(MR_PARAM_ID_BASE + (uint16_t)expected_node)) ||
        (frame->data[0] != expected_node) || (frame->data[6] != 0x00u) ||
        (frame->data[7] != 0xFFu)) {
        return MR_BAD_FRAME;
    }
    decoded.node = expected_node;
    decoded.index = frame->data[1];
    decoded.raw = (uint32_t)frame->data[2] |
                  ((uint32_t)frame->data[3] << 8) |
                  ((uint32_t)frame->data[4] << 16) |
                  ((uint32_t)frame->data[5] << 24);
    *param = decoded;
    return MR_OK;
}

uint32_t mr_float_to_raw(float value)
{
    uint32_t raw;
    memcpy(&raw, &value, sizeof(raw));
    return raw;
}

float mr_raw_to_float(uint32_t raw)
{
    float value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}
