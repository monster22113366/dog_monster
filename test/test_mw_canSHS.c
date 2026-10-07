/* MW 通信回归：固定协议向量、格式学习、发送边界及一致快照。 */
#include "mw_canSHS.h"
#include <stdio.h>

static unsigned passed, failed, calls;
static mwSHS_frame_t sent[8];
static uint8_t sent_bus[8];
static int first_result = 1;
uint32_t test_primask, test_critical_entries;
#define CHECK(x) do { if (x) ++passed; else { ++failed; printf("FAIL %d: %s\n", __LINE__, #x); } } while (0)

static int send_frame(uint8_t bus, const mwSHS_frame_t *frame) {
    if (calls < 8u) { sent[calls] = *frame; sent_bus[calls] = bus; }
    return ++calls == 1u ? first_result : 1;
}

static uint32_t test_lock(void) { uint32_t key = test_primask; test_primask = 1; ++test_critical_entries; return key; }
static void test_unlock(uint32_t key) { if (!key) test_primask = 0; }
static void reset(void) {
    calls = 0u;
    first_result = 1;
    const mwSHS_ops_t ops = {send_frame, test_lock, test_unlock};
    mwSHS_init(&ops);
}

static void receive(uint8_t bus, uint8_t node, uint8_t cmd, uint8_t extended, const void *data) {
    mwSHS_frame_t frame = {.id = (uint32_t)(node << 5) | cmd, .len = 8u, .extended = extended};
    if (data) memcpy(frame.data, data, 8u);
    mwSHS_recv(bus, &frame);
}

/* 与基线 CAN ID、字节顺序和反馈字段定义逐项对应。 */
static void feedback(void) {
    reset();
    const uint8_t heartbeat[8] = {0x78, 0x56, 0x34, 0x12, 8, 0x8f, 0, 0xfe};
    receive(0, 1, MWSHS_CMD_HEARTBEAT, 0, heartbeat);
    const uint8_t encoder[8] = {0, 0, 0xc0, 0x3f, 0, 0, 0x10, 0xc0}; /* 1.5, -2.25 */
    receive(0, 1, MWSHS_CMD_ENCODER, 0, encoder);
    const uint8_t error[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    receive(0, 1, MWSHS_CMD_ERROR, 0, error);
    const int32_t counts[2] = {-1234, 5678};
    receive(0, 1, MWSHS_CMD_COUNT, 0, counts);
    const float iq[2] = {1.25f, -2.5f}, bus[2] = {24.0f, 3.0f};
    const float torque[2] = {0.125f, -0.25f}, power[2] = {72.0f, 60.0f};
    receive(0, 1, MWSHS_CMD_IQ, 0, iq);
    receive(0, 1, MWSHS_CMD_BUS, 0, bus);
    receive(0, 1, MWSHS_CMD_TORQUES, 0, torque);
    receive(0, 1, MWSHS_CMD_POWERS, 0, power);
    mwSHS_motor_t m;
    CHECK(mwSHS_snapshot(0, 1, &m) == 1);
    CHECK(m.axis_error == 0x12345678u && m.state == 8u && m.life == 0xfeu);
    CHECK(m.motor_err && m.encoder_err && m.controller_err && m.system_err && m.traj_done);
    CHECK(m.pos == 1.5f && m.vel == -2.25f);
    CHECK(m.error == UINT64_C(0x0807060504030201));
    CHECK(m.shadow_count == -1234 && m.count_in_cpr == 5678);
    CHECK(m.iq_set == 1.25f && m.iq_meas == -2.5f);
    CHECK(m.bus_v == 24.0f && m.bus_i == 3.0f);
    CHECK(m.torque_set == 0.125f && m.torque == -0.25f);
    CHECK(m.elec_power == 72.0f && m.mech_power == 60.0f);
    CHECK(m.rx_count == 8u);
    CHECK(mwSHS_get(1, 1)->rx_count == 0u && mwSHS_get(0, 2)->rx_count == 0u);
    receive(0, 1, MWSHS_CMD_TXSDO, 0, error);
    CHECK(mwSHS_get(0, 1)->rx_count == 8u);
}

static void learning(void) {
    reset();
    mwSHS_estop(0, 1);
    CHECK(calls == 2u && !sent[0].extended && sent[1].extended);
    CHECK(sent[0].id == 0x22u && sent[1].id == 0x22u);
    CHECK(sent[0].len == 8u && sent[1].len == 8u && !sent[0].fd && !sent[1].brs);
    CHECK(memcmp(sent[0].data, sent[1].data, 8u) == 0);
    receive(0, 1, MWSHS_CMD_IQ, 1, NULL); /* 其他响应不能学习帧类型。 */
    calls = 0; mwSHS_estop(0, 1);
    CHECK(calls == 2u);
    receive(0, 1, MWSHS_CMD_HEARTBEAT, 0, NULL);
    calls = 0; mwSHS_estop(0, 1);
    CHECK(calls == 1u && !sent[0].extended);
    receive(0, 1, MWSHS_CMD_ENCODER, 1, NULL);
    calls = 0; mwSHS_estop(0, 1);
    CHECK(calls == 1u && sent[0].extended);
    receive(0, 1, MWSHS_CMD_BUS, 0, NULL);
    calls = 0; mwSHS_estop(0, 1);
    CHECK(calls == 1u && sent[0].extended);
    calls = 0; mwSHS_estop(1, 1);
    CHECK(calls == 2u && sent_bus[0] == 1u); /* 总线独立。 */
    calls = 0; mwSHS_estop(0, 2);
    CHECK(calls == 2u); /* 节点独立。 */
    reset(); first_result = 0; mwSHS_estop(0, 1);
    CHECK(calls == 1u); /* 首次 FIFO 满，不继续兼容发送。 */
    reset(); first_result = -1; mwSHS_estop(0, 1);
    CHECK(calls == 2u); /* 原实现首次 HAL 失败仍会尝试扩展帧。 */
}

static void snapshot(void) {
    reset();
    const float pair[2] = {1.0f, -2.0f}, next[2] = {3.0f, 4.0f};
    receive(0, 1, MWSHS_CMD_ENCODER, 0, pair);
    mwSHS_motor_t m;
    test_primask = 0; test_critical_entries = 0;
    CHECK(mwSHS_snapshot(0, 1, &m) == 1);
    CHECK(test_primask == 0u && test_critical_entries == 1u);
    receive(0, 1, MWSHS_CMD_ENCODER, 0, next);
    CHECK(m.pos == 1.0f && m.vel == -2.0f && m.rx_count == 1u);
    test_primask = 1;
    CHECK(mwSHS_snapshot(0, 1, &m) == 1);
    CHECK(test_primask == 1u && test_critical_entries == 2u);
    CHECK(m.pos == 3.0f && m.vel == 4.0f && m.rx_count == 2u);
    test_primask = 0;
    CHECK(mwSHS_snapshot(MWSHS_BUS_NUM, 1, &m) == 0);
    const mwSHS_motor_t zero = {0};
    CHECK(memcmp(&m, &zero, sizeof(m)) == 0);
    CHECK(mwSHS_snapshot(0, MWSHS_NODE_NUM, &m) == 0);
    CHECK(mwSHS_snapshot(0, 1, NULL) == 0);
    CHECK(test_critical_entries == 2u);
}

static void boundaries(void) {
    reset();
    mwSHS_frame_t f = {.id = 0x21, .len = 7u};
    mwSHS_recv(0, &f);
    f.len = 8u; f.id = 0x800u; mwSHS_recv(0, &f);
    f.id = MWSHS_NODE_NUM << 5; mwSHS_recv(0, &f);
    f.id = 0x21; mwSHS_recv(MWSHS_BUS_NUM, &f); mwSHS_recv(0, NULL);
    CHECK(mwSHS_get(0, 1)->rx_count == 0u);
    CHECK(mwSHS_get(MWSHS_BUS_NUM, 1) == NULL && mwSHS_get(0, MWSHS_NODE_NUM) == NULL);
    mwSHS_send(MWSHS_BUS_NUM, 1, 1, NULL, 0);
    mwSHS_send(0, MWSHS_NODE_NUM, 1, NULL, 0);
    mwSHS_send(0, 1, 32, NULL, 0);
    CHECK(calls == 0u);
    mwSHS_init(NULL); mwSHS_estop(0, 1); CHECK(calls == 0u);
}

static void commands(void) {
    reset();
    receive(1, 4, MWSHS_CMD_HEARTBEAT, 0, NULL);
    mwSHS_vel(1, 4, 1.5f, -2.25f);
    const uint8_t velocity[8] = {0, 0, 0xc0, 0x3f, 0, 0, 0x10, 0xc0};
    CHECK(calls == 1u && sent[0].id == 0x8du && sent_bus[0] == 1u);
    CHECK(memcmp(sent[0].data, velocity, 8u) == 0);
    calls = 0; mwSHS_pos(1, 4, 1.5f, -123, 456);
    const uint8_t position[8] = {0, 0, 0xc0, 0x3f, 0x85, 0xff, 0xc8, 1};
    CHECK(sent[0].id == 0x8cu && memcmp(sent[0].data, position, 8u) == 0);
    calls = 0; mwSHS_torque(1, 4, -2.25f);
    const uint8_t torque[8] = {0, 0, 0x10, 0xc0, 0, 0, 0, 0};
    CHECK(sent[0].id == 0x8eu && memcmp(sent[0].data, torque, 8u) == 0);
    calls = 0; mwSHS_set_mode(1, 4, MWSHS_CTRL_TORQUE, MWSHS_INPUT_DIRECT);
    const uint8_t mode[8] = {1, 0, 0, 0, 1, 0, 0, 0};
    CHECK(sent[0].id == 0x8bu && memcmp(sent[0].data, mode, 8u) == 0);
    calls = 0; mwSHS_set_state(1, 4, MWSHS_STATE_CLOSED_LOOP);
    const uint8_t state[8] = {8, 0, 0, 0, 0, 0, 0, 0};
    CHECK(sent[0].id == 0x87u && memcmp(sent[0].data, state, 8u) == 0);
    const uint8_t long_data[10] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
    calls = 0; mwSHS_send(1, 4, MWSHS_CMD_RXSDO, long_data, 10);
    CHECK(memcmp(sent[0].data, long_data, 8u) == 0);
}

int main(void) {
    feedback(); learning(); snapshot(); boundaries(); commands();
    printf("Scenarios: 5; PASS: %u; FAIL: %u\n", passed, failed);
    return failed != 0u;
}
