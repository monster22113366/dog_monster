/* 真实 App + Component，替换 CAN 发送与时钟；不连接硬件。 */
#include "app_motorQZB.c"
#include "mwQZB_reference.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static unsigned passed, failed, scenarios;
static const char *case_name;
#define CHECK(x) do { if (x) ++passed; else { ++failed; printf("FAIL %s:%d: %s\n", case_name, __LINE__, #x); } } while (0)
uint32_t test_primask, test_critical_entries;
volatile uint8_t g_motorSHS_kill;
static uint32_t now;
static struct { bsp_can_frame_t f; uint32_t time; int result; } tx[4096];
static unsigned tx_count;
static uint32_t fail_id;
static int fail_result, fail_cmd;
static uint8_t fail_all;
/* 8 槽 FIFO：每个 2 ms tick 默认排空 15 帧，0 表示无 ACK 堵死。 */
static uint8_t fifo_enabled, fifo_feedback[4];
static bsp_can_frame_t fifo[8];
static unsigned fifo_head, fifo_used, fifo_drain, fifo_full;
static unsigned tick_queued, peak_queued, tick_motor[4], tick_attempts[4];
static uint8_t mutate_inputs;
static bsp_can_rx_fn callback;
uint32_t HAL_GetTick(void) { return now; }
void bsp_can_set_rx_callback(uint8_t bus, bsp_can_rx_fn fn)
{ CHECK(bus == BSP_CAN_BUS3); callback = fn; }
int bsp_can_send(uint8_t bus, const bsp_can_frame_t *f)
{
    CHECK(bus == BSP_CAN_BUS3 && f->len == 8 && f->fd == 1 && f->brs == 0 && !f->extended);
    CHECK(test_primask == 0); /* 浮点计算和发送不能关中断。 */
    if (f->id >= 0x101 && f->id <= 0x104) CHECK(f->data[7] != MWQZB_STATE_ZERO);
    if (f->id >= 0x601 && f->id <= 0x604) CHECK(f->data[1] == 11 && f->data[6] == 0x15);
    CHECK(tx_count < 4096);
    if (tx_count < 4096) { tx[tx_count].f = *f; tx[tx_count++].time = now; }
    if (mutate_inputs && f->id == 0x201) {
        mutate_inputs = 0;
        g_motorQZB[1].tq = 2;
        g_motorQZB[1].pos_kp = 300;
    }
    int result = (fail_all || (f->id == fail_id && (fail_cmd < 0 || f->data[7] == fail_cmd))) ? fail_result : 1;
    if (fifo_enabled) {
        unsigned motor = (f->id & 0xffu) - 1u;
        CHECK(motor < 4);
        ++tick_attempts[motor];
        if (result == 1) {
            if (fifo_used == 8) { ++fifo_full; result = 0; }
            else {
                fifo[(fifo_head + fifo_used++) % 8] = *f;
                ++tick_motor[motor];
                if (++tick_queued > peak_queued) peak_queued = tick_queued;
            }
        }
    }
    if (tx_count) tx[tx_count - 1].result = result;
    return result;
}
static unsigned count(uint32_t id, int cmd)
{
    unsigned n = 0;
    for (unsigned j = 0; j < tx_count; ++j)
        if (tx[j].f.id == id && (cmd < 0 || tx[j].f.data[7] == cmd)) ++n;
    return n;
}
static const bsp_can_frame_t *last(uint32_t id)
{
    for (unsigned j = tx_count; j > 0; --j)
        if (tx[j - 1].f.id == id) return &tx[j - 1].f;
    CHECK(0);
    static const bsp_can_frame_t empty = {0};
    return &empty;
}
static void feedback_id(uint8_t id, uint16_t status)
{
    /* 位置固定 raw=0x9000，不借用生产封包。 */
    bsp_can_frame_t f = {.id=id, .len=8, .fd=1, .brs=1,
        .data={0x90,0,0x7F,0xF7,0xFF,65,0,0}};
    f.data[6] = (uint8_t)(status >> 8); f.data[7] = (uint8_t)status;
    callback(BSP_CAN_BUS3, &f);
}
static void feedback(uint16_t status) { feedback_id(1, status); }
static void reply_id(uint8_t id, uint8_t index, uint32_t raw)
{
    bsp_can_frame_t f = {.id=0x600u+id, .len=8, .data={0,0,0,0,0,0,0,0xFF}};
    f.data[0] = id; f.data[1] = index;
    for (unsigned j = 0; j < 4; ++j) f.data[j + 2] = (uint8_t)(raw >> (j * 8));
    callback(BSP_CAN_BUS3, &f);
}
static void reply(uint8_t index, uint32_t raw) { reply_id(1, index, raw); }
static void tick(void)
{
    now += 2;
    if (fifo_enabled) {
        tick_queued = 0;
        memset(tick_motor, 0, sizeof(tick_motor));
        memset(tick_attempts, 0, sizeof(tick_attempts));
        for (unsigned n = 0; n < fifo_drain && fifo_used; ++n) {
            bsp_can_frame_t f = fifo[fifo_head];
            fifo_head = (fifo_head + 1) % 8; --fifo_used;
            uint8_t id = (uint8_t)(f.id & 0xffu);
            if ((f.id & 0xf00u) == MWQZB_STATE_ID_BASE) {
                if (f.data[7] == MWQZB_STATE_ENABLE) fifo_feedback[id - 1] = 1;
                if (f.data[7] == MWQZB_STATE_DISABLE) fifo_feedback[id - 1] = 0;
            } else if ((f.id & 0xf00u) == MWQZB_PARAM_ID_BASE) reply_id(id, 11, 2);
        }
        for (uint8_t id = 1; id <= 4; ++id) feedback_id(id, fifo_feedback[id - 1]);
    }
    app_motorQZB_tick();
}
static void reset(void)
{
    fifo_enabled = fail_all = 0;
    fifo_head = fifo_used = fifo_full = tick_queued = peak_queued = 0;
    fifo_drain = 15;
    memset(fifo_feedback, 0, sizeof(fifo_feedback));
    now = 100; tx_count = 0; fail_id = 0; fail_result = 0; fail_cmd = -1;
    test_primask = 0; g_motorSHS_kill = 0; mutate_inputs = 0;
    CHECK(app_motorQZB_init() == 1 && callback == qzb_rx);
}
static void online(void)
{
    reset(); feedback(0); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_IDLE && g_motorQZB[0].online);
}
static void config(uint8_t mode)
{
    online(); g_motorQZB[0].mode = mode; g_motorQZB[0].enable = 1; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG && g_motorQZB[0].active_mode == 0);
    CHECK(count(0x601, -1) == 1 && count(0x101, MWQZB_STATE_ENABLE) == 0 && count(0x201, -1) == 0);
    const bsp_can_frame_t *p = last(0x601);
    CHECK(p->data[0] == 0x67 && p->data[1] == 11 && p->data[6] == 0x15 && p->data[7] == 0x76);
    CHECK(p->data[2] == 2);
}
static void enabling(uint8_t mode)
{
    config(mode);
    unsigned before = tx_count;
    reply(11, 2); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_ENABLING);
    CHECK(tx[before].f.id == 0x201 && tx[before + 1].f.id == 0x101);
    CHECK(tx[before + 1].f.data[7] == MWQZB_STATE_ENABLE);
    uint8_t expected[8];
    {
        /* 安全位置转码允许 float 往返 1 LSB，其他字段严格为零目标。 */
        reference_mit(expected, g_motorQZB[0].fb.pos, 0, 0, 0, 0);
        unsigned raw = (tx[before].f.data[0] << 8) | tx[before].f.data[1];
        CHECK(raw == 0x9000 || raw == 0x8FFF);
        expected[0] = tx[before].f.data[0]; expected[1] = tx[before].f.data[1];
    }
    CHECK(memcmp(tx[before].f.data, expected, 8) == 0);
}
static void running(uint8_t mode)
{
    enabling(mode); feedback(1); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_RUN && g_motorQZB[0].fault == APP_QZB_FAULT_NONE);
}
static void expect_fault(app_motorQZB_fault_t code)
{
    CHECK(g_motorQZB[0].phase == APP_QZB_FAULT && g_motorQZB[0].fault == code);
    CHECK(last(0x101)->data[7] == MWQZB_STATE_DISABLE);
}
static void expect_mit(float pos, float kp, float kd, float tq)
{
    uint8_t expected[8]; reference_mit(expected, pos, 0, kp, kd, tq);
    CHECK(memcmp(last(0x201)->data, expected, 8) == 0);
}
/* 仅反馈位置允许 float 往返 1 LSB；其余字段仍与独立参考逐字节一致。 */
static void expect_feedback_mit(float kp, float kd)
{
    uint8_t expected[8];
    reference_mit(expected, g_motorQZB[0].fb.pos, 0, kp, kd, 0);
    const uint8_t *actual = last(0x201)->data;
    int raw = (actual[0] << 8) | actual[1];
    int ref = (expected[0] << 8) | expected[1];
    CHECK(raw - ref >= -1 && raw - ref <= 1);
    CHECK(memcmp(actual + 2, expected + 2, 6) == 0);
}
static void expect_vel(float vel, float kd)
{
    uint8_t expected[8]; reference_mit(expected, 0, vel, 0, kd, 0);
    CHECK(memcmp(last(0x201)->data, expected, 8) == 0);
}
static void offline_keepalive(void)
{
    reset(); tick();
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(g_motorQZB[i].phase == APP_QZB_OFFLINE && !g_motorQZB[i].online);
        CHECK(count(0x101 + i, MWQZB_STATE_DISABLE) == 1);
    }
    for (unsigned j = 0; j < 9; ++j) tick();
    CHECK(count(0x101, MWQZB_STATE_DISABLE) == 1);
    tick(); CHECK(count(0x101, MWQZB_STATE_DISABLE) == 2);
    CHECK(tx[4].time - tx[0].time == 20);
    feedback(0); tick(); CHECK(g_motorQZB[0].phase == APP_QZB_IDLE);
    now += 20; tick(); CHECK(last(0x101)->data[7] == MWQZB_STATE_DISABLE);
}
static void torque_path(void)
{
    running(MOTORQZB_MODE_TORQUE);
    g_motorQZB[0].tq = 1.25f; g_motorQZB[0].pos_kp = 123;
    g_motorQZB[0].pos_kd = 2; g_motorQZB[0].pos = 4; g_motorQZB[0].vel = 3;
    unsigned before = count(0x201, -1);
    tick(); expect_mit(0, 0, 0, 1.25f);
    tick(); CHECK(count(0x201, -1) == before + 2);
    CHECK(g_motorQZB[0].active_mode == MWQZB_MODE_MIT);
}
static void position_path(void)
{
    enabling(MOTORQZB_MODE_POSITION);
    g_motorQZB[0].pos = -10; feedback(1); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_RUN && g_motorQZB[0].pos == g_motorQZB[0].fb.pos);
    g_motorQZB[0].pos = 3.25f; g_motorQZB[0].pos_kp = 123; g_motorQZB[0].pos_kd = 1.2f;
    g_motorQZB[0].tq = 2; g_motorQZB[0].vel = 4;
    tick(); expect_mit(3.25f, APP_MOTORQZB_POS_KP_LIMIT, APP_MOTORQZB_POS_KD_LIMIT, 0);
}
static void velocity_path(void)
{
    running(MOTORQZB_MODE_SPEED);
    CHECK(count(0x601, -1) == 1); /* 首次仅确认参数 11=MIT。 */
    g_motorQZB[0].vel = 6.25f; g_motorQZB[0].vel_kd = 1.2f;
    g_motorQZB[0].pos = -10; g_motorQZB[0].tq = 2;
    tick(); expect_vel(6.25f, 1.2f);
    CHECK(g_motorQZB[0].active_mode == MWQZB_MODE_MIT);
    CHECK(count(0x601, -1) == 1);
}
static void speed_cached_mit(void)
{
    running(MOTORQZB_MODE_TORQUE);
    g_motorQZB[0].enable = 0; tick(); feedback(0); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_IDLE);
    tx_count = 0;
    g_motorQZB[0].mode = MOTORQZB_MODE_SPEED;
    g_motorQZB[0].vel = 7; g_motorQZB[0].enable = 1; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_ENABLING);
    expect_feedback_mit(0, 0);
    feedback(1); tick(); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_RUN);
    expect_vel(7, APP_MOTORQZB_VEL_KD_DEFAULT);
    CHECK(count(0x601, -1) == 0);
}
static void switch_to(uint8_t mode)
{
    unsigned p = count(0x601, -1), controls = count(0x201, -1);
    unsigned states = count(0x101, -1);
    g_motorQZB[0].pos = -10; g_motorQZB[0].vel = 6;
    g_motorQZB[0].vel_kd = 0.8f; g_motorQZB[0].tq = 1.25f;
    g_motorQZB[0].mode = mode; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_RUN && g_motorQZB[0].active_mode == MWQZB_MODE_MIT);
    CHECK(count(0x101, -1) == states && count(0x601, -1) == p);
    CHECK(count(0x201, -1) == controls + 1);
    if (mode == MOTORQZB_MODE_POSITION) {
        CHECK(g_motorQZB[0].pos == g_motorQZB[0].fb.pos);
        expect_feedback_mit(APP_MOTORQZB_POS_KP_DEFAULT, APP_MOTORQZB_POS_KD_DEFAULT);
        g_motorQZB[0].pos = 2;
        tick(); expect_mit(2, APP_MOTORQZB_POS_KP_DEFAULT, APP_MOTORQZB_POS_KD_DEFAULT, 0);
    } else {
        if (mode == MOTORQZB_MODE_SPEED) expect_vel(6, 0.8f);
        else expect_mit(0, 0, 0, 1.25f);
        CHECK(g_motorQZB[0].vel == 6 && g_motorQZB[0].pos == -10);
        tick();
    }
    CHECK(g_motorQZB[0].phase == APP_QZB_RUN);
    CHECK(count(0x101, -1) == states && count(0x601, -1) == p);
    CHECK(count(0x201, -1) == controls + 2);
}
static void mode_switches(void)
{
    running(MOTORQZB_MODE_TORQUE);
    /* 连续覆盖全部六个方向，也检查 requested 随切换同步。 */
    switch_to(MOTORQZB_MODE_SPEED);
    switch_to(MOTORQZB_MODE_POSITION);
    switch_to(MOTORQZB_MODE_SPEED);
    switch_to(MOTORQZB_MODE_TORQUE);
    switch_to(MOTORQZB_MODE_POSITION);
    switch_to(MOTORQZB_MODE_TORQUE);
}
static void saturated_feedback_switch(void)
{
    for (unsigned negative = 0; negative < 2; ++negative) {
        running(MOTORQZB_MODE_TORQUE);
        bsp_can_frame_t f = {.id=1, .len=8,
            .data={0,0,0x7F,0xF7,0xFF,65,0,1}};
        f.data[0] = f.data[1] = negative ? 0 : 0xFF;
        callback(BSP_CAN_BUS3, &f);
        switch_to(MOTORQZB_MODE_SPEED); /* 速度帧位置必须为零。 */
        switch_to(MOTORQZB_MODE_POSITION);
        CHECK(g_motorQZB[0].fb.pos == (negative ? -12.5f : 12.5f));
    }
}
static void mode_changes_before_run(void)
{
    config(MOTORQZB_MODE_TORQUE);
    unsigned states = count(0x101, -1);
    g_motorQZB[0].mode = MOTORQZB_MODE_SPEED; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG);
    CHECK(count(0x601, -1) == 1 && count(0x101, -1) == states);
    reply(11, 2); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_ENABLING);
    unsigned disables = count(0x101, MWQZB_STATE_DISABLE);
    g_motorQZB[0].mode = MOTORQZB_MODE_POSITION;
    g_motorQZB[0].pos = -10; feedback(1); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_RUN);
    CHECK(g_motorQZB[0].pos == g_motorQZB[0].fb.pos);
    expect_feedback_mit(0, 0);
    g_motorQZB[0].pos = 2; tick();
    expect_mit(2, APP_MOTORQZB_POS_KP_DEFAULT, APP_MOTORQZB_POS_KD_DEFAULT, 0);
    CHECK(count(0x601, -1) == 1 && count(0x101, MWQZB_STATE_DISABLE) == disables);
}
static void parameter_failures(void)
{
    config(MOTORQZB_MODE_TORQUE);
    for (unsigned j = 0; j < 9; ++j) tick();
    CHECK(count(0x601, -1) == 1);
    tick(); CHECK(count(0x601, -1) == 2 && count(0x101, MWQZB_STATE_DISABLE) >= 2);
    now += 500; feedback(0); tick(); expect_fault(APP_QZB_FAULT_PARAM_TIMEOUT);
    config(MOTORQZB_MODE_SPEED); reply(11, 3); tick(); expect_fault(APP_QZB_FAULT_MODE_MISMATCH);
    online(); reply(11, 2);
    g_motorQZB[0].enable = 1; tick(); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG); /* 旧回包不能代替本次确认。 */
    reply(12, 2); tick(); CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG);
    reply(11, 2); tick(); CHECK(g_motorQZB[0].phase == APP_QZB_ENABLING);
}
static void enabling_retry_timeout(void)
{
    enabling(MOTORQZB_MODE_SPEED);
    unsigned n = count(0x201, -1);
    for (unsigned j = 0; j < 9; ++j) tick();
    CHECK(count(0x201, -1) == n + 9 && count(0x101, MWQZB_STATE_ENABLE) == 1);
    tick(); CHECK(count(0x101, MWQZB_STATE_ENABLE) == 2);
    now += 500; feedback(0); tick(); expect_fault(APP_QZB_FAULT_ENABLE_TIMEOUT);
}
static void disable_timeout(void)
{
    running(MOTORQZB_MODE_TORQUE);
    g_motorQZB[0].enable = 0; tick();
    now += 500; feedback(1); tick(); expect_fault(APP_QZB_FAULT_DISABLE_TIMEOUT);
}
static void motor_and_lost_enable(void)
{
    running(MOTORQZB_MODE_TORQUE); feedback(0); tick(); expect_fault(APP_QZB_FAULT_LOST_ENABLE);
    running(MOTORQZB_MODE_TORQUE); feedback(0x101); tick(); expect_fault(APP_QZB_FAULT_MOTOR);
    online(); feedback(0x100); tick(); expect_fault(APP_QZB_FAULT_MOTOR);
    enabling(MOTORQZB_MODE_SPEED); feedback(0x100); tick(); expect_fault(APP_QZB_FAULT_MOTOR);
    running(MOTORQZB_MODE_TORQUE); feedback(0x21); tick(); CHECK(g_motorQZB[0].phase == APP_QZB_RUN);
}
static void offline_rearm(void)
{
    running(MOTORQZB_MODE_TORQUE);
    now += 197; app_motorQZB_tick(); CHECK(g_motorQZB[0].online); /* 反馈已有 2 ms，合计 199。 */
    ++now; reply(11, 2); app_motorQZB_tick();
    CHECK(!g_motorQZB[0].online && g_motorQZB[0].phase == APP_QZB_OFFLINE);
    CHECK(g_motorQZB[0].fault == APP_QZB_FAULT_OFFLINE && g_motorQZB[0].active_mode == 0);
    CHECK(last(0x101)->data[7] == MWQZB_STATE_DISABLE);
    feedback(0); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_IDLE && g_motorQZB[0].fault == APP_QZB_FAULT_NONE);
    tick(); CHECK(g_motorQZB[0].phase == APP_QZB_IDLE);
    g_motorQZB[0].enable = 0; tick(); g_motorQZB[0].enable = 1; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG);
}
static void tx_failure_check(int result)
{
    tick();
    if (result == 0) {
        CHECK(g_motorQZB[0].phase != APP_QZB_FAULT && g_motorQZB[0].tx_busy > 0);
        fail_all = 1;
        feedback(g_motorQZB[0].fb.enabled); tick();
        now += APP_MOTORQZB_TX_BUSY_MS;
        feedback(g_motorQZB[0].fb.enabled); tick();
    }
    expect_fault(APP_QZB_FAULT_TX);
}
static void transmit_failures(void)
{
    const int results[] = {0,-1};
    for (unsigned j = 0; j < 2; ++j) {
        running(MOTORQZB_MODE_TORQUE); fail_id = 0x201; fail_result = results[j];
        tx_failure_check(results[j]);
        online(); fail_id = 0x601; fail_result = results[j];
        g_motorQZB[0].enable = 1; tx_failure_check(results[j]);
        config(MOTORQZB_MODE_TORQUE); fail_id = 0x101; fail_cmd = MWQZB_STATE_ENABLE; fail_result = results[j];
        reply(11,2); tx_failure_check(results[j]);
        running(MOTORQZB_MODE_TORQUE); fail_id = 0x101; fail_result = results[j];
        g_motorQZB[0].enable = 0; tx_failure_check(results[j]);
    }
}
static void fault_rearm(void)
{
    running(MOTORQZB_MODE_TORQUE); feedback(0); tick(); expect_fault(APP_QZB_FAULT_LOST_ENABLE);
    tick(); expect_fault(APP_QZB_FAULT_LOST_ENABLE);
    g_motorQZB[0].enable = 0; tick(); CHECK(g_motorQZB[0].phase == APP_QZB_IDLE);
    g_motorQZB[0].enable = 1; tick(); CHECK(g_motorQZB[0].phase == APP_QZB_ENABLING);
    reset(); g_motorQZB[0].enable = 1; feedback(0); tick(); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_IDLE && count(0x601, -1) == 0);
    g_motorQZB[0].enable = 0; tick(); g_motorQZB[0].enable = 1; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG);
}
static void limits(void)
{
    running(MOTORQZB_MODE_TORQUE); g_motorQZB[0].tq = 100; tick(); expect_mit(0,0,0,3);
    g_motorQZB[0].tq = -100; tick(); expect_mit(0,0,0,-3);
    running(MOTORQZB_MODE_SPEED);
    g_motorQZB[0].vel = 100; g_motorQZB[0].vel_kd = 100;
    tick(); expect_vel(60,2);
    g_motorQZB[0].vel = -100; g_motorQZB[0].vel_kd = -1;
    tick(); expect_vel(-60,0);
    running(MOTORQZB_MODE_POSITION);
    g_motorQZB[0].pos = 100; g_motorQZB[0].pos_kp = 999; g_motorQZB[0].pos_kd = 99;
    tick(); expect_mit(12.5f,APP_MOTORQZB_POS_KP_LIMIT,APP_MOTORQZB_POS_KD_LIMIT,0);
    g_motorQZB[0].pos = -100; g_motorQZB[0].pos_kp = -1; g_motorQZB[0].pos_kd = -1;
    tick(); expect_mit(-12.5f,0,0,0);
}
static void nonfinite_and_bad_mode(void)
{
    /* 所有输入即使当前模式未使用，也逐项检查 NaN 和正负 Inf。 */
    const float invalid[] = {NAN, INFINITY, -INFINITY};
    for (unsigned j = 0; j < 6; ++j) {
        for (unsigned k = 0; k < sizeof(invalid) / sizeof(invalid[0]); ++k) {
            running(MOTORQZB_MODE_TORQUE);
            volatile float *fields[] = {
                &g_motorQZB[0].tq, &g_motorQZB[0].vel, &g_motorQZB[0].pos,
                &g_motorQZB[0].pos_kp, &g_motorQZB[0].pos_kd,
                &g_motorQZB[0].vel_kd
            };
            *fields[j] = invalid[k];
            unsigned n = count(0x201, -1); tick(); expect_fault(APP_QZB_FAULT_BAD_COMMAND);
            CHECK(count(0x201, -1) == n);
        }
    }
    enabling(MOTORQZB_MODE_SPEED); g_motorQZB[0].vel_kd = -INFINITY;
    unsigned n = count(0x201,-1); tick(); expect_fault(APP_QZB_FAULT_BAD_COMMAND);
    CHECK(count(0x201,-1) == n);
    running(MOTORQZB_MODE_SPEED); g_motorQZB[0].vel_kd = NAN;
    n = count(0x201,-1); tick(); expect_fault(APP_QZB_FAULT_BAD_COMMAND);
    CHECK(count(0x201,-1) == n);
    online(); g_motorQZB[0].enable = 1; g_motorQZB[0].mode = 0; tick(); expect_fault(APP_QZB_FAULT_BAD_MODE);
}
static void clear_once(void)
{
    running(MOTORQZB_MODE_TORQUE); g_motorQZB[0].clear_error = 1;
    tick(); CHECK(count(0x101, MWQZB_STATE_CLEAR) == 1 && g_motorQZB[0].clear_error == 1);
    g_motorQZB[0].enable = 0; tick();
    CHECK(count(0x101, MWQZB_STATE_CLEAR) == 1);
    feedback(0x100); tick(); expect_fault(APP_QZB_FAULT_MOTOR);
    CHECK(count(0x101, MWQZB_STATE_CLEAR) == 2 && g_motorQZB[0].clear_error == 0);
    tick(); CHECK(count(0x101, MWQZB_STATE_CLEAR) == 2); expect_fault(APP_QZB_FAULT_MOTOR);
    feedback(0); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_IDLE && g_motorQZB[0].fault == APP_QZB_FAULT_NONE);
    g_motorQZB[0].clear_error = 1; fail_id = 0x101; fail_cmd = MWQZB_STATE_CLEAR; fail_result = -1; tick();
    expect_fault(APP_QZB_FAULT_TX); CHECK(g_motorQZB[0].clear_error == 1);
}
static void shared_kill(void)
{
    reset();
    for (uint8_t id = 1; id <= 4; ++id) feedback_id(id, 0);
    tick();
    for (unsigned i = 0; i < 4; ++i) g_motorQZB[i].enable = 1;
    tick();
    for (uint8_t id = 1; id <= 4; ++id) reply_id(id, 11, 2);
    tick();
    for (uint8_t id = 1; id <= 4; ++id) feedback_id(id, 1);
    tick();
    for (unsigned i = 0; i < 4; ++i) CHECK(g_motorQZB[i].phase == APP_QZB_RUN);
    g_motorSHS_kill = 1; tick();
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(g_motorQZB[i].phase == APP_QZB_FAULT && g_motorQZB[i].fault == APP_QZB_FAULT_KILLED);
        CHECK(last(0x101+i)->data[7] == MWQZB_STATE_DISABLE);
    }
    g_motorQZB[0].enable = 0; feedback(0); tick();
    g_motorQZB[0].enable = 1; g_motorSHS_kill = 0; tick(); expect_fault(APP_QZB_FAULT_KILLED);
    g_motorQZB[0].enable = 0; tick(); CHECK(g_motorQZB[0].phase == APP_QZB_IDLE);
    g_motorQZB[0].enable = 1; tick(); CHECK(g_motorQZB[0].phase == APP_QZB_ENABLING);
}
static void kill_pulse(void)
{
    running(MOTORQZB_MODE_TORQUE); app_motorQZB_kill(); app_motorQZB_kill_release();
    tick(); expect_fault(APP_QZB_FAULT_KILLED);
    feedback(0); tick(); expect_fault(APP_QZB_FAULT_KILLED);
    g_motorQZB[0].enable = 0; tick(); CHECK(g_motorQZB[0].phase == APP_QZB_IDLE);
}
static void cancelled_config(void)
{
    config(MOTORQZB_MODE_SPEED); g_motorQZB[0].enable = 0; tick(); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_IDLE && count(0x101, MWQZB_STATE_ENABLE) == 0);
    g_motorQZB[0].mode = MOTORQZB_MODE_TORQUE; g_motorQZB[0].enable = 1; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG && last(0x601)->data[2] == 2);
    reply(11,3); tick(); expect_fault(APP_QZB_FAULT_MODE_MISMATCH);
}
static void mode_cache_after_timeout(void)
{
    running(MOTORQZB_MODE_TORQUE);
    now += APP_MOTORQZB_RX_TIMEOUT_MS; tick();
    CHECK(g_motorQZB[0].active_mode == 0);
    g_motorQZB[0].enable = 0; feedback(0); tick();
    g_motorQZB[0].mode = MOTORQZB_MODE_SPEED; g_motorQZB[0].enable = 1; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG && g_motorQZB[0].active_mode == 0);
    now += 500; feedback(0); tick(); expect_fault(APP_QZB_FAULT_PARAM_TIMEOUT);
    g_motorQZB[0].enable = 0; tick();
    g_motorQZB[0].mode = MOTORQZB_MODE_TORQUE; g_motorQZB[0].enable = 1;
    unsigned n = count(0x601,-1); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG && count(0x601,-1) == n+1);
    CHECK(last(0x601)->data[2] == 2); /* 不能复用离线前的 MIT 确认或超时事务。 */
}
static void idle_waits_disabled(void)
{
    online(); feedback(1); g_motorQZB[0].enable = 1;
    tick(); now += 20; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_IDLE && count(0x601,-1) == 0);
    CHECK(last(0x101)->data[7] == MWQZB_STATE_DISABLE);
    feedback(0); tick(); CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG);
}
static void snapshot_and_four_nodes(void)
{
    reset();
    for (uint8_t id=1; id<=4; ++id) feedback_id(id,0);
    tick();
    for (unsigned i=0; i<4; ++i) { g_motorQZB[i].enable=1; g_motorQZB[i].tq=1; }
    tick();
    for (uint8_t id=1; id<=4; ++id) reply_id(id,11,2);
    tick();
    for (uint8_t id=1; id<=4; ++id) feedback_id(id,1);
    tick(); mutate_inputs=1; tick();
    uint8_t expected[8]; reference_mit(expected,0,0,0,0,1);
    for (unsigned i=0; i<4; ++i) CHECK(memcmp(last(0x201+i)->data,expected,8)==0);
    tick(); reference_mit(expected,0,0,0,0,2);
    CHECK(memcmp(last(0x202)->data,expected,8)==0 && g_motorQZB[1].pos_kp==300);
}
static void timer_wrap(void)
{
    reset(); now=UINT32_MAX-10; feedback(0); tick();
    CHECK(g_motorQZB[0].online);
    now+=20; tick(); CHECK(g_motorQZB[0].online);
    CHECK(last(0x101)->data[7]==MWQZB_STATE_DISABLE);
    now+=200; tick(); CHECK(g_motorQZB[0].phase==APP_QZB_OFFLINE);
}
static void gain_defaults(void)
{
    reset();
    for (unsigned i = 0; i < APP_MOTORQZB_COUNT; ++i) {
        CHECK(g_motorQZB[i].pos_kp == APP_MOTORQZB_POS_KP_DEFAULT);
        CHECK(g_motorQZB[i].pos_kd == APP_MOTORQZB_POS_KD_DEFAULT);
        CHECK(g_motorQZB[i].vel_kd == APP_MOTORQZB_VEL_KD_DEFAULT);
        CHECK(g_motorQZB[i].mode == MOTORQZB_MODE_TORQUE && !g_motorQZB[i].enable);
    }
    running(MOTORQZB_MODE_POSITION);
    g_motorQZB[0].pos = 1.25f;
    tick(); expect_mit(1.25f, APP_MOTORQZB_POS_KP_DEFAULT, APP_MOTORQZB_POS_KD_DEFAULT, 0);
}
static void position_gain_limits(void)
{
    running(MOTORQZB_MODE_POSITION);
    g_motorQZB[0].pos = 2;
    g_motorQZB[0].pos_kp = 500; g_motorQZB[0].pos_kd = 5;
    g_motorQZB[0].vel_kd = 4;
    tick(); expect_mit(2, 5.0f, 0.5f, 0);
    g_motorQZB[0].pos_kp = -1;
    tick(); expect_mit(2, 0, 0.5f, 0);

    running(MOTORQZB_MODE_TORQUE);
    g_motorQZB[0].pos_kp = 500; g_motorQZB[0].pos_kd = 5;
    g_motorQZB[0].tq = 1;
    tick(); expect_mit(0, 0, 0, 1);

    running(MOTORQZB_MODE_SPEED);
    g_motorQZB[0].pos_kp = 500; g_motorQZB[0].pos_kd = 5;
    g_motorQZB[0].vel_kd = 2;
    g_motorQZB[0].vel = 3;
    tick(); expect_vel(3, 2);
}
static void motor_fault_rearm(void)
{
    running(MOTORQZB_MODE_TORQUE);
    unsigned n = count(0x201, -1);
    feedback(0x100); tick(); expect_fault(APP_QZB_FAULT_MOTOR);
    g_motorQZB[0].enable = 0; feedback(1); tick(); expect_fault(APP_QZB_FAULT_MOTOR);
    g_motorQZB[0].enable = 1;
    feedback(0); tick(); expect_fault(APP_QZB_FAULT_MOTOR);
    tick(); expect_fault(APP_QZB_FAULT_MOTOR);
    CHECK(count(0x201, -1) == n);
    g_motorQZB[0].enable = 0; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_IDLE && g_motorQZB[0].fault == APP_QZB_FAULT_NONE);
    tick(); CHECK(count(0x201, -1) == n);
    g_motorQZB[0].enable = 1; tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_ENABLING);
    feedback(1); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_RUN && g_motorQZB[0].fault == APP_QZB_FAULT_NONE);
}

static void boot_clear(void)
{
    reset();
    for (unsigned i = 0; i < 4; ++i) CHECK(g_motorQZB[i].clear_error == 1);
    for (unsigned j = 0; j < 20; ++j) tick();
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(count(0x101 + i, MWQZB_STATE_CLEAR) == 0 && g_motorQZB[i].clear_error == 1);
        feedback_id((uint8_t)(i + 1), 0);
    }
    unsigned before = tx_count;
    tick();
    const uint8_t expected[8] = {255,255,255,255,255,255,255,251};
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(count(0x101 + i, MWQZB_STATE_CLEAR) == 1 && !g_motorQZB[i].clear_error);
        CHECK(tx[before + 2*i].f.id == 0x101 + i);
        CHECK(memcmp(tx[before + 2*i].f.data, expected, 8) == 0);
        CHECK(tx[before + 2*i + 1].f.id == 0x101 + i);
        CHECK(tx[before + 2*i + 1].f.data[7] == MWQZB_STATE_DISABLE);
    }
    for (unsigned j = 0; j < 20; ++j) tick();
    for (unsigned i = 0; i < 4; ++i) CHECK(count(0x101 + i, MWQZB_STATE_CLEAR) == 1);
    /* 首次在线已失能：第一拍清错，后续不重复。 */
    online(); CHECK(count(0x101, MWQZB_STATE_CLEAR) == 1);
    tick(); CHECK(count(0x101, MWQZB_STATE_CLEAR) == 1);
}
static void boot_fault_clear(void)
{
    reset(); feedback(0x2000); tick(); expect_fault(APP_QZB_FAULT_MOTOR);
    CHECK(count(0x101, MWQZB_STATE_CLEAR) == 1 && !g_motorQZB[0].clear_error);
    tick(); expect_fault(APP_QZB_FAULT_MOTOR);
    CHECK(count(0x101, MWQZB_STATE_CLEAR) == 1);
    feedback(0); tick();
    CHECK(g_motorQZB[0].phase == APP_QZB_IDLE && g_motorQZB[0].fault == APP_QZB_FAULT_NONE);
}
static void requested_clear(void)
{
    running(MOTORQZB_MODE_TORQUE);
    unsigned entries = test_critical_entries;
    app_motorQZB_request_clear();
    CHECK(test_critical_entries == entries + 1 && test_primask == 0);
    for (unsigned i = 0; i < 4; ++i) CHECK(g_motorQZB[i].clear_error == 1);
    tick(); CHECK(count(0x101, MWQZB_STATE_CLEAR) == 1 && g_motorQZB[0].clear_error);
    CHECK(g_motorQZB[0].phase == APP_QZB_RUN);
    g_motorQZB[0].enable = 0; tick();
    CHECK(count(0x101, MWQZB_STATE_CLEAR) == 1 && g_motorQZB[0].clear_error);
    feedback(0); tick();
    CHECK(count(0x101, MWQZB_STATE_CLEAR) == 2 && !g_motorQZB[0].clear_error);
    tick(); CHECK(count(0x101, MWQZB_STATE_CLEAR) == 2);
    test_primask = 1; app_motorQZB_request_clear(); CHECK(test_primask == 1);
    test_primask = 0;
}

enum tx_site {
    IDLE_STOP, IDLE_CONTROL, IDLE_ENABLE, CONFIG_STOP, CONFIG_PARAM,
    CONFIG_CONTROL, CONFIG_ENABLE, ENABLING_CONTROL, ENABLING_ENABLE,
    RUN_CONTROL, STOP_FIRST, STOP_RETRY, CLEAR, TX_SITES
};
static void prepare_site(enum tx_site site)
{
    if (site <= IDLE_ENABLE || site == CLEAR) {
        online();
        if (site == IDLE_STOP) now += APP_MOTORQZB_RETRY_MS;
        else if (site == CLEAR) g_motorQZB[0].clear_error = 1;
        else { g_motorQZB[0].active_mode = MWQZB_MODE_MIT; g_motorQZB[0].enable = 1; }
    } else if (site <= CONFIG_ENABLE) {
        config(MOTORQZB_MODE_TORQUE);
        if (site == CONFIG_STOP || site == CONFIG_PARAM) now += APP_MOTORQZB_RETRY_MS;
        else reply(11, 2);
    } else if (site <= ENABLING_ENABLE) {
        enabling(MOTORQZB_MODE_TORQUE);
        if (site == ENABLING_ENABLE) now += APP_MOTORQZB_RETRY_MS;
    } else {
        running(MOTORQZB_MODE_TORQUE);
        if (site == STOP_FIRST || site == STOP_RETRY) g_motorQZB[0].enable = 0;
        if (site == STOP_RETRY) { tick(); now += APP_MOTORQZB_RETRY_MS; }
    }
    fail_id = 0x101;
    fail_cmd = MWQZB_STATE_DISABLE;
    switch (site) {
    case IDLE_CONTROL: case CONFIG_CONTROL: case ENABLING_CONTROL: case RUN_CONTROL:
        fail_id = 0x201; fail_cmd = -1; break;
    case IDLE_ENABLE: case CONFIG_ENABLE: case ENABLING_ENABLE:
        fail_cmd = MWQZB_STATE_ENABLE; break;
    case CONFIG_PARAM: fail_id = 0x601; fail_cmd = -1; break;
    case CLEAR: fail_cmd = MWQZB_STATE_CLEAR; break;
    default: break;
    }
}
static unsigned accepted(uint32_t id, int cmd)
{
    unsigned n = 0;
    for (unsigned j = 0; j < tx_count; ++j)
        if (tx[j].result == 1 && tx[j].f.id == id &&
            (cmd < 0 || tx[j].f.data[7] == cmd)) ++n;
    return n;
}
static void busy_sites(void)
{
    for (enum tx_site site = IDLE_STOP; site < TX_SITES; ++site) {
        prepare_site(site);
        uint32_t id = fail_id;
        int cmd = fail_cmd;
        unsigned sent = accepted(id, cmd);
        app_motorQZB_phase_t phase = g_motorQZB[0].phase;
        for (unsigned n = 0; n < 4; ++n) {
            unsigned before = count(id, cmd);
            feedback(g_motorQZB[0].fb.enabled); tick();
            CHECK(g_motorQZB[0].phase != APP_QZB_FAULT);
            CHECK(g_motorQZB[0].tx_busy == n + 1);
            CHECK(count(id, cmd) == before + 1); /* 每拍都重试，不等待 20 ms。 */
            CHECK(accepted(id, cmd) == sent);
            CHECK(g_motorQZB[0].phase ==
                  ((site == IDLE_ENABLE || site == CONFIG_ENABLE) ? APP_QZB_ENABLING : phase));
            if (site == CLEAR) CHECK(g_motorQZB[0].clear_error == 1);
        }
        fail_id = 0;
        tick();
        CHECK(accepted(id, cmd) == sent + 1);
        CHECK(g_motorQZB[0].tx_busy == 4);
        if (site == CLEAR) {
            CHECK(g_motorQZB[0].clear_error == 0);
            tick(); CHECK(accepted(id, cmd) == sent + 1);
        } else if (site == IDLE_STOP) {
            CHECK(g_motorQZB[0].phase == APP_QZB_IDLE);
        } else if (site == STOP_FIRST || site == STOP_RETRY) {
            feedback(0); tick(); CHECK(g_motorQZB[0].phase == APP_QZB_IDLE);
        } else {
            if (g_motorQZB[0].phase == APP_QZB_CONFIG) { reply(11, 2); tick(); }
            feedback(1); tick(); CHECK(g_motorQZB[0].phase == APP_QZB_RUN);
        }
        /* 每个原发送点都单独验证负返回值立即报错。 */
        prepare_site(site); fail_result = -1;
        tick(); expect_fault(APP_QZB_FAULT_TX);
    }
}
static void busy_deadline(void)
{
    for (enum tx_site site = IDLE_STOP; site < TX_SITES; ++site) {
        prepare_site(site);
        tick(); CHECK(g_motorQZB[0].phase != APP_QZB_FAULT);
        uint32_t first = now;
        /* 此后所有发送均忙，无成功帧重置该电机的计时。 */
        fail_all = 1;
        now = first + APP_MOTORQZB_TX_BUSY_MS - 1u;
        feedback(g_motorQZB[0].fb.enabled); app_motorQZB_tick();
        CHECK(g_motorQZB[0].phase != APP_QZB_FAULT);
        CHECK(g_motorQZB[0].tx_busy == 2);
        ++now; feedback(g_motorQZB[0].fb.enabled); app_motorQZB_tick();
        expect_fault(APP_QZB_FAULT_TX);
        CHECK(g_motorQZB[0].tx_busy == 2); /* 超时不是暂忙，不计入诊断次数。 */
    }
    const enum tx_site isolated[] = {
        IDLE_STOP, IDLE_CONTROL, CONFIG_STOP, ENABLING_CONTROL, RUN_CONTROL,
        STOP_FIRST, STOP_RETRY, CLEAR
    };
    for (unsigned k = 0; k < sizeof(isolated) / sizeof(isolated[0]); ++k) {
        prepare_site(isolated[k]);
        for (unsigned n = 0; n < APP_MOTORQZB_TX_BUSY_MS / 2; ++n) {
            feedback(g_motorQZB[0].fb.enabled); tick();
            CHECK(g_motorQZB[0].phase != APP_QZB_FAULT);
        }
        feedback(g_motorQZB[0].fb.enabled); tick(); expect_fault(APP_QZB_FAULT_TX);
    }
}
static void intermittent_success(void)
{
    /* 按约定任意成功发送都清忙；单点忙不能冒充连续总线拥塞。 */
    const enum tx_site sites[] = {CONFIG_PARAM, CONFIG_CONTROL, IDLE_ENABLE, CONFIG_ENABLE, ENABLING_ENABLE};
    for (unsigned k = 0; k < sizeof(sites) / sizeof(sites[0]); ++k) {
        prepare_site(sites[k]);
        for (unsigned n = 0; n < APP_MOTORQZB_TX_BUSY_MS / 2 + 5; ++n) {
            feedback(0); tick(); CHECK(g_motorQZB[0].phase != APP_QZB_FAULT);
        }
        CHECK(g_motorQZB[0].tx_busy > 0);
        now += APP_MOTORQZB_STEP_TIMEOUT_MS; feedback(0); tick();
        expect_fault(sites[k] == CONFIG_PARAM || sites[k] == CONFIG_CONTROL ?
                     APP_QZB_FAULT_PARAM_TIMEOUT : APP_QZB_FAULT_ENABLE_TIMEOUT);
    }
    running(MOTORQZB_MODE_TORQUE); fail_id = 0x201;
    tick(); now += 90; feedback(1); tick();
    CHECK(g_motorQZB[0].tx_busy == 2);
    fail_id = 0; tick(); fail_id = 0x201;
    now += 20; feedback(1); tick(); CHECK(g_motorQZB[0].phase == APP_QZB_RUN);
    now += 98; feedback(1); app_motorQZB_tick(); CHECK(g_motorQZB[0].phase == APP_QZB_RUN);
    now += 2; feedback(1); app_motorQZB_tick(); expect_fault(APP_QZB_FAULT_TX);
}
static void busy_wrap_and_stop_retry(void)
{
    running(MOTORQZB_MODE_TORQUE); fail_id = 0x201;
    now = UINT32_MAX - 49u; feedback(1); app_motorQZB_tick();
    CHECK(g_motorQZB[0].tx_busy == 1);
    now += 99; feedback(1); app_motorQZB_tick(); CHECK(g_motorQZB[0].phase == APP_QZB_RUN);
    ++now; feedback(1); app_motorQZB_tick(); expect_fault(APP_QZB_FAULT_TX);
    /* 首次强制失能离上次保活不足 20 ms，忙后仍须下一拍发送。 */
    config(MOTORQZB_MODE_TORQUE);
    g_motorQZB[0].enable = 0; fail_id = 0x101; fail_cmd = MWQZB_STATE_DISABLE;
    unsigned n = count(0x101, MWQZB_STATE_DISABLE);
    tick(); CHECK(count(0x101, MWQZB_STATE_DISABLE) == n + 1);
    CHECK(g_motorQZB[0].phase == APP_QZB_CONFIG);
    fail_id = 0; tick(); CHECK(count(0x101, MWQZB_STATE_DISABLE) == n + 2);
    CHECK(g_motorQZB[0].phase == APP_QZB_IDLE);
    online(); n = count(0x101, MWQZB_STATE_DISABLE);
    for (unsigned j = 0; j < 9; ++j) tick();
    CHECK(count(0x101, MWQZB_STATE_DISABLE) == n);
    tick(); CHECK(count(0x101, MWQZB_STATE_DISABLE) == n + 1);
    for (unsigned j = 0; j < 10; ++j) tick();
    CHECK(count(0x101, MWQZB_STATE_DISABLE) == n + 2);
    /* 接近容忍上限才恢复，失能首次尝试到入队延迟 98 ms，之后恢复 20 ms 保活。 */
    running(MOTORQZB_MODE_TORQUE);
    g_motorQZB[0].enable = 0; fail_id = 0x101; fail_cmd = MWQZB_STATE_DISABLE;
    tick(); uint32_t first = now;
    for (unsigned j = 0; j < 48; ++j) { feedback(1); tick(); }
    CHECK(g_motorQZB[0].phase == APP_QZB_RUN && g_motorQZB[0].tx_busy == 49);
    fail_id = 0; feedback(1); tick();
    CHECK(now - first == 98 && last(0x101)->data[7] == MWQZB_STATE_DISABLE);
    n = count(0x101, MWQZB_STATE_DISABLE);
    feedback(0); tick(); CHECK(g_motorQZB[0].phase == APP_QZB_IDLE);
    for (unsigned j = 0; j < 8; ++j) tick();
    CHECK(count(0x101, MWQZB_STATE_DISABLE) == n);
    tick(); CHECK(count(0x101, MWQZB_STATE_DISABLE) == n + 1);
}
static void fifo_tick_checked(void)
{
    uint8_t beginning[4];
    for (unsigned i = 0; i < 4; ++i)
        beginning[i] = g_motorQZB[i].phase == APP_QZB_IDLE && g_motorQZB[i].enable &&
                       g_motorQZB[i].active_mode == MWQZB_MODE_MIT;
    tick();
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(g_motorQZB[i].fault != APP_QZB_FAULT_TX);
        if (beginning[i]) {
            CHECK(tick_motor[i] <= 2 && tick_attempts[i] <= 2);
            for (unsigned j = 0; j < tx_count; ++j)
                if (tx[j].time == now && tx[j].f.id == 0x101u + i)
                    CHECK(tx[j].f.data[7] != MWQZB_STATE_DISABLE);
        }
    }
}
static void fifo_switch_stress(void)
{
    const unsigned intervals[] = {2, 4, 6, 18, 20, 22, 38, 40, 42, 98, 100, 102, 198, 200};
    unsigned worst = 0, drops = 0, busy = 0;
    for (unsigned k = 0; k < sizeof(intervals) / sizeof(intervals[0]); ++k) {
        reset(); fifo_enabled = 1; fifo_tick_checked();
        for (unsigned i = 0; i < 4; ++i) g_motorQZB[i].enable = 1;
        for (unsigned n = 0; n < 3; ++n) fifo_tick_checked();
        for (unsigned i = 0; i < 4; ++i) CHECK(g_motorQZB[i].phase == APP_QZB_RUN);
        for (unsigned cycle = 0; cycle < 12; ++cycle) {
            tx_count = 0; /* 仅清日志，FIFO 与生产状态持续运行。 */
            for (unsigned i = 0; i < 4; ++i) g_motorQZB[i].enable = 0;
            fifo_tick_checked(); fifo_tick_checked();
            for (unsigned i = 0; i < 4; ++i) CHECK(g_motorQZB[i].phase == APP_QZB_IDLE);
            /* 收到反馈并完成阶段切换至少需两拍；2 ms 请求间隔另测抢占。 */
            for (unsigned n = 4; n < intervals[k]; n += 2) fifo_tick_checked();
            for (unsigned i = 0; i < 4; ++i) g_motorQZB[i].enable = 1;
            fifo_tick_checked(); fifo_tick_checked();
            for (unsigned i = 0; i < 4; ++i) CHECK(g_motorQZB[i].phase == APP_QZB_RUN);
            for (unsigned n = 4; n < intervals[k]; n += 2) fifo_tick_checked();
        }
        if (peak_queued > worst) worst = peak_queued;
        drops += fifo_full;
        for (unsigned i = 0; i < 4; ++i) busy += g_motorQZB[i].tx_busy;
    }
    CHECK(worst == 8 && drops == 0 && busy == 0);
    printf("FIFO stress: 14 intervals x 12 cycles; peak=%u frames/tick; full=%u; tx_busy=%u\n",
           worst, drops, busy);
    /* 真正每 2 ms 翻转：前一请求尚未完成即可取消；停止翻转后必须完成最终请求。 */
    reset(); fifo_enabled = 1; fifo_tick_checked();
    for (unsigned i = 0; i < 4; ++i) g_motorQZB[i].enable = 1;
    for (unsigned n = 0; n < 3; ++n) fifo_tick_checked();
    for (unsigned n = 0; n < 120; ++n) {
        for (unsigned i = 0; i < 4; ++i) g_motorQZB[i].enable = n % 2;
        fifo_tick_checked();
    }
    for (unsigned i = 0; i < 4; ++i) g_motorQZB[i].enable = 1;
    for (unsigned n = 0; n < 4; ++n) fifo_tick_checked();
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(g_motorQZB[i].phase == APP_QZB_RUN);
        g_motorQZB[i].enable = 0;
    }
    fifo_tick_checked(); fifo_tick_checked();
    for (unsigned i = 0; i < 4; ++i) CHECK(g_motorQZB[i].phase == APP_QZB_IDLE && !g_motorQZB[i].tx_busy);
    CHECK(peak_queued == 8 && fifo_full == 0);
}
static void fifo_stall(void)
{
    for (unsigned recover = 0; recover < 2; ++recover) {
        reset(); fifo_enabled = 1; fifo_tick_checked();
        for (unsigned i = 0; i < 4; ++i) g_motorQZB[i].enable = 1;
        for (unsigned n = 0; n < 3; ++n) fifo_tick_checked();
        fifo_drain = 0;
        tick(); /* 填满剩余 4 槽。 */
        tick(); /* 首次全忙。 */
        uint32_t start = now;
        for (unsigned n = 0; n < (recover ? 3u : 49u); ++n) fifo_tick_checked();
        if (recover) {
            fifo_drain = 15; fifo_tick_checked();
            for (unsigned i = 0; i < 4; ++i) {
                CHECK(g_motorQZB[i].phase == APP_QZB_RUN && g_motorQZB[i].tx_busy == 4);
                g_motorQZB[i].enable = 0;
            }
            fifo_tick_checked(); fifo_tick_checked();
            for (unsigned i = 0; i < 4; ++i) CHECK(g_motorQZB[i].phase == APP_QZB_IDLE);
        } else {
            tick(); CHECK((uint32_t)(now - start) == APP_MOTORQZB_TX_BUSY_MS);
            for (unsigned i = 0; i < 4; ++i) {
                CHECK(g_motorQZB[i].phase == APP_QZB_FAULT && g_motorQZB[i].fault == APP_QZB_FAULT_TX);
                CHECK(g_motorQZB[i].tx_busy == 50);
            }
        }
        CHECK(fifo_full > 0 && peak_queued == 8);
        printf("FIFO stall: recover=%u full=%u tx_busy/motor=%lu\n", recover, fifo_full,
               (unsigned long)g_motorQZB[0].tx_busy);
    }
}
static void fifo_config_boundary(void)
{
    reset(); fifo_enabled = 1; fifo_tick_checked();
    for (unsigned i = 0; i < 4; ++i) g_motorQZB[i].enable = 1;
    fifo_tick_checked();
    /* CONFIG 路径保留原保活；参数确认恰遇 20 ms 边界，真实触发容量不足。 */
    now += 18; fifo_tick_checked();
    CHECK(fifo_full == 2 && peak_queued == 8);
    CHECK(g_motorQZB[2].phase == APP_QZB_ENABLING && g_motorQZB[2].tx_busy == 1);
    CHECK(g_motorQZB[3].phase == APP_QZB_CONFIG && g_motorQZB[3].tx_busy == 1);
    for (unsigned n = 0; n < 3; ++n) fifo_tick_checked();
    for (unsigned i = 0; i < 4; ++i) CHECK(g_motorQZB[i].phase == APP_QZB_RUN);
    printf("FIFO CONFIG boundary: peak=%u full=%u tx_busy=[%lu,%lu,%lu,%lu]\n",
           peak_queued, fifo_full, (unsigned long)g_motorQZB[0].tx_busy,
           (unsigned long)g_motorQZB[1].tx_busy, (unsigned long)g_motorQZB[2].tx_busy,
           (unsigned long)g_motorQZB[3].tx_busy);
}

#define RUN(fn) do { case_name=#fn; ++scenarios; fn(); } while (0)
int main(void)
{
    RUN(boot_clear); RUN(boot_fault_clear); RUN(requested_clear);
    RUN(offline_keepalive); RUN(torque_path); RUN(position_path); RUN(velocity_path);
    RUN(saturated_feedback_switch); RUN(mode_changes_before_run); RUN(speed_cached_mit); RUN(mode_switches); RUN(parameter_failures); RUN(enabling_retry_timeout); RUN(disable_timeout);
    RUN(motor_and_lost_enable); RUN(offline_rearm); RUN(transmit_failures); RUN(fault_rearm);
    RUN(limits); RUN(nonfinite_and_bad_mode); RUN(clear_once); RUN(shared_kill); RUN(kill_pulse);
    RUN(cancelled_config); RUN(mode_cache_after_timeout); RUN(idle_waits_disabled);
    RUN(snapshot_and_four_nodes); RUN(timer_wrap);
    RUN(gain_defaults); RUN(position_gain_limits); RUN(motor_fault_rearm);
    RUN(busy_sites); RUN(busy_deadline); RUN(intermittent_success);
    RUN(busy_wrap_and_stop_retry); RUN(fifo_switch_stress); RUN(fifo_stall); RUN(fifo_config_boundary);
    printf("Motorevo app: %u scenarios; PASS %u; FAIL %u\n",scenarios,passed,failed);
    return failed != 0;
}
