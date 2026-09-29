#include "app_motor.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint16_t id;
    uint8_t data[8];
} frame_t;
static frame_t frames[256];
static unsigned frame_count;
static mw_motor_t snapshot;
static int failures;
static int passes;
static void tx(uint8_t bus, uint16_t id, const uint8_t data[8]) {
    (void)bus;
    if (frame_count < 256u) {
        frames[frame_count].id = id;
        memcpy(frames[frame_count].data, data, 8);
        frame_count++;
    }
}
void bsp_can_snapshot(uint8_t bus, uint8_t node, mw_motor_t *out) {
    (void)bus;
    (void)node;
    memcpy(out, &snapshot, sizeof(*out));
}
const bsp_can_stats_t *bsp_can_stats(uint8_t bus) {
    (void)bus;
    return NULL;
}
static void check(int ok, const char *name) {
    printf("%s %s\n", ok ? "PASS" : "FAIL", name);
    failures += !ok;
    passes += !!ok;
}
static void reset(void) {
    memset(&snapshot, 0, sizeof(snapshot));
    memset(frames, 0, sizeof(frames));
    frame_count = 0u;
    app_motor_init();
    mw_init(tx);
}
static void heartbeat(uint8_t state, uint32_t error) {
    uint8_t d[8] = {0};
    memcpy(d, &error, 4);
    d[4] = state;
    mw_recv(0, (1u << 5) | MW_CMD_HEARTBEAT, d, 8);
    snapshot.state = state;
    snapshot.axis_error = error;
    snapshot.rx_count++;
}
static void encoder(float pos) {
    uint8_t d[8] = {0};
    memcpy(d, &pos, 4);
    mw_recv(0, (1u << 5) | MW_CMD_ENCODER, d, 8);
    snapshot.pos = pos;
    snapshot.rx_count++;
}
static void tick(uint32_t now) { app_motor_tick(now); }
static uint8_t cmd(unsigned i) { return (uint8_t)(frames[i].id & 31u); }
static unsigned count_cmd(uint8_t wanted) {
    unsigned i, count = 0u;
    for (i = 0u; i < frame_count; i++)
        count += cmd(i) == wanted;
    return count;
}
static void arm(app_mode_t mode);
static uint32_t word(unsigned i, unsigned offset) {
    uint32_t value;
    memcpy(&value, frames[i].data + offset, 4);
    return value;
}
static float real(unsigned i) {
    float value;
    memcpy(&value, frames[i].data, 4);
    return value;
}
static void run_mode(app_mode_t mode, float position) {
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    encoder(position);
    arm(mode);
    heartbeat(MW_STATE_CLOSED_LOOP, 0u);
    tick(6u);
}
static void test_modes(void) {
    static const app_mode_t modes[] = {APP_MODE_TORQUE, APP_MODE_VEL, APP_MODE_POS};
    static const uint8_t input[] = {1u, 1u, 5u};
    static const uint8_t motion[] = {MW_CMD_TORQUE, MW_CMD_VEL, MW_CMD_POS};
    static const float hi[] = {1.0f, 10.0f, 20.0f};
    unsigned i;
    unsigned mode;
    for (i = 0u; i < sizeof(modes) / sizeof(modes[0]); i++) {
        unsigned config_count;
        float expected;
        mode = (unsigned)modes[i];
        reset();
        heartbeat(MW_STATE_IDLE, 0u);
        arm((app_mode_t)mode);
        config_count = mode == APP_MODE_POS ? 7u : 4u;
        check(frame_count == config_count && cmd(0u) == MW_CMD_CLEAR_ERRORS &&
                  cmd(1u) == MW_CMD_MODE && cmd(2u) == MW_CMD_LIMITS &&
                  cmd(config_count - 1u) == MW_CMD_STATE && word(1u, 0u) == mode &&
                  word(1u, 4u) == input[i] && word(config_count - 1u, 0u) == 8u &&
                  (mode != APP_MODE_POS ||
                   (cmd(3u) == MW_CMD_TRAJ_VEL && cmd(4u) == MW_CMD_TRAJ_ACCEL &&
                    cmd(5u) == MW_CMD_TRAJ_INERTIA)),
              "R3 允许模式配置帧");
        check(word(1u, 0u) == (uint32_t)mode && word(1u, 4u) == input[i],
              "R20 0x00B控制和输入模式");
        run_mode((app_mode_t)mode, 0.0f);
        g_app.target = 0.5f;
        tick(8u);
        expected = 0.5f;
        check(cmd(frame_count - 1u) == motion[i] && real(frame_count - 1u) == expected,
              "R4 允许模式运动帧");
        g_app.target = 99.0f;
        tick(10u);
        expected = hi[i];
        check(real(frame_count - 1u) == expected, "R5 允许模式上限");
        g_app.target = -99.0f;
        tick(12u);
        check(real(frame_count - 1u) == -expected, "R5 允许模式下限");
        g_app.target = NAN;
        tick(14u);
        check(real(frame_count - 1u) == 0.0f, "R5 允许模式NaN");
    }
}
static void test_faults_and_switch(void) {
    unsigned before;
    run_mode(APP_MODE_TORQUE, 0.0f);
    heartbeat(MW_STATE_IDLE, 0u);
    tick(8u);
    check(g_app.phase == APP_PH_FAULT && g_app.fault == APP_FAULT_LOST_CL &&
              cmd(frame_count - 1u) == MW_CMD_STATE && word(frame_count - 1u, 0u) == 1u,
          "R7 丢失闭环发IDLE");
    before = count_cmd(MW_CMD_TORQUE);
    tick(10u);
    check(count_cmd(MW_CMD_TORQUE) == before, "R7 故障后无运动");
    g_app.enable = 0u;
    tick(12u);
    g_app.enable = 1u;
    tick(14u);
    check(g_app.phase == APP_PH_WAIT_CL && g_app.fault == APP_FAULT_LOST_CL,
          "R7 重新武装且保留故障");
    heartbeat(MW_STATE_CLOSED_LOOP, 0u);
    tick(16u);
    check(g_app.fault == APP_FAULT_NONE, "R7 成功RUN清故障");

    run_mode(APP_MODE_TORQUE, 0.0f);
    g_app.mode = APP_MODE_VEL;
    tick(8u);
    before = count_cmd(MW_CMD_CLEAR_ERRORS);
    tick(10u);
    check(count_cmd(MW_CMD_CLEAR_ERRORS) == before && g_app.phase == APP_PH_SWITCH,
          "R8 等待IDLE反馈");
    heartbeat(MW_STATE_IDLE, 0u);
    tick(12u);
    check(g_app.phase == APP_PH_WAIT_CL && g_app.active_mode == APP_MODE_VEL &&
              count_cmd(MW_CMD_CLEAR_ERRORS) == before + 1u,
          "R8 新模式配置");
    heartbeat(MW_STATE_CLOSED_LOOP, 0u);
    tick(14u);
    g_app.mode = APP_MODE_TORQUE;
    tick(16u);
    heartbeat(MW_STATE_CLOSED_LOOP, 0u);
    tick(518u);
    check(g_app.fault == APP_FAULT_SWITCH_TIMEOUT, "R8 SWITCH超时");
}
static void test_feedback_and_wrap(void) {
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    tick(1001u);
    heartbeat(MW_STATE_IDLE, 0u);
    tick(1011u);
    heartbeat(MW_STATE_IDLE, 0u);
    tick(1021u);
    check(frame_count == 3u && cmd(0u) == MW_CMD_ENCODER && cmd(1u) == MW_CMD_IQ &&
              cmd(2u) == MW_CMD_BUS,
          "R12 反馈轮询顺序");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    tick(0xfffffff0u);
    tick(0xfffffff1u);
    heartbeat(MW_STATE_IDLE, 0u);
    tick(0xfffffffau);
    heartbeat(MW_STATE_IDLE, 0u);
    tick(4u);
    check(frame_count >= 2u && cmd(0u) == MW_CMD_ENCODER && cmd(1u) == MW_CMD_IQ, "R13 时间回绕");
}
static void arm(app_mode_t mode) {
    g_app.enable = 0u;
    tick(2u);
    g_app.mode = mode;
    g_app.enable = 1u;
    tick(4u);
}

static void test_regressions(void) {
    unsigned before, idle_count, i, mode_seen;

    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    heartbeat(MW_STATE_IDLE, 0u);
    tick(506u);
    g_app.enable = 0u;
    tick(508u);
    before = frame_count;
    g_app.enable = 1u;
    tick(510u);
    check(g_app.phase == APP_PH_WAIT_CL && cmd(before) == MW_CMD_CLEAR_ERRORS,
          "R6b 故障后重新使能首帧CONFIG");

    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    snapshot.state = MW_STATE_CLOSED_LOOP;
    tick(6u);
    snapshot.rx_count = 1u;
    tick(210u);
    heartbeat(MW_STATE_IDLE, 0u);
    tick(212u);
    check(g_app.phase == APP_PH_IDLE && count_cmd(MW_CMD_CLEAR_ERRORS) == 1u,
          "R9b 离线恢复不自动CONFIG");
    g_app.enable = 0u;
    tick(214u);
    before = frame_count;
    g_app.enable = 1u;
    tick(216u);
    check(cmd(before) == MW_CMD_CLEAR_ERRORS, "R9b 重新使能后CONFIG");

    reset();
    heartbeat(8u, 0u);
    g_app.enable = 0u;
    tick(2u);
    before = count_cmd(MW_CMD_STATE);
    tick(22u);
    tick(42u);
    tick(62u);
    tick(82u);
    tick(102u);
    idle_count = count_cmd(MW_CMD_STATE) - before;
    check(idle_count >= 4u && idle_count <= 6u, "R10b 禁用时IDLE心跳重发");
    snapshot.state = MW_STATE_IDLE;
    tick(122u);
    before = count_cmd(MW_CMD_STATE);
    tick(142u);
    check(count_cmd(MW_CMD_STATE) == before, "R10b 进入IDLE后停止重发");

    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    heartbeat(MW_STATE_CLOSED_LOOP, 0u);
    tick(6u);
    heartbeat(MW_STATE_IDLE, 0u);
    tick(8u);
    snapshot.state = 8u;
    before = count_cmd(MW_CMD_STATE);
    idle_count = count_cmd(MW_CMD_TORQUE);
    tick(28u);
    tick(48u);
    check(g_app.phase == APP_PH_FAULT && count_cmd(MW_CMD_STATE) > before &&
              count_cmd(MW_CMD_TORQUE) == idle_count,
          "R15 FAULT周期重发IDLE且无运动");
    snapshot.state = MW_STATE_IDLE;
    before = count_cmd(MW_CMD_STATE);
    tick(68u);
    check(count_cmd(MW_CMD_STATE) == before, "R15 进入IDLE后停止重发");

    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    heartbeat(MW_STATE_CLOSED_LOOP, 0u);
    tick(6u);
    g_app.mode = APP_MODE_VEL;
    tick(8u);
    g_app.mode = (app_mode_t)7;
    heartbeat(MW_STATE_IDLE, 0u);
    before = frame_count;
    tick(10u);
    mode_seen = 0u;
    for (i = before; i < frame_count; i++)
        mode_seen |= cmd(i) == MW_CMD_MODE && word(i, 0u) == MW_CTRL_VEL;
    check(g_app.phase == APP_PH_WAIT_CL && mode_seen,
          "R16 SWITCH使用已锁存模式");

    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    g_app.mode = (app_mode_t)7;
    g_app.enable = 0u;
    tick(2u);
    g_app.enable = 1u;
    tick(4u);
    check(g_app.phase == APP_PH_FAULT && g_app.fault == APP_FAULT_BAD_MODE &&
              count_cmd(MW_CMD_MODE) == 0u,
          "R17 IDLE非法模式进入FAULT且不发CONFIG");
}

static void test_default_and_zero_mode(void) {
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm((app_mode_t)0);
    check(g_app.phase == APP_PH_FAULT && g_app.fault == APP_FAULT_BAD_MODE &&
              count_cmd(MW_CMD_MODE) == 0u && count_cmd(MW_CMD_TORQUE) == 0u &&
              count_cmd(MW_CMD_VEL) == 0u && count_cmd(MW_CMD_POS) == 0u,
          "R22 mode=0进入FAULT且无配置运动帧");

    reset();
    check(g_app.mode == APP_MODE_TORQUE, "R23 初始化默认力矩模式");
    heartbeat(MW_STATE_IDLE, 0u);
    tick(2u);
    g_app.enable = 1u;
    tick(4u);
    check(g_app.phase == APP_PH_WAIT_CL && frame_count == 4u &&
              cmd(0u) == MW_CMD_CLEAR_ERRORS && cmd(1u) == MW_CMD_MODE &&
              word(1u, 0u) == 1u && word(1u, 4u) == MW_INPUT_DIRECT &&
              cmd(3u) == MW_CMD_STATE && word(3u, 0u) == MW_STATE_CLOSED_LOOP,
          "R23 默认模式正常CONFIG且B0为1");
}

int main(void) {
    test_modes();
    test_default_and_zero_mode();
    test_faults_and_switch();
    test_feedback_and_wrap();
    reset();
    tick(0u);
    tick(100u);
    tick(200u);
    check(frame_count == 0u && g_app.phase == APP_PH_OFFLINE, "R1 上电离线");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    g_app.mode = APP_MODE_TORQUE;
    g_app.enable = 1u;
    tick(2u);
    check(g_app.phase == APP_PH_IDLE && frame_count == 0u, "R2 enable先归零");
    g_app.enable = 0u;
    tick(4u);
    g_app.enable = 1u;
    tick(6u);
    check(cmd(0u) == MW_CMD_CLEAR_ERRORS, "R2 归零后启动");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_POS);
    check(cmd(1u) == MW_CMD_MODE && cmd(3u) == MW_CMD_TRAJ_VEL && cmd(6u) == MW_CMD_STATE,
          "R3 POS配置序列");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    snapshot.state = MW_STATE_CLOSED_LOOP;
    g_app.target = 2.0f;
    heartbeat(MW_STATE_CLOSED_LOOP, 0u);
    tick(6u);
    tick(8u);
    check(g_app.phase == APP_PH_RUN && cmd(frame_count - 1u) == MW_CMD_TORQUE, "R4 闭环运行");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    g_app.target = NAN;
    heartbeat(MW_STATE_CLOSED_LOOP, 0u);
    tick(6u);
    tick(8u);
    float value;
    memcpy(&value, frames[frame_count - 1u].data, 4);
    check(value == 0.0f, "R5 NaN限幅");
    test_regressions();
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    heartbeat(MW_STATE_IDLE, 0u);
    tick(506u);
    check(g_app.fault == APP_FAULT_CL_TIMEOUT && g_app.phase == APP_PH_FAULT, "R6 闭环超时故障");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    snapshot.state = MW_STATE_CLOSED_LOOP;
    tick(6u);
    heartbeat(MW_STATE_IDLE, 1u);
    tick(8u);
    check(g_app.fault == APP_FAULT_AXIS_ERROR, "R7 轴错误故障");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    snapshot.state = MW_STATE_CLOSED_LOOP;
    tick(6u);
    g_app.mode = APP_MODE_VEL;
    tick(8u);
    check(cmd(frame_count - 1u) == MW_CMD_STATE, "R8 切模式先停机");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    snapshot.state = MW_STATE_CLOSED_LOOP;
    tick(6u);
    snapshot.rx_count = 1u;
    unsigned offline_before = frame_count;
    tick(210u);
    check(g_app.phase == APP_PH_OFFLINE && frame_count == offline_before,
          "R9 运行离线");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    snapshot.state = MW_STATE_CLOSED_LOOP;
    tick(6u);
    g_app.enable = 0u;
    tick(8u);
    check(g_app.phase == APP_PH_IDLE && cmd(frame_count - 1u) == MW_CMD_STATE, "R10 禁用停机");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    encoder(3.5f);
    arm(APP_MODE_POS);
    snapshot.state = MW_STATE_CLOSED_LOOP;
    tick(6u);
    check(fabsf(g_app.target - 3.5f) < 0.001f, "R11 POS目标初始化");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    tick(1001u);
    heartbeat(MW_STATE_IDLE, 0u);
    tick(1011u);
    check(frame_count == 2u && cmd(0u) == MW_CMD_ENCODER && cmd(1u) == MW_CMD_IQ,
          "R12 奇数时刻反馈");
    reset();
    heartbeat(MW_STATE_IDLE, 0u);
    arm(APP_MODE_TORQUE);
    heartbeat(MW_STATE_IDLE, 0u);
    unsigned before = frame_count;
    tick(10u);
    unsigned once = frame_count;
    tick(11u);
    check(once == before + 1u && frame_count == once, "R13 节流");
    static const app_mode_t invalid_modes[] = {(app_mode_t)7, (app_mode_t)4, (app_mode_t)-1};
    unsigned i;
    for (i = 0u; i < sizeof(invalid_modes) / sizeof(invalid_modes[0]); i++) {
        reset();
        heartbeat(MW_STATE_IDLE, 0u);
        g_app.enable = 0u;
        tick(2u);
        g_app.enable = 1u;
        g_app.mode = invalid_modes[i];
        tick(4u);
        check(g_app.fault == APP_FAULT_BAD_MODE, "R14 非法模式");
    }
    printf("PASS=%d FAIL=%d\n", passes, failures);
    return failures != 0;
}
