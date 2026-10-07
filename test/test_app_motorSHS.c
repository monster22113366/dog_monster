/*
 * 本文件属于主机测试层，验证 MW 协议及电机一键失能的公开接口。
 * 链接真实 mw_canSHS.c 和 app_motorSHS.c；以假时间和发送记录替代硬件，使用真实 MW 一致快照。
 * 每个需求场景独立执行；断言累计通过/失败数，失败时打印函数、行号和表达式。
 * 从仓库根目录运行 bash test/run_tests.sh；main 在任一断言失败时返回非零。
 */
#include "app_motorSHS.h"
#include "bsp_can.h"
void bsp_can_set_rx_callback(uint8_t bus, bsp_can_rx_fn fn) { (void)bus; (void)fn; }
#include "stm32h7xx_hal.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

typedef struct {
    unsigned passed;
    unsigned failed;
} test_stats_t;

#define CHECK(stats, condition) do { \
    if (condition) { \
        ++(stats)->passed; \
    } else { \
        ++(stats)->failed; \
        printf("FAIL %s:%d: %s\n", __func__, __LINE__, #condition); \
    } \
} while (0)

typedef struct {
    uint8_t bus;
    uint16_t can_id;
    uint8_t extended;
    uint8_t data[8];
} tx_frame_t;

/* 与应用受控电机表对应，检查两条总线各四个节点。 */
static const struct {
    uint8_t bus;
    uint8_t node;
} motors[] = {
    {0u, 1u}, {0u, 2u}, {0u, 3u}, {0u, 4u},
    {1u, 1u}, {1u, 2u}, {1u, 3u}, {1u, 4u}
};
_Static_assert(sizeof(motors) / sizeof(motors[0]) == APP_MOTORSHS_NUM,
               "test motors must match APP_MOTOR_NUM");

static uint32_t fake_time;
static tx_frame_t tx_frames[4096];
static unsigned tx_count;
static unsigned tx_overflow;

uint32_t HAL_GetTick(void) {
    return fake_time;
}

uint32_t test_primask, test_critical_entries;

/* 记录每帧的总线、完整 CAN ID 和八字节载荷；记录溢出视为测试失败。 */
int bsp_can_send(uint8_t bus, const bsp_can_frame_t *frame) {
    if (tx_count >= sizeof(tx_frames) / sizeof(tx_frames[0])) {
        ++tx_overflow;
        return 0;
    }
    tx_frames[tx_count].bus = bus;
    tx_frames[tx_count].can_id = (uint16_t)frame->id;
    tx_frames[tx_count].extended = frame->extended;
    memcpy(tx_frames[tx_count].data, frame->data, 8);
    ++tx_count;
    return 1;
}

static void recv_standard(uint8_t bus, uint16_t id, const uint8_t data[8], uint8_t len) {
    mwSHS_frame_t frame = {.id = id, .len = len};
    memcpy(frame.data, data, 8u);
    mwSHS_recv(bus, &frame);
}

static void reset_fixture(void) {
    fake_time = 0u;
    tx_count = 0u;
    tx_overflow = 0u;
    app_motorSHS_init();
}

static void tick_after(uint32_t elapsed) {
    fake_time += elapsed;
    app_motorSHS_tick();
}

/* 用真实协议解析入口更新心跳，B4 为轴状态。 */
static void heartbeat_all(uint8_t state) {
    uint8_t data[8] = {0};
    data[4] = state;
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i)
        recv_standard(motors[i].bus, (uint16_t)((motors[i].node << 5) | 0x01u), data, 8);
}

static void enable_all(uint8_t enable) {
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i)
        g_motorSHS[i].enable = enable;
}

static unsigned count_cmd(uint8_t cmd) {
    unsigned count = 0u;
    for (unsigned i = 0u; i < tx_count; ++i)
        if ((tx_frames[i].can_id & 31u) == cmd)
            ++count;
    return count;
}

static unsigned count_motor_cmd(unsigned motor, uint8_t cmd) {
    unsigned count = 0u;
    const uint16_t id = (uint16_t)((motors[motor].node << 5) | cmd);
    for (unsigned i = 0u; i < tx_count; ++i)
        if (tx_frames[i].bus == motors[motor].bus && tx_frames[i].can_id == id)
            ++count;
    return count;
}

static void check_killed(test_stats_t *t) {
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i) {
        CHECK(t, g_motorSHS[i].phase == APP_SHS_PH_FAULT);
        CHECK(t, g_motorSHS[i].fault == APP_SHS_FAULT_KILLED);
    }
}

/* 整段记录只能含指定轮数的急停，每台电机每轮恰好一帧且载荷全零。 */
static void check_estop_rounds(test_stats_t *t, unsigned rounds) {
    const uint8_t zero[8] = {0};
    const unsigned formats = mwSHS_get(0u, 1u)->rx_count == 0u ? 2u : 1u;
    CHECK(t, tx_count == rounds * APP_MOTORSHS_NUM * formats);
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i)
        CHECK(t, count_motor_cmd(i, 0x02u) == rounds * formats);
    for (unsigned i = 0u; i < tx_count; ++i) {
        CHECK(t, (tx_frames[i].can_id & 31u) == 0x02u);
        CHECK(t, memcmp(tx_frames[i].data, zero, sizeof(zero)) == 0);
    }
}

/* 按真实状态机依序上线、观察 enable=0、使能、逐拍配置，再注入闭环心跳。 */
static void start_all_running(test_stats_t *t) {
    heartbeat_all(MWSHS_STATE_IDLE);
    enable_all(0u);
    tick_after(2u);
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i)
        CHECK(t, g_motorSHS[i].phase == APP_SHS_PH_IDLE);
    enable_all(1u);
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i) {
        tx_count = 0u;
        tick_after(2u);
        CHECK(t, count_cmd(0x18u) == 1u);
        CHECK(t, count_motor_cmd(i, 0x18u) == 1u);
        CHECK(t, g_motorSHS[i].phase == APP_SHS_PH_WAIT_CL);
    }
    heartbeat_all(MWSHS_STATE_CLOSED_LOOP);
    tick_after(2u);
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i)
        CHECK(t, g_motorSHS[i].phase == APP_SHS_PH_RUN);
    tx_count = 0u;
    tick_after(2u);
    CHECK(t, count_cmd(0x0eu) == APP_MOTORSHS_NUM);
    tx_count = 0u;
}

/* M1：电机错误的高 32 位必须完整保留。 */
static void test_m1_error_u64(test_stats_t *t) {
    const uint8_t data[8] = {1u, 0u, 0u, 0u, 8u, 0u, 0u, 0u};
    recv_standard(0u, (1u << 5) | 0x03u, data, 8);
    CHECK(t, mwSHS_get(0u, 1u)->error == UINT64_C(0x0000000800000001));
}

/* M2：u32 错误回复同时清除上次 u64 错误的高四字节。 */
static void test_m2_error_u32(test_stats_t *t) {
    const uint8_t previous[8] = {1u, 0u, 0u, 0u, 8u, 0u, 0u, 0u};
    const uint8_t data[8] = {0x78u, 0x56u, 0x34u, 0x92u, 0u, 0u, 0u, 0u};
    recv_standard(0u, (1u << 5) | 0x03u, previous, 8);
    recv_standard(0u, (1u << 5) | 0x03u, data, 8);
    CHECK(t, mwSHS_get(0u, 1u)->error == UINT64_C(0x92345678));
}

/* M3：增量移动的命令编号保持为 0x019。 */
static void test_m3_move_inc(test_stats_t *t) {
    CHECK(t, MWSHS_CMD_MOVE_INC == 0x19);
}

/* M4：急停帧使用目标节点的 0x002，载荷八字节全零。 */
static void test_m4_estop_frame(test_stats_t *t) {
    const uint8_t zero[8] = {0};
    mwSHS_estop(1u, 4u);
    CHECK(t, tx_count == 2u);
    CHECK(t, tx_frames[0].extended == 0u && tx_frames[1].extended == 1u);
    if (tx_count == 2u) {
        CHECK(t, tx_frames[0].bus == 1u);
        CHECK(t, tx_frames[0].can_id == ((4u << 5) | 0x02u));
        CHECK(t, memcmp(tx_frames[0].data, zero, sizeof(zero)) == 0);
    }
}

/* K1：八台运行电机下一拍全部急停，且该拍停止发送力矩及反馈查询。 */
static void test_k1_kill_running(test_stats_t *t) {
    start_all_running(t);
    app_motorSHS_kill();
    CHECK(t, g_motorSHS_kill == 1u);
    CHECK(t, tx_count == 0u);
    tick_after(2u);
    check_estop_rounds(t, 1u);
    CHECK(t, count_cmd(0x0eu) == 0u);
    check_killed(t);
}

/* K2：从未收到反馈的离线节点也必须收到急停。 */
static void test_k2_kill_offline(test_stats_t *t) {
    tick_after(250u);
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i) {
        CHECK(t, g_motorSHS[i].phase == APP_SHS_PH_OFFLINE);
        CHECK(t, g_motorSHS[i].fb.rx_count == 0u);
    }
    CHECK(t, tx_count == 0u);
    app_motorSHS_kill();
    tick_after(2u);
    check_estop_rounds(t, 1u);
    check_killed(t);
}

/* K3：enable 持续为 1，跨越反馈、急停重发及离线超时仍只能发送急停。 */
static void test_k3_kill_latched(test_stats_t *t) {
    start_all_running(t);
    app_motorSHS_kill();
    tick_after(2u);
    for (unsigned i = 0u; i < 130u; ++i) {
        enable_all(1u);
        tick_after(2u);
        check_killed(t);
    }
    CHECK(t, count_cmd(0x18u) == 0u);
    CHECK(t, count_cmd(0x07u) == 0u);
    CHECK(t, count_cmd(0x0eu) == 0u);
    check_estop_rounds(t, 14u);
}

/* K4：首拍立即急停，严格按 20ms 重发；重复调用不重置重发节拍。 */
static void test_k4_estop_period(test_stats_t *t) {
    app_motorSHS_kill();
    tick_after(0u);
    check_estop_rounds(t, 1u);
    app_motorSHS_kill();
    CHECK(t, tx_count == 2u * APP_MOTORSHS_NUM);
    tick_after(2u);
    CHECK(t, tx_count == 2u * APP_MOTORSHS_NUM);
    tick_after(17u);
    CHECK(t, tx_count == 2u * APP_MOTORSHS_NUM);
    app_motorSHS_kill();
    tick_after(1u);
    check_estop_rounds(t, 2u);
    app_motorSHS_kill();
    tick_after(2u);
    CHECK(t, tx_count == 4u * APP_MOTORSHS_NUM);
}

/* K5：解除标志后仍需观察 enable=0，再置 1 才允许清错误和请求闭环。 */
static void test_k5_release_rearm(test_stats_t *t) {
    start_all_running(t);
    app_motorSHS_kill();
    tick_after(2u);
    /* 失能期间观察到的 enable=0 不能提前解除重新使能门槛。 */
    enable_all(0u);
    tick_after(2u);
    check_killed(t);
    enable_all(1u);
    heartbeat_all(MWSHS_STATE_IDLE);
    tx_count = 0u;
    app_motorSHS_kill_release();
    CHECK(t, g_motorSHS_kill == 0u);
    CHECK(t, tx_count == 0u);
    for (unsigned i = 0u; i < 15u; ++i) {
        tick_after(2u);
        check_killed(t);
    }
    CHECK(t, count_cmd(0x18u) == 0u);
    CHECK(t, count_cmd(0x07u) == 0u);
    CHECK(t, count_cmd(0x0bu) == 0u);
    CHECK(t, count_cmd(0x0fu) == 0u);
    CHECK(t, count_cmd(0x0eu) == 0u);
    enable_all(0u);
    tick_after(2u);
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i)
        CHECK(t, g_motorSHS[i].phase == APP_SHS_PH_IDLE);
    CHECK(t, count_cmd(0x18u) == 0u);
    CHECK(t, count_cmd(0x07u) == 0u);
    enable_all(1u);
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i) {
        tick_after(2u);
        CHECK(t, count_cmd(0x18u) == i + 1u);
        CHECK(t, count_cmd(0x07u) == i + 1u);
        CHECK(t, g_motorSHS[i].phase == APP_SHS_PH_WAIT_CL);
    }
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i) {
        CHECK(t, count_motor_cmd(i, 0x18u) == 1u);
        CHECK(t, count_motor_cmd(i, 0x07u) == 1u);
    }
    const uint8_t closed_loop[8] = {8u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    for (unsigned i = 0u; i < tx_count; ++i)
        if ((tx_frames[i].can_id & 31u) == 0x07u)
            CHECK(t, memcmp(tx_frames[i].data, closed_loop, sizeof(closed_loop)) == 0);
    heartbeat_all(MWSHS_STATE_CLOSED_LOOP);
    tick_after(2u);
    for (unsigned i = 0u; i < APP_MOTORSHS_NUM; ++i) {
        CHECK(t, g_motorSHS[i].phase == APP_SHS_PH_RUN);
        CHECK(t, g_motorSHS[i].fault == APP_SHS_FAULT_NONE);
    }
    CHECK(t, count_cmd(0x02u) == 0u);
}

/* K6：Live Watch 直接置位与接口效果相同；初始化清除标志及急停重发状态。 */
static void test_k6_live_watch_init(test_stats_t *t) {
    start_all_running(t);
    g_motorSHS_kill = 1u;
    CHECK(t, tx_count == 0u);
    tick_after(2u);
    check_estop_rounds(t, 1u);
    check_killed(t);
    app_motorSHS_init();
    /* init 现同步重置协议缓存；恢复本用例原有的标准帧学习前置条件。 */
    heartbeat_all(MWSHS_STATE_CLOSED_LOOP);
    CHECK(t, g_motorSHS_kill == 0u);
    tx_count = 0u;
    /* 任意非零值均应触发；距上次急停不足 20ms，初始化后仍须立即群发。 */
    g_motorSHS_kill = 7u;
    tick_after(2u);
    check_estop_rounds(t, 1u);
    check_killed(t);
}

/* R1：初始化、上线重新武装、超时及重连均沿用原 App 状态机。 */
static void test_r1_offline_rearm(test_stats_t *t) {
    for (unsigned i = 0; i < APP_MOTORSHS_NUM; ++i) {
        CHECK(t, g_motorSHS[i].enable == 0u && g_motorSHS[i].phase == APP_SHS_PH_OFFLINE);
        CHECK(t, g_motorSHS[i].mode == APP_SHS_MODE_TORQUE && g_motorSHS[i].fb.rx_count == 0u);
    }
    enable_all(1u);
    heartbeat_all(MWSHS_STATE_IDLE); tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_IDLE && count_cmd(MWSHS_CMD_CLEAR_ERRORS) == 0u);
    enable_all(0u); tick_after(2);
    g_motorSHS[0].enable = 1u; tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_WAIT_CL);
    heartbeat_all(MWSHS_STATE_CLOSED_LOOP); tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_RUN);
    tick_after(201);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_OFFLINE);
    tx_count = 0;
    heartbeat_all(MWSHS_STATE_IDLE); tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_IDLE && count_cmd(MWSHS_CMD_CLEAR_ERRORS) == 0u);
    tick_after(2); CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_IDLE);
    g_motorSHS[0].enable = 0u; tick_after(2);
    g_motorSHS[0].enable = 1u; tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_WAIT_CL);
}

/* R2：配置顺序及 WAIT_CL 的零力矩看门狗不变。 */
static void test_r2_watchdog(test_stats_t *t) {
    heartbeat_all(MWSHS_STATE_IDLE); tick_after(2);
    g_motorSHS[0].enable = 1u; tx_count = 0; tick_after(2);
    unsigned clear = tx_count;
    for (unsigned i = 0; i < tx_count; ++i)
        if (tx_frames[i].can_id == ((1u << 5) | MWSHS_CMD_CLEAR_ERRORS) && tx_frames[i].bus == 0u) clear = i;
    CHECK(t, clear > 0u && clear + 4u < tx_count);
    if (clear > 0u && clear + 4u < tx_count) {
        const uint8_t expected[] = {MWSHS_CMD_TORQUE, MWSHS_CMD_CLEAR_ERRORS, MWSHS_CMD_MODE,
                                  MWSHS_CMD_LIMITS, MWSHS_CMD_TORQUE, MWSHS_CMD_STATE};
        for (unsigned j = 0; j < sizeof(expected); ++j)
            CHECK(t, (tx_frames[clear - 1u + j].can_id & 31u) == expected[j]);
        float limits[2]; memcpy(limits, tx_frames[clear + 2u].data, 8);
        CHECK(t, limits[0] == 10.0f && limits[1] == 20.0f);
        CHECK(t, tx_frames[clear + 1u].data[0] == MWSHS_CTRL_TORQUE && tx_frames[clear + 1u].data[4] == MWSHS_INPUT_DIRECT);
        CHECK(t, tx_frames[clear + 4u].data[0] == MWSHS_STATE_CLOSED_LOOP);
    }
    tx_count = 0; tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_WAIT_CL && count_motor_cmd(0, MWSHS_CMD_TORQUE) == 1u);
    const uint8_t zero[8] = {0};
    for (unsigned i = 0; i < tx_count; ++i)
        if ((tx_frames[i].can_id & 31u) == MWSHS_CMD_TORQUE) CHECK(t, memcmp(tx_frames[i].data, zero, 8) == 0);
    heartbeat_all(MWSHS_STATE_CLOSED_LOOP); tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_RUN);
    g_motorSHS[0].target = 0.25f; tx_count = 0; tick_after(2);
    for (unsigned i = 0; i < tx_count; ++i) {
        if (tx_frames[i].can_id == ((1u << 5) | MWSHS_CMD_TORQUE) && tx_frames[i].bus == 0u) {
            float target; memcpy(&target, tx_frames[i].data, 4); CHECK(t, target == 0.25f);
        }
    }
}

/* R3：模式切换先退出闭环、SWITCH 喂狗，再确认新模式闭环。 */
static void test_r3_switch(test_stats_t *t) {
    start_all_running(t);
    g_motorSHS[0].mode = APP_SHS_MODE_VEL; tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_SWITCH && count_motor_cmd(0, MWSHS_CMD_STATE) == 1u);
    tx_count = 0; tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_SWITCH && count_motor_cmd(0, MWSHS_CMD_TORQUE) == 1u);
    heartbeat_all(MWSHS_STATE_IDLE); tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_WAIT_CL && g_motorSHS[0].active_mode == APP_SHS_MODE_VEL);
    heartbeat_all(MWSHS_STATE_CLOSED_LOOP); tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_RUN);
    g_motorSHS[0].target = 2.0f; tx_count = 0; tick_after(2);
    CHECK(t, count_motor_cmd(0, MWSHS_CMD_VEL) == 1u);
    for (unsigned i = 0; i < tx_count; ++i)
        if (tx_frames[i].bus == 0u && tx_frames[i].can_id == 0x2du) {
            float target[2]; memcpy(target, tx_frames[i].data, 8);
            CHECK(t, target[0] == 2.0f && target[1] == 0.0f);
        }
    g_motorSHS[0].enable = 0u; tx_count = 0; tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_IDLE && count_motor_cmd(0, MWSHS_CMD_VEL) == 0u);
}

/* R4：保持通信新鲜，单独验证闭环超时而非离线超时。 */
static void test_r4_cl_timeout(test_stats_t *t) {
    heartbeat_all(MWSHS_STATE_IDLE); tick_after(2);
    g_motorSHS[0].enable = 1u; tick_after(2);
    for (unsigned i = 0; i < 26; ++i) { heartbeat_all(MWSHS_STATE_IDLE); tick_after(20); }
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_FAULT && g_motorSHS[0].fault == APP_SHS_FAULT_CL_TIMEOUT);
    CHECK(t, count_motor_cmd(0, MWSHS_CMD_ERROR) == 1u);
    tick_after(2); CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_FAULT);
    g_motorSHS[0].enable = 0u; tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_IDLE);
}

/* R5：SWITCH 超时沿用 500 ms 门槛。 */
static void test_r5_switch_timeout(test_stats_t *t) {
    start_all_running(t);
    g_motorSHS[0].mode = APP_SHS_MODE_POS; tick_after(2);
    for (unsigned i = 0; i < 26; ++i) { heartbeat_all(MWSHS_STATE_CLOSED_LOOP); tick_after(20); }
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_FAULT && g_motorSHS[0].fault == APP_SHS_FAULT_SWITCH_TIMEOUT);
}

/* R6：电机错误、丢闭环和非法模式分别保留原故障分类。 */
static void test_r6_faults(test_stats_t *t) {
    start_all_running(t);
    const uint8_t bad[8] = {1, 0, 0, 0, MWSHS_STATE_CLOSED_LOOP, 0, 0, 0};
    recv_standard(0, 0x21, bad, 8); tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_FAULT && g_motorSHS[0].fault == APP_SHS_FAULT_AXIS_ERROR);
    reset_fixture(); start_all_running(t);
    heartbeat_all(MWSHS_STATE_IDLE); tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_FAULT && g_motorSHS[0].fault == APP_SHS_FAULT_LOST_CL);
    reset_fixture(); start_all_running(t);
    g_motorSHS[0].mode = (app_motorSHS_mode_t)0; tick_after(2);
    CHECK(t, g_motorSHS[0].phase == APP_SHS_PH_FAULT && g_motorSHS[0].fault == APP_SHS_FAULT_BAD_MODE);
}

/* R7：转子侧目标、NaN 和无穷限幅保持，不引入新的控制策略。 */
static void test_r7_targets(test_stats_t *t) {
    start_all_running(t);
    const float input[] = {NAN, INFINITY, -INFINITY, 0.125f};
    const float expected[] = {0.0f, 1.0f, -1.0f, 0.125f};
    for (unsigned k = 0; k < 4; ++k) {
        g_motorSHS[0].target = input[k]; tx_count = 0; tick_after(2);
        CHECK(t, count_motor_cmd(0, MWSHS_CMD_TORQUE) == 1u);
        for (unsigned i = 0; i < tx_count; ++i)
            if (tx_frames[i].bus == 0u && tx_frames[i].can_id == 0x2eu) {
                float value; memcpy(&value, tx_frames[i].data, 4); CHECK(t, value == expected[k]);
            }
    }
}

/* 执行全部独立需求场景并汇总结果，单个断言失败不阻止其余场景执行。 */
int main(void) {
    test_stats_t stats = {0u, 0u};
    void (*const tests[])(test_stats_t *) = {
        test_m1_error_u64, test_m2_error_u32, test_m3_move_inc, test_m4_estop_frame,
        test_k1_kill_running, test_k2_kill_offline, test_k3_kill_latched,
        test_k4_estop_period, test_k5_release_rearm, test_k6_live_watch_init,
        test_r1_offline_rearm, test_r2_watchdog, test_r3_switch, test_r4_cl_timeout,
        test_r5_switch_timeout, test_r6_faults, test_r7_targets
    };
    const unsigned count = (unsigned)(sizeof(tests) / sizeof(tests[0]));
    for (unsigned i = 0u; i < count; ++i) {
        reset_fixture();
        tests[i](&stats);
        CHECK(&stats, tx_overflow == 0u);
    }
    printf("Scenarios: %u; PASS: %u; FAIL: %u\n", count, stats.passed, stats.failed);
    return stats.failed == 0u ? 0 : 1;
}
