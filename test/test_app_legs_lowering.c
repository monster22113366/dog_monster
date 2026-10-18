/* 真正执行腿控制接线；反馈固定、姿态修正关闭，通过足端目标观察稳定站立名义高度。 */
#include "app_legs.h"
#include "app_motorSHS.h"
#include "app_imu.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

volatile app_motorSHS_state_t g_motorSHS[APP_MOTORSHS_NUM];
volatile imu_debug_t g_imu;
static uint32_t now;
static unsigned passed, failed;
#define CHECK(x) do { if (x) ++passed; else { ++failed; printf("FAIL %d: %s\n", __LINE__, #x); } } while (0)
uint32_t app_ctrl_ms(void) { return now; }
static void ticks(unsigned n) { while (n--) { app_legs_tick(); now += 2; } }
static void enabled(unsigned value) {
    for (unsigned i = 0; i < APP_MOTORSHS_NUM; ++i) {
        CHECK(g_motorSHS[i].enable == value);
        if (!value) CHECK(g_motorSHS[i].target == 0.0f);
    }
}
static void passive(void) {
    CHECK(g_legs.mode == LEGS_PASSIVE);
    enabled(0);
    for (unsigned i = 0; i < 4; ++i)
        for (unsigned j = 0; j < 2; ++j) CHECK(g_legs.tau[i][j] == 0.0f);
}
static void setup(unsigned mode) {
    memset((void *)g_motorSHS, 0, sizeof(g_motorSHS));
    now = 0;
    app_legs_init();
    for (unsigned i = 0; i < APP_MOTORSHS_NUM; ++i) g_motorSHS[i].phase = APP_SHS_PH_RUN;
    g_legs.zero_req = 1; ticks(1); CHECK(g_legs.zeroed);
    g_legs.cmd = mode; ticks(800);
    CHECK(g_legs.mode == mode); enabled(mode != LEGS_PASSIVE);
}
static void lower(void) {
    g_legs.cmd = LEGS_PASSIVE; ticks(1);
    CHECK(g_legs.cmd == LEGS_PASSIVE);
    CHECK(g_legs.mode == LEGS_STAND); enabled(1);
}
int main(void) {
    /* 稳定站立缓降；遥控持续改写 stand_z 不影响下降目标。 */
    setup(LEGS_STAND);
    float prev = g_legs.p_ref[0][1];
    lower();
    CHECK(g_legs.p_ref[0][1] < prev);
    prev = g_legs.p_ref[0][1];
    unsigned n;
    for (n = 0; n < 4000 && g_legs.mode != LEGS_PASSIVE; ++n) {
        g_legs.stand_z = n % 2 ? LEGS_Z_MAX : NAN;
        ticks(1); CHECK(g_legs.cmd == LEGS_PASSIVE);
        if (g_legs.mode == LEGS_PASSIVE) {
            CHECK(prev <= LEGS_Z_LOWEST + 0.002f + LEGS_LOWER_RATE * 0.002f + 1e-6f);
            break;
        }
        CHECK(g_legs.mode == LEGS_STAND); enabled(1);
        for (unsigned i = 0; i < 4; ++i) {
            CHECK(g_legs.p_ref[i][1] <= prev + 1e-6f);
            CHECK(prev - g_legs.p_ref[i][1] <= LEGS_LOWER_RATE * 0.002f + 1e-6f);
            CHECK(g_legs.p_ref[i][1] >= LEGS_Z_LOWEST);
        }
        prev = g_legs.p_ref[0][1];
    }
    CHECK(n < 4000); passive(); ticks(10); passive();

    /* 重新请求站立取消降落，超过原降落时长仍保持使能。 */
    setup(LEGS_STAND); lower(); ticks(200);
    prev = g_legs.p_ref[0][1];
    g_legs.cmd = LEGS_STAND; ticks(1);
    CHECK(g_legs.p_ref[0][1] > prev); enabled(1);
    ticks(4000); CHECK(g_legs.mode == LEGS_STAND); enabled(1);

    /* 降落中故障、离线和无效运动学反馈当拍失能。 */
    for (unsigned fault = 0; fault < 3; ++fault) {
        setup(LEGS_STAND); lower(); ticks(100);
        if (fault == 0) g_motorSHS[0].phase = APP_SHS_PH_FAULT;
        else if (fault == 1) g_motorSHS[0].phase = APP_SHS_PH_OFFLINE;
        else g_motorSHS[0].fb.pos = NAN;
        ticks(1); passive();
        CHECK(g_legs.fault == (fault == 2 ? LEGS_FAULT_KIN : LEGS_FAULT_MOTOR));
        g_motorSHS[0].phase = APP_SHS_PH_RUN; g_motorSHS[0].fb.pos = 0;
        ticks(10); passive();
    }

    setup(LEGS_HOLD); g_legs.cmd = LEGS_PASSIVE; ticks(1); passive();

    /* 小跑先捕获反馈回到站立，复用完整 1.5 s 入口渐变。 */
    setup(LEGS_STAND);
    g_legs.cmd = LEGS_TROT; ticks(100); CHECK(g_legs.mode == LEGS_TROT);
    lower();
    CHECK(fabsf(g_legs.p_ref[0][1] - g_legs.p[0][1]) < 2e-5f);
    for (n = 0; n < 4000 && g_legs.mode != LEGS_PASSIVE; ++n) {
        ticks(1);
        if (n < 749) CHECK(g_legs.mode == LEGS_STAND);
        if (g_legs.mode == LEGS_STAND) enabled(1);
    }
    CHECK(n < 4000); passive();

    /* 未全部 RUN 的站立请求被动模式立即失能。 */
    setup(LEGS_STAND); g_motorSHS[0].phase = APP_SHS_PH_WAIT_CL;
    g_legs.cmd = LEGS_PASSIVE; ticks(1); passive();
    setup(LEGS_STAND); g_legs.zeroed = 0;
    g_legs.cmd = LEGS_PASSIVE; ticks(1); passive();

    printf("legs lowering wiring PASS=%u FAIL=%u\n", passed, failed);
    return failed != 0;
}
