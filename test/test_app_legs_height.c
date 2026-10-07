/* 真正执行腿控制接线；电机反馈固定、姿态修正关闭，不模拟物理运动。 */
#include "app_legs.h"
#include "app_motorSHS.h"
#include "app_imu.h"
#include <math.h>
#include <stdio.h>

volatile app_motorSHS_state_t g_motorSHS[APP_MOTORSHS_NUM];
volatile imu_debug_t g_imu;
static uint32_t now;
static unsigned passed, failed;
#define CHECK(x) do { if (x) ++passed; else { ++failed; printf("FAIL %d: %s\n", __LINE__, #x); } } while (0)
#define NEAR(a,b) CHECK(fabsf((a)-(b)) < 2e-5f)
uint32_t app_ctrl_ms(void) { return now; }
static void ticks(unsigned n) { while (n--) { app_legs_tick(); now += 2; } }
static void heights(float z) { for (unsigned i = 0; i < 4; ++i) NEAR(g_legs.p_ref[i][1], z); }
int main(void) {
    app_legs_init();
    for (unsigned i = 0; i < APP_MOTORSHS_NUM; ++i) g_motorSHS[i].phase = APP_SHS_PH_RUN;
    g_legs.zero_req = 1; ticks(1); CHECK(g_legs.zeroed);
    g_legs.stand_z = LEGS_Z_MAX;
    ticks(1000); /* PASSIVE 中不能提前追到高目标。 */
    g_legs.stand_z = NAN; g_legs.cmd = LEGS_STAND; ticks(800);
    CHECK(g_legs.mode == LEGS_STAND); heights(0.28f);
    g_legs.stand_z = 10.0f;
    for (unsigned n = 0; n < 1100; ++n) {
        float prev = g_legs.p_ref[0][1]; ticks(1);
        CHECK(g_legs.p_ref[0][1] >= prev);
        CHECK(g_legs.p_ref[0][1] - prev <= LEGS_Z_RATE * 0.002f + 1e-6f);
    }
    heights(LEGS_Z_MAX); CHECK(g_legs.stand_z == 10.0f);
    g_legs.stand_z = -10.0f; ticks(2000); heights(LEGS_Z_MIN);
    g_legs.stand_z = NAN; ticks(10); heights(LEGS_Z_MIN);
    g_legs.stand_z = INFINITY; ticks(10); heights(LEGS_Z_MIN);
    g_legs.stand_z = 0.30f; ticks(1100); heights(0.30f);
    g_legs.cmd = LEGS_TROT; g_legs.height = 0; ticks(1);
    CHECK(g_legs.mode == LEGS_TROT); heights(0.30f);
    g_legs.stand_z = LEGS_Z_MAX; ticks(1200); heights(0.30f);
    /* 返回站立保留 1.5 s 入口渐变，同时名义高度继续以 0.05 m/s 追目标。 */
    g_legs.cmd = LEGS_STAND; ticks(1); CHECK(g_legs.p_ref[0][1] < 0.20f);
    ticks(750); CHECK(g_legs.p_ref[0][1] > 0.374f && g_legs.p_ref[0][1] < 0.377f);
    ticks(100); heights(LEGS_Z_MAX);
    g_legs.cmd = LEGS_HOLD; ticks(1);
    g_legs.stand_z = LEGS_Z_MIN; ticks(2000);
    g_legs.stand_z = NAN; g_legs.cmd = LEGS_STAND; ticks(800); heights(LEGS_Z_MAX);
    CHECK(g_legs.fault == LEGS_FAULT_NONE);
    printf("legs height wiring PASS=%u FAIL=%u\n", passed, failed);
    return failed != 0;
}
