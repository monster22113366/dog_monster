/* 真实轮控和混控组件；电机、腿反馈与 CMSIS 临界区使用内存桩。 */
#include "app_chassis.h"
#include "app_legs.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

volatile app_motorQZB_t g_motorQZB[4];
volatile legs_debug_t g_legs;
uint32_t test_primask, test_critical_entries;
static unsigned passed, failed;
#define CHECK(x) do { if (x) ++passed; else { ++failed; printf("FAIL %d: %s\n", __LINE__, #x); } } while (0)
#define NEAR(a,b) CHECK(fabsf((a)-(b)) < 0.0001f)
float app_legs_trot_phase(uint8_t i) { CHECK(test_primask == 0u); return i % 2u ? 0.75f : 0.25f; }
static void ticks(unsigned n) { while (n--) app_chassis_tick(); }
static void setup(void) {
    memset((void *)g_motorQZB, 0, sizeof(g_motorQZB));
    memset((void *)&g_legs, 0, sizeof(g_legs));
    app_chassis_init();
    g_legs.mode = LEGS_STAND;
    g_chassis.enable = 1u;
    g_chassis.mode_req = CHASSIS_DRIVE;
    g_chassis.fwd = 1.0f;
    for (unsigned i = 0; i < 4; ++i) {
        g_motorQZB[i].online = 1u;
        g_motorQZB[i].phase = APP_QZB_RUN;
    }
}
static void check_off(void) {
    CHECK(g_chassis.mode == CHASSIS_OFF);
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(g_motorQZB[i].enable == 0);
        NEAR(g_chassis.target[i], 0.0f);
    }
}
static void test_disabled(void) {
    setup();
    app_chassis_init();
    CHECK(g_chassis.enable == 0 && g_chassis.mode_req == CHASSIS_HOLD);
    NEAR(g_chassis.vmax, APP_CHASSIS_VMAX);
    g_chassis.enable = 1; g_chassis.mode_req = CHASSIS_DRIVE; g_chassis.fwd = 1;
    ticks(50);
    g_chassis.enable = 0;
    ticks(1); check_off(); /* 先释放，后续保留原台架不抢写断言。 */
    app_motorQZB_t before[4];
    for (unsigned i = 0; i < 4; ++i) {
        g_motorQZB[i].enable = (uint8_t)(i & 1);
        g_motorQZB[i].mode = (uint8_t)(i + 1);
        g_motorQZB[i].vel = 3.0f + i;
        g_motorQZB[i].vel_kd = 0.3f + i;
        g_motorQZB[i].fb.vel = (float)i;
        g_motorQZB[i].online = (uint8_t)(i & 1);
        g_motorQZB[i].phase = i == 1 ? APP_QZB_RUN : APP_QZB_FAULT;
        before[i] = g_motorQZB[i];
    }
    for (unsigned n = 0; n < 40; ++n) {
        g_chassis.mode_req = (uint8_t)(n % 4);
        g_chassis.fwd = NAN; g_chassis.vmax = INFINITY;
        app_chassis_tick();
        for (unsigned i = 0; i < 4; ++i) {
            CHECK(g_motorQZB[i].enable == before[i].enable);
            CHECK(g_motorQZB[i].mode == before[i].mode);
            NEAR(g_motorQZB[i].vel, before[i].vel);
            NEAR(g_motorQZB[i].vel_kd, before[i].vel_kd);
            NEAR(g_chassis.vel[i], i & 1 ? (float)i : -(float)i);
        }
    }
    CHECK(g_chassis.online_mask == 10u && g_chassis.running_mask == 2u);
    CHECK(*(const uint8_t *)g_chassis_vars.vars[3].addr == 2u);
    const float *logged_vel = g_chassis_vars.vars[2].addr;
    for (unsigned i = 0; i < 4; ++i) NEAR(logged_vel[i], g_chassis.vel[i]);
}
/* 按对象字节检查，连同未参与轮控的输入、反馈和填充字节也不得改写。 */
static void snapshot_motors(unsigned char before[sizeof(g_motorQZB)]) {
    const volatile unsigned char *bytes = (const volatile unsigned char *)g_motorQZB;
    for (unsigned i = 0; i < sizeof(g_motorQZB); ++i) before[i] = bytes[i];
}
static void check_motors_unchanged(const unsigned char before[sizeof(g_motorQZB)]) {
    const volatile unsigned char *bytes = (const volatile unsigned char *)g_motorQZB;
    for (unsigned i = 0; i < sizeof(g_motorQZB); ++i) CHECK(bytes[i] == before[i]);
}
static void test_never_owned(void) {
    setup();
    g_chassis.enable = 0u; /* 尚未 tick，置 1 本身不构成接管。 */
    for (unsigned reset = 0; reset < 2; ++reset) {
        if (reset) app_chassis_init(); /* 上电默认一直为 0 的阶段一。 */
        for (unsigned i = 0; i < 4; ++i) {
            g_motorQZB[i].enable = 1u;
            g_motorQZB[i].mode = MOTORQZB_MODE_POSITION;
            g_motorQZB[i].vel = 2.0f + i;
            g_motorQZB[i].vel_kd = 0.25f + i;
            g_motorQZB[i].tq = 0.5f + i;
            g_motorQZB[i].pos = 1.5f + i;
        }
        unsigned char before[sizeof(g_motorQZB)];
        snapshot_motors(before);
        for (unsigned n = 0; n < 8; ++n) {
            ticks(1);
            CHECK(g_chassis.mode == CHASSIS_OFF);
            check_motors_unchanged(before);
        }
    }
}
static void test_enable_release(void) {
    for (unsigned hold = 0; hold < 2; ++hold) {
        setup(); ticks(50);
        if (hold) { g_chassis.mode_req = CHASSIS_HOLD; ticks(1); }
        CHECK(g_chassis.mode == (hold ? CHASSIS_HOLD : CHASSIS_DRIVE));
        CHECK(g_chassis.running_mask == 0x0fu);
        unsigned char before[sizeof(g_motorQZB)];
        for (unsigned i = 0; i < 4; ++i) {
            CHECK(g_motorQZB[i].enable == 1u);
            CHECK(g_chassis.target[i] > APP_CHASSIS_ACC * 0.002f);
            g_motorQZB[i].tq = 0.5f + i;
            g_motorQZB[i].pos = 1.5f + i;
            g_motorQZB[i].pos_kp = 2.5f + i;
            g_motorQZB[i].pos_kd = 0.25f + i;
            g_motorQZB[i].clear_error = 1u;
        }
        snapshot_motors(before);
        for (unsigned i = 0; i < 4; ++i)
            before[i * sizeof(app_motorQZB_t) + offsetof(app_motorQZB_t, enable)] = 0u;
        g_chassis.enable = 0u;
        test_primask = hold; /* 释放也须恢复调用方的屏蔽状态。 */
        ticks(1); check_off();
        CHECK(test_primask == hold); test_primask = 0u;
        check_motors_unchanged(before);
        CHECK(*(const uint8_t *)g_chassis_vars.vars[0].addr == CHASSIS_OFF);
        const float *logged_target = g_chassis_vars.vars[1].addr;
        for (unsigned i = 0; i < 4; ++i) NEAR(logged_target[i], 0.0f);
        ticks(3); check_motors_unchanged(before);
        for (unsigned i = 0; i < 4; ++i) {
            g_motorQZB[i].enable = 1u;
            g_motorQZB[i].vel = 5.0f + i;
        }
        snapshot_motors(before);
        for (unsigned n = 0; n < 8; ++n) {
            ticks(1); check_motors_unchanged(before);
            CHECK(g_chassis.mode == CHASSIS_OFF);
        }
        g_chassis.mode_req = CHASSIS_DRIVE; g_chassis.enable = 1u;
        ticks(1);
        CHECK(g_chassis.mode == CHASSIS_DRIVE);
        for (unsigned i = 0; i < 4; ++i) {
            CHECK(g_motorQZB[i].enable == 1u);
            CHECK(g_chassis.target[i] > 0.0f);
            CHECK(g_chassis.target[i] <= APP_CHASSIS_ACC * (APP_CHASSIS_PERIOD_MS * 0.001f));
        }
        ticks(200);
        for (unsigned i = 0; i < 4; ++i) NEAR(g_chassis.target[i], APP_CHASSIS_VMAX);
        g_chassis.enable = 0u; ticks(1); check_off(); /* 再次接管后仍能释放。 */
    }
}
static void test_release_fault_latch(void) {
    for (unsigned acknowledged = 0; acknowledged < 2; ++acknowledged) {
        setup(); ticks(20);
        g_motorQZB[2].phase = APP_QZB_FAULT;
        g_motorQZB[2].fault = APP_QZB_FAULT_MOTOR;
        ticks(1); check_off();
        if (acknowledged) { g_chassis.mode_req = CHASSIS_OFF; ticks(1); }
        g_chassis.enable = 0u;
        g_chassis.mode_req = CHASSIS_OFF;
        ticks(3); check_off();
        CHECK(g_chassis.fault == APP_QZB_FAULT_MOTOR);
        g_motorQZB[2].phase = APP_QZB_RUN;
        g_chassis.mode_req = CHASSIS_DRIVE; g_chassis.enable = 1u;
        ticks(1);
        if (!acknowledged) {
            check_off(); CHECK(g_chassis.fault == APP_QZB_FAULT_MOTOR);
            g_chassis.mode_req = CHASSIS_OFF; ticks(1); check_off();
            g_chassis.mode_req = CHASSIS_DRIVE; ticks(1);
        }
        CHECK(g_chassis.mode == CHASSIS_DRIVE);
        CHECK(g_chassis.fault == APP_QZB_FAULT_NONE);
        /* 释放不重置已全部在线的 s_ready：再次离线仍须锁存。 */
        g_chassis.enable = 0u; ticks(1);
        g_motorQZB[2].online = 0u; g_motorQZB[2].phase = APP_QZB_OFFLINE;
        g_chassis.enable = 1u; ticks(1); check_off();
        CHECK(g_chassis.fault == APP_QZB_FAULT_OFFLINE);
    }
}
static void test_motion(void) {
    setup();
    for (unsigned n = 0; n < 200; ++n) {
        float prev = g_chassis.target[0];
        app_chassis_tick();
        CHECK(g_chassis.target[0] - prev <= APP_CHASSIS_ACC * 0.002f + 1e-5f);
    }
    for (unsigned i = 0; i < 4; ++i) {
        NEAR(g_chassis.target[i], 7.0f);
        NEAR(g_motorQZB[i].vel, i & 1 ? 7.0f : -7.0f);
        NEAR(g_motorQZB[i].vel_kd, APP_CHASSIS_DRIVE_KD);
        CHECK(g_motorQZB[i].enable && g_motorQZB[i].mode == MOTORQZB_MODE_SPEED);
    }
    g_chassis.mode_req = CHASSIS_HOLD;
    ticks(1); CHECK(g_chassis.target[0] > 0.0f);
    for (unsigned n = 0; n < 100; ++n) {
        float prev = g_chassis.target[0];
        ticks(1);
        CHECK(prev - g_chassis.target[0] <= APP_CHASSIS_DEC * 0.002f + 1e-5f);
    }
    for (unsigned i = 0; i < 4; ++i) {
        NEAR(g_chassis.target[i], 0.0f);
        CHECK(g_motorQZB[i].enable && g_motorQZB[i].mode == MOTORQZB_MODE_SPEED);
        NEAR(g_motorQZB[i].vel_kd, APP_CHASSIS_HOLD_KD);
    }
    g_chassis.mode_req = CHASSIS_DRIVE; ticks(200);
    g_chassis.fwd = -1.0f;
    int saw_zero = 0;
    for (unsigned n = 0; n < 300; ++n) {
        float prev = g_chassis.target[0];
        ticks(1);
        float cur = g_chassis.target[0];
        CHECK(fabsf(cur-prev) <= (prev > 0 ? APP_CHASSIS_DEC : APP_CHASSIS_ACC) * 0.002f + 1e-5f);
        if (cur == 0.0f) saw_zero = 1;
        if (cur < 0.0f) CHECK(saw_zero);
    }
    for (unsigned i = 0; i < 4; ++i) NEAR(g_chassis.target[i], -7.0f);
    g_chassis.mode_req = CHASSIS_OFF; ticks(1); check_off();
    g_chassis.mode_req = CHASSIS_DRIVE; ticks(1);
    NEAR(g_chassis.target[0], -APP_CHASSIS_ACC * 0.002f);
    g_chassis.fwd = 0; g_chassis.yaw = 1; ticks(400);
    NEAR(g_chassis.target[0], 7); NEAR(g_chassis.target[1], -7);
    NEAR(g_chassis.target[2], 7); NEAR(g_chassis.target[3], -7);
    g_chassis.fwd = 1; g_chassis.yaw = 0.5f; ticks(400);
    NEAR(g_chassis.target[0], 7); NEAR(g_chassis.target[1], 7.0f/3.0f);
    g_chassis.yaw = 0; g_chassis.vmax = 999; ticks(500);
    NEAR(g_chassis.target[0], APP_CHASSIS_VMAX_LIMIT);
    NEAR(g_chassis.vmax, 999); NEAR(g_chassis.fwd, 1); NEAR(g_chassis.yaw, 0);
    const float invalid[] = {-1.0f, NAN, INFINITY};
    for (unsigned j = 0; j < 3; ++j) {
        g_chassis.vmax = invalid[j]; ticks(500);
        for (unsigned i = 0; i < 4; ++i) NEAR(g_chassis.target[i], 0);
    }
    g_chassis.vmax = 7; g_chassis.fwd = NAN; ticks(200);
    for (unsigned i = 0; i < 4; ++i) NEAR(g_chassis.target[i], 0);
    g_chassis.fwd = 1; g_chassis.yaw = NAN; ticks(200);
    for (unsigned i = 0; i < 4; ++i) NEAR(g_chassis.target[i], 0);
}
static void test_legs_and_fault(void) {
    setup(); g_legs.mode = LEGS_PASSIVE; ticks(1);
#if APP_CHASSIS_IGNORE_LEGS
    CHECK(g_chassis.mode == CHASSIS_DRIVE);
#else
    check_off();
#endif
    CHECK(g_chassis.mode_req == CHASSIS_DRIVE);
    g_legs.mode = LEGS_TROT; ticks(300);
    CHECK(g_chassis.mode == (APP_CHASSIS_TROT_DRIVE ? CHASSIS_DRIVE : CHASSIS_HOLD));
    for (unsigned i = 0; i < 4; ++i)
        NEAR(g_chassis.target[i], APP_CHASSIS_TROT_DRIVE && (i & 1) ? 7.0f : 0.0f);
    for (unsigned j = 0; j < 2; ++j) {
        setup(); ticks(1);
        g_motorQZB[2].phase = j ? APP_QZB_OFFLINE : APP_QZB_FAULT;
        g_motorQZB[2].fault = APP_QZB_FAULT_MOTOR;
        ticks(1); check_off();
        CHECK(g_chassis.fault == (j ? APP_QZB_FAULT_OFFLINE : APP_QZB_FAULT_MOTOR));
        CHECK(g_chassis.mode_req == CHASSIS_DRIVE);
        ticks(4); check_off();
        g_motorQZB[2].phase = APP_QZB_IDLE; ticks(4); check_off();
        g_chassis.mode_req = CHASSIS_OFF; ticks(1); check_off();
        g_chassis.mode_req = j ? CHASSIS_HOLD : CHASSIS_DRIVE; ticks(1);
        CHECK(g_chassis.mode == g_chassis.mode_req && g_chassis.fault == APP_QZB_FAULT_NONE);
    }
    setup(); ticks(1); g_motorQZB[0].phase = APP_QZB_FAULT; ticks(1);
    g_chassis.mode_req = CHASSIS_OFF; ticks(1);
    g_chassis.mode_req = CHASSIS_DRIVE; ticks(1); check_off();
    g_motorQZB[0].phase = APP_QZB_IDLE; ticks(1); CHECK(g_chassis.mode == CHASSIS_DRIVE);
    setup();
    for (unsigned i = 0; i < 4; ++i) { g_motorQZB[i].online = 0; g_motorQZB[i].phase = APP_QZB_OFFLINE; }
    ticks(5); check_off(); CHECK(g_chassis.fault == APP_QZB_FAULT_NONE);
    for (unsigned i = 0; i < 4; ++i) {
        g_motorQZB[i].online = 1; g_motorQZB[i].phase = APP_QZB_IDLE; ticks(1);
        if (i < 3) check_off();
    }
    CHECK(g_chassis.mode == CHASSIS_DRIVE);
    CHECK(g_chassis.online_mask == 15 && g_chassis.running_mask == 0);
    setup(); g_motorQZB[1].phase = APP_QZB_FAULT; g_motorQZB[1].fault = APP_QZB_FAULT_MOTOR;
    ticks(1); check_off(); CHECK(g_chassis.fault == APP_QZB_FAULT_MOTOR);
    /* 已屏蔽中断的调用方返回后仍保持屏蔽。 */
    test_primask = 1; ticks(1); CHECK(test_primask == 1); test_primask = 0;
}
/* 两种宏配置共用场景，默认配置仍检查 PASSIVE 联锁。 */
static void test_bench_interlocks(void) {
    setup(); g_legs.mode = LEGS_PASSIVE; ticks(200);
#if APP_CHASSIS_IGNORE_LEGS
    CHECK(g_chassis.mode == CHASSIS_DRIVE);
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(g_motorQZB[i].enable == 1u);
        CHECK(g_motorQZB[i].mode == MOTORQZB_MODE_SPEED);
        NEAR(g_motorQZB[i].vel, i & 1 ? 7.0f : -7.0f);
        NEAR(g_motorQZB[i].vel_kd, APP_CHASSIS_DRIVE_KD);
    }
#else
    check_off();
#endif
    g_chassis.mode_req = CHASSIS_HOLD; ticks(100);
#if APP_CHASSIS_IGNORE_LEGS
    CHECK(g_chassis.mode == CHASSIS_HOLD);
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(g_motorQZB[i].enable == 1u);
        CHECK(g_motorQZB[i].mode == MOTORQZB_MODE_SPEED);
        NEAR(g_motorQZB[i].vel, 0.0f);
        NEAR(g_motorQZB[i].vel_kd, APP_CHASSIS_HOLD_KD);
    }
#else
    check_off();
#endif
    for (unsigned missing = 0; missing < 4; ++missing) {
        setup(); g_legs.mode = LEGS_PASSIVE;
        g_motorQZB[missing].online = 0u;
        g_motorQZB[missing].phase = APP_QZB_OFFLINE;
        ticks(5); check_off(); CHECK(g_chassis.fault == APP_QZB_FAULT_NONE);
    }
    for (unsigned offline = 0; offline < 2; ++offline) {
        setup(); g_legs.mode = LEGS_PASSIVE; ticks(1);
        g_motorQZB[2].phase = offline ? APP_QZB_OFFLINE : APP_QZB_FAULT;
        g_motorQZB[2].online = !offline;
        g_motorQZB[2].fault = APP_QZB_FAULT_MOTOR;
        ticks(1); check_off();
        CHECK(g_chassis.fault == (offline ? APP_QZB_FAULT_OFFLINE : APP_QZB_FAULT_MOTOR));
        g_motorQZB[2].phase = APP_QZB_RUN; g_motorQZB[2].online = 1u;
        ticks(4); check_off(); CHECK(g_chassis.fault != APP_QZB_FAULT_NONE);
        g_chassis.mode_req = CHASSIS_OFF; ticks(1); check_off();
        g_chassis.mode_req = CHASSIS_DRIVE; ticks(1);
        CHECK(g_chassis.fault == APP_QZB_FAULT_NONE);
        CHECK(g_chassis.mode == (APP_CHASSIS_IGNORE_LEGS ? CHASSIS_DRIVE : CHASSIS_OFF));
        /* OFF 确认可提前记住，但故障持续时绝不恢复。 */
        g_motorQZB[2].phase = APP_QZB_FAULT; ticks(1); check_off();
        g_chassis.mode_req = CHASSIS_OFF; ticks(1); check_off();
        g_chassis.mode_req = CHASSIS_DRIVE; ticks(3); check_off();
        CHECK(g_chassis.fault != APP_QZB_FAULT_NONE);
        g_motorQZB[2].phase = APP_QZB_RUN; ticks(1);
        CHECK(g_chassis.fault == APP_QZB_FAULT_NONE);
        CHECK(g_chassis.mode == (APP_CHASSIS_IGNORE_LEGS ? CHASSIS_DRIVE : CHASSIS_OFF));
    }
    setup(); g_legs.mode = LEGS_PASSIVE;
    for (unsigned req = CHASSIS_DRIVE + 1u; req <= UINT8_MAX; ++req) {
        g_chassis.mode_req = (uint8_t)req; ticks(1); check_off();
    }
    g_legs.mode = LEGS_TROT; g_chassis.mode_req = CHASSIS_DRIVE; ticks(300);
    CHECK(g_chassis.mode == (APP_CHASSIS_TROT_DRIVE ? CHASSIS_DRIVE : CHASSIS_HOLD));
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(g_motorQZB[i].enable == 1u && g_motorQZB[i].mode == MOTORQZB_MODE_SPEED);
        NEAR(g_motorQZB[i].vel_kd, APP_CHASSIS_TROT_DRIVE ? APP_CHASSIS_DRIVE_KD : APP_CHASSIS_HOLD_KD);
        NEAR(g_motorQZB[i].vel, APP_CHASSIS_TROT_DRIVE && (i & 1) ? 7.0f : 0.0f);
    }
}
int main(void) {
    test_disabled(); test_motion(); test_legs_and_fault();
    test_bench_interlocks();
    test_never_owned(); test_enable_release(); test_release_fault_latch();
    CHECK(test_critical_entries > 0 && test_primask == 0);
    CHECK(strcmp(g_chassis_vars.name, "chassis") == 0);
    printf("chassis TROT_DRIVE=%d IGNORE_LEGS=%d PASS=%u FAIL=%u\n",
           APP_CHASSIS_TROT_DRIVE, APP_CHASSIS_IGNORE_LEGS, passed, failed);
    return failed != 0;
}
