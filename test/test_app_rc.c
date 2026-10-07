/* 真实遥控任务与 SBUS 解码；内存帧桩不访问 UART、CAN 或硬件。 */
#include "app_rc.h"
#include "app_legs.h"
#include "app_chassis.h"
#include "app_motorQZB.h"
#include "sbus.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

volatile legs_debug_t g_legs;
volatile chassis_debug_t g_chassis;
volatile uint8_t g_motorSHS_kill;
volatile app_motorQZB_t g_motorQZB[APP_MOTORQZB_COUNT];
static unsigned clears;
void app_motorQZB_request_clear(void) {
    ++clears;
    for (unsigned i = 0; i < APP_MOTORQZB_COUNT; ++i) g_motorQZB[i].clear_error = 1;
}
static uint8_t raw[25];
static uint16_t channels[16];
static uint32_t seq, now;
static unsigned passed, failed, kills, releases;
#define LOSS_MODE (APP_RC_LOSS_RELEASE_MS == 0u ? CHASSIS_OFF : CHASSIS_HOLD)
#define CHECK(x) do { if (x) ++passed; else { ++failed; printf("FAIL %d: %s\n", __LINE__, #x); } } while (0)
#define NEAR(a,b) CHECK(fabsf((a)-(b)) < 1e-6f)
int bsp_sbus_init(void) { return 0; }
uint32_t bsp_sbus_read(uint8_t out[25]) { memcpy(out, raw, 25); return seq; }
void bsp_sbus_stats(uint32_t *bad, uint32_t *err) { *bad = *err = 0; }
uint32_t app_ctrl_ms(void) { return now; }
void app_motorSHS_kill(void) { g_motorSHS_kill = 1; ++kills; }
void app_motorSHS_kill_release(void) { g_motorSHS_kill = 0; ++releases; }
static void tick(void) { now += 10; app_rc_tick(); }
static void frame(uint8_t flags) {
    memset(raw, 0, sizeof(raw)); raw[0] = 0x0f; raw[23] = flags;
    for (unsigned i = 0; i < 16; ++i) {
        for (unsigned b = 0; b < 11; ++b) {
            unsigned bit = i * 11 + b;
            raw[1 + bit / 8] |= (uint8_t)(((channels[i] >> b) & 1) << (bit % 8));
        }
    }
    ++seq; tick();
}
static void frames(unsigned n) { while (n--) frame(0); }
static void reset(void) {
    seq = now = kills = releases = clears = 0;
    memset((void *)g_motorQZB, 0, sizeof(g_motorQZB));
    memset(raw, 0, sizeof(raw));
    memset((void *)&g_legs, 0, sizeof(g_legs));
    memset((void *)&g_chassis, 0, sizeof(g_chassis));
    g_motorSHS_kill = 0;
    for (unsigned i = 0; i < 16; ++i) channels[i] = 1024;
    channels[APP_RC_CH_MODE] = channels[APP_RC_CH_WHEEL] = 353;
    channels[APP_RC_CH_ESTOP] = channels[APP_RC_CH_ZERO] = 353;
    g_legs.mode = LEGS_STAND; g_legs.cmd = LEGS_HOLD;
    g_chassis.mode_req = CHASSIS_HOLD; g_chassis.vmax = 6.25f;
    g_chassis.mode = 77;
    app_rc_init();
}
static void setup(void) {
    reset(); g_rc.enable = 1;
    frame(0);
}
static void test_switch_and_axes(void) {
    setup();
    CHECK(g_chassis.enable && g_chassis.mode_req == CHASSIS_HOLD);
    CHECK(g_legs.cmd == LEGS_HOLD); CHECK(g_chassis.mode == 77);
    channels[APP_RC_CH_WHEEL] = 1695;
    channels[APP_RC_CH_FWD] = 1695; channels[APP_RC_CH_YAW] = 353;
    frame(0);
    for (unsigned i = 0; i < 5; ++i) tick(); /* 同一帧不能累加稳定计数。 */
    CHECK(g_chassis.mode_req == CHASSIS_HOLD); NEAR(g_chassis.fwd, 0);
    channels[APP_RC_CH_WHEEL] = 1024; frame(0);
    channels[APP_RC_CH_WHEEL] = 1695;
    frames(APP_RC_SWITCH_STABLE - 1); CHECK(g_chassis.mode_req == CHASSIS_HOLD);
    frame(0); CHECK(g_chassis.mode_req == CHASSIS_DRIVE);
    NEAR(g_chassis.fwd, 1); NEAR(g_chassis.yaw, -1); NEAR(g_chassis.vmax, 6.25f);
    channels[APP_RC_CH_FWD] = 1024 + 20; channels[APP_RC_CH_YAW] = 1024 - 20; frame(0);
    NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
    channels[APP_RC_CH_FWD] = 353; channels[APP_RC_CH_YAW] = 1695; frame(0);
    NEAR(g_chassis.fwd, -1); NEAR(g_chassis.yaw, 1);
    channels[APP_RC_CH_WHEEL] = 1024; frames(APP_RC_SWITCH_STABLE);
    CHECK(g_chassis.mode_req == CHASSIS_HOLD); NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
    channels[APP_RC_CH_WHEEL] = 353; frames(APP_RC_SWITCH_STABLE);
    CHECK(g_chassis.mode_req == CHASSIS_OFF);
    g_legs.stride = 0.06f;
    channels[APP_RC_CH_MODE] = 1695; frames(APP_RC_SWITCH_STABLE);
    CHECK(g_legs.cmd == LEGS_TROT);
    NEAR(g_legs.stride, 0); /* 发布请求这一拍、腿任务运行之前已清零。 */
    g_legs.cmd = LEGS_STAND;
    for (unsigned i = 0; i <= APP_RC_RETRY_MS/10; ++i) frame(0);
    CHECK(g_legs.cmd == LEGS_TROT);
}
/* STAND 绝对站高与 TROT 绝对步长分别穷举全部 11 位输入。 */
static void test_leg_mapping(void) {
    setup();
    const uint16_t values[] = {0, 353, 1024, 1695, 2047};
    const float expected[] = {LEGS_Z_MIN, LEGS_Z_MIN, (LEGS_Z_MIN+LEGS_Z_MAX)*0.5f, LEGS_Z_MAX, LEGS_Z_MAX};
    g_legs.stride = 0.012f;
    for (unsigned i = 0; i < 5; ++i) {
        channels[APP_RC_CH_LEG] = values[i]; frame(0); NEAR(g_legs.stand_z, expected[i]);
        CHECK(g_legs.stride == 0.012f);
    }
    float prev = LEGS_Z_MIN;
    for (unsigned v = 0; v <= 2047; ++v) {
        channels[APP_RC_CH_LEG] = (uint16_t)v; frame(0);
        CHECK(g_legs.stand_z >= prev && g_legs.stand_z <= LEGS_Z_MAX);
        CHECK(g_legs.stride == 0.012f); prev = g_legs.stand_z;
    }
    g_legs.mode = LEGS_TROT; g_legs.stand_z = 0.31f;
    channels[APP_RC_CH_LEG] = 353; frame(0);
    const float strides[] = {0, 0, 0.5f*APP_RC_STRIDE_MAX, APP_RC_STRIDE_MAX, APP_RC_STRIDE_MAX};
    for (unsigned i = 0; i < 5; ++i) {
        channels[APP_RC_CH_LEG] = values[i]; frame(0);
        NEAR(g_rc.stride_cmd, strides[i]); NEAR(g_legs.stride, strides[i]);
        CHECK(g_legs.stand_z == 0.31f);
    }
    prev = 0;
    for (unsigned v = 0; v <= 2047; ++v) {
        channels[APP_RC_CH_LEG] = (uint16_t)v; frame(0);
        CHECK(g_rc.stride_cmd >= prev && g_rc.stride_cmd <= APP_RC_STRIDE_MAX);
        NEAR(g_legs.stride, g_rc.stride_cmd); CHECK(g_legs.stand_z == 0.31f);
        prev = g_rc.stride_cmd;
    }
    /* 默认阈值 -0.9 对应 420.1：420 在零区，421 在零区外。 */
    const int boundary = (int)floorf(1024.0f + APP_RC_STRIDE_ZERO_NORM * 671.0f);
    for (int v = boundary - 3; v <= boundary + 3; ++v) {
        channels[APP_RC_CH_LEG] = (uint16_t)v; frame(0);
        if (v <= boundary) { NEAR(g_rc.stride_cmd, 0); }
        else {
            CHECK(g_rc.stride_cmd > 0 && g_rc.stride_cmd < 0.06f * APP_RC_STRIDE_MAX);
            NEAR(g_rc.stride_cmd, ((float)v - 353.0f) / 1342.0f * APP_RC_STRIDE_MAX);
        }
        NEAR(g_legs.stride, g_rc.stride_cmd);
    }
    for (unsigned mode = LEGS_PASSIVE; mode <= LEGS_HOLD; ++mode) {
        g_legs.mode = (uint8_t)mode; g_legs.stand_z = 0.31f; g_legs.stride = 0.012f;
        frame(0); NEAR(g_legs.stand_z, 0.31f); NEAR(g_legs.stride, 0.012f);
    }
}
static void check_stride_blocked(void) {
    for (unsigned i = 0; i < 5; ++i) {
        frame(0); NEAR(g_rc.stride_cmd, 0); NEAR(g_legs.stride, 0);
    }
}
static void arm_stride(void) {
    channels[APP_RC_CH_LEG] = 353; frame(0);
    NEAR(g_rc.stride_cmd, 0); NEAR(g_legs.stride, 0);
    channels[APP_RC_CH_LEG] = 1024; frame(0);
    NEAR(g_rc.stride_cmd, 0.5f * APP_RC_STRIDE_MAX);
    NEAR(g_legs.stride, 0.5f * APP_RC_STRIDE_MAX);
}
/* SB 发布请求后由测试桩模拟腿任务接受模式；中位不能代替拉到底武装。 */
static void test_stride_rearm(void) {
    const uint16_t entry[] = {1024, 1695};
    for (unsigned i = 0; i < 2; ++i) {
        setup(); channels[APP_RC_CH_LEG] = entry[i];
        channels[APP_RC_CH_MODE] = 1695; frames(APP_RC_SWITCH_STABLE);
        CHECK(g_legs.cmd == LEGS_TROT);
        g_legs.mode = LEGS_TROT; check_stride_blocked(); arm_stride();
        channels[APP_RC_CH_MODE] = 1024; frames(APP_RC_SWITCH_STABLE);
        CHECK(g_legs.cmd == LEGS_STAND); g_legs.mode = LEGS_STAND; frame(0);
        channels[APP_RC_CH_LEG] = 1695;
        channels[APP_RC_CH_MODE] = 1695; frames(APP_RC_SWITCH_STABLE);
        CHECK(g_legs.cmd == LEGS_TROT); NEAR(g_legs.stride, 0);
        g_legs.mode = LEGS_TROT; check_stride_blocked(); arm_stride();
        channels[APP_RC_CH_LEG] = 1695; frame(0);
        NEAR(g_legs.stride, APP_RC_STRIDE_MAX);
        g_rc.enable = 0; tick(); g_rc.enable = 1;
        frame(0); NEAR(g_legs.stride, 0); NEAR(g_rc.stride_cmd, 0);
        check_stride_blocked(); arm_stride();
    }
    for (unsigned failsafe = 0; failsafe < 2; ++failsafe) {
        setup(); g_legs.mode = LEGS_TROT; g_legs.cmd = LEGS_TROT; arm_stride();
        channels[APP_RC_CH_LEG] = 1695; frame(0);
        NEAR(g_legs.stride, APP_RC_STRIDE_MAX);
        if (failsafe) frame(8);
        else { now += APP_RC_TIMEOUT_MS + 1; tick(); }
        CHECK(!g_rc.online && g_rc.lost_count == 1 && g_legs.cmd == LEGS_STAND);
        NEAR(g_legs.stride, 0); NEAR(g_rc.stride_cmd, 0);
        /* 腿尚未处理 STAND 请求就重连，仍须重新武装。 */
        frame(0); CHECK(g_rc.online); NEAR(g_legs.stride, 0);
        check_stride_blocked(); arm_stride();
    }
}
static void test_loss_sync_kill(void) {
    setup(); frame(8); /* 首个同步帧之后立即 failsafe，也要处理失联。 */
    CHECK(g_rc.lost_count == 1 && g_chassis.mode_req == LOSS_MODE);
    setup(); channels[APP_RC_CH_WHEEL] = 1695;
    channels[APP_RC_CH_FWD] = 1695; frames(APP_RC_SWITCH_STABLE);
    g_legs.mode = LEGS_TROT; g_legs.cmd = LEGS_TROT; g_legs.stride = 0.05f;
    now += APP_RC_TIMEOUT_MS + 1; tick();
    CHECK(!g_rc.online && g_rc.lost_count == 1 && g_chassis.mode_req == LOSS_MODE);
    NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0); NEAR(g_legs.stride, 0);
    NEAR(g_rc.stride_cmd, 0); CHECK(g_legs.cmd == LEGS_STAND && !g_motorSHS_kill);
    g_chassis.mode_req = CHASSIS_OFF; tick(); CHECK(g_chassis.mode_req == CHASSIS_OFF);
    frames(APP_RC_SWITCH_STABLE+1); /* 重连时 SC 高档仅同步，不重发 DRIVE。 */
    CHECK(g_chassis.mode_req == CHASSIS_OFF && g_rc.lost_count == 1); NEAR(g_chassis.fwd, 0);
    channels[APP_RC_CH_WHEEL] = 1024; frames(APP_RC_SWITCH_STABLE);
    channels[APP_RC_CH_WHEEL] = 1695; frames(APP_RC_SWITCH_STABLE);
    CHECK(g_chassis.mode_req == CHASSIS_DRIVE);
    frame(8); CHECK(!g_rc.online && g_chassis.mode_req == LOSS_MODE);
    CHECK(g_rc.lost_count == 2); frames(2);
    channels[APP_RC_CH_ESTOP] = 1695; frame(0); CHECK(g_motorSHS_kill && kills > 0);
    channels[APP_RC_CH_ESTOP] = 353; frame(0); CHECK(!g_motorSHS_kill && releases == 1);
    g_motorSHS_kill = 1; channels[APP_RC_CH_ESTOP] = 1695; frame(0);
    channels[APP_RC_CH_ESTOP] = 353; frame(0); CHECK(g_motorSHS_kill && releases == 1);
    g_motorSHS_kill = 0;
    g_rc.enable = 0; tick();
    g_chassis.enable = 0; g_chassis.fwd = 0.7f; g_chassis.mode_req = CHASSIS_OFF;
    channels[APP_RC_CH_WHEEL] = 353; frames(APP_RC_SWITCH_STABLE);
    CHECK(!g_chassis.enable && g_chassis.mode_req == CHASSIS_OFF); NEAR(g_chassis.fwd, 0.7f);
    g_rc.enable = 1; frame(0); CHECK(g_chassis.enable && g_chassis.mode_req == CHASSIS_OFF);
    NEAR(g_chassis.fwd, 0);
    CHECK(g_chassis.mode == 77); NEAR(g_chassis.vmax, 6.25f);
    /* SA 原有零位校准：PASSIVE、无急停、保持一秒。 */
    g_legs.mode = LEGS_PASSIVE; channels[APP_RC_CH_ZERO] = 1695;
    frames(APP_RC_ZERO_HOLD_MS/10+2); CHECK(g_legs.zero_req && g_rc.zero_count == 1);
    /* 从未上线不改台架命令，仅在遥控使能时交出轮控所有权。 */
    app_rc_init(); seq = 0; memset(raw, 0, sizeof(raw)); g_rc.enable = 1;
    g_chassis.mode_req = CHASSIS_DRIVE; g_legs.stride = 0.02f;
    tick(); CHECK(g_chassis.mode_req == CHASSIS_DRIVE); NEAR(g_legs.stride, 0.02f);
}
/* (a)(b)(e)：实际发布 DRIVE 后释放、手动接管、重新同步与再次释放。 */
static void test_enable_release(void) {
    setup();
    channels[APP_RC_CH_WHEEL] = 1695;
    channels[APP_RC_CH_FWD] = 1695; channels[APP_RC_CH_YAW] = 353;
    frames(APP_RC_SWITCH_STABLE);
    CHECK(g_rc.online && g_chassis.enable == 1 && g_chassis.mode_req == CHASSIS_DRIVE);
    NEAR(g_chassis.fwd, 1); NEAR(g_chassis.yaw, -1);
    g_legs.stride = 0.037f; g_legs.cmd = LEGS_TROT;
    g_rc.enable = 0; tick();
    CHECK(g_chassis.enable == 0 && g_chassis.mode_req == CHASSIS_HOLD);
    NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
    NEAR(g_legs.stride, 0.037f); CHECK(g_legs.cmd == LEGS_TROT);
    g_chassis.enable = 1; g_chassis.mode_req = CHASSIS_DRIVE;
    g_chassis.fwd = 0.3f; g_chassis.yaw = 0.2f;
    for (unsigned i = 0; i < 12; ++i) {
        channels[APP_RC_CH_WHEEL] = (i % 2) ? 1695 : 353;
        channels[APP_RC_CH_FWD] = (i % 2) ? 353 : 1695;
        frame(0);
        CHECK(g_chassis.enable == 1 && g_chassis.mode_req == CHASSIS_DRIVE);
        NEAR(g_chassis.fwd, 0.3f); NEAR(g_chassis.yaw, 0.2f);
    }
    /* 恢复释放后的 HOLD 现场，SC 保持高档重新使能不能发布 DRIVE。 */
    g_chassis.enable = 0; g_chassis.mode_req = CHASSIS_HOLD;
    g_rc.enable = 1; frame(0);
    CHECK(g_chassis.enable == 1 && g_chassis.mode_req == CHASSIS_HOLD);
    for (unsigned i = 0; i <= APP_RC_SWITCH_STABLE; ++i) {
        frame(0); CHECK(g_chassis.mode_req == CHASSIS_HOLD);
        NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
    }
    channels[APP_RC_CH_WHEEL] = 1024; frames(APP_RC_SWITCH_STABLE);
    channels[APP_RC_CH_WHEEL] = 1695; frames(APP_RC_SWITCH_STABLE);
    CHECK(g_chassis.mode_req == CHASSIS_DRIVE);
    g_rc.enable = 0; tick();
    CHECK(g_chassis.enable == 0 && g_chassis.mode_req == CHASSIS_HOLD);
    NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
}

/* 每个监视拍逐字段检查，不使用浮点容差以免掩盖哨兵变化。 */
static void check_monitor(uint8_t kill) {
    CHECK(g_rc.enable == 0);
    CHECK(clears == 0);
    for (unsigned i = 0; i < APP_MOTORQZB_COUNT; ++i) CHECK(g_motorQZB[i].clear_error == i + 2);
    CHECK(g_legs.cmd == LEGS_HOLD); CHECK(g_legs.stand_z == 0.31f);
    CHECK(g_legs.stride == 0.037f); CHECK(g_legs.zero_req == 7);
    CHECK(g_chassis.enable == 1); CHECK(g_chassis.mode_req == CHASSIS_DRIVE);
    CHECK(g_chassis.fwd == 0.3f); CHECK(g_chassis.yaw == 0.2f);
    CHECK(g_motorSHS_kill == kill); CHECK(kills == 0 && releases == 0);
    CHECK(g_rc.lost_count == 0 && g_rc.zero_count == 0 && g_rc.zero_reject == 0);
}
static void monitor_frame(uint8_t flags, uint8_t kill) {
    const uint32_t before = g_rc.frames, lost = g_rc.frame_lost;
    frame(flags); check_monitor(kill);
    CHECK(g_rc.frames == before + 1); CHECK(g_rc.age_ms == 0);
    CHECK(g_rc.online == ((flags & 8u) == 0));
    CHECK(g_rc.frame_lost == lost + ((flags & 4u) != 0));
    for (unsigned i = 0; i < 16; ++i) CHECK(g_rc.ch[i] == channels[i]);
    CHECK(g_rc.sw_legs == (channels[APP_RC_CH_MODE] == 353 ? 0 :
                              channels[APP_RC_CH_MODE] == 1024 ? 1 : 2));
    CHECK(g_rc.sw_wheel == (channels[APP_RC_CH_WHEEL] == 353 ? 0 :
                               channels[APP_RC_CH_WHEEL] == 1024 ? 1 : 2));
    CHECK(g_rc.sw_zero == (channels[APP_RC_CH_ZERO] == 1695));
    CHECK(g_rc.estop == (channels[APP_RC_CH_ESTOP] == 1695));
}
/* (c)(d)：从未接管；覆盖急停原值 0/1 和腿 PASSIVE/STAND/TROT。 */
static void test_monitor_only(void) {
    const uint16_t switches[] = {353, 1024, 1695};
    const uint16_t axes[] = {0, 1024, 2047};
    for (uint8_t kill = 0; kill <= 1; ++kill) {
        reset(); CHECK(g_rc.enable == 0 && g_rc.init_err == 0);
        for (unsigned i = 0; i < APP_MOTORQZB_COUNT; ++i) g_motorQZB[i].clear_error = (uint8_t)(i + 2);
        g_legs.cmd = LEGS_HOLD; g_legs.stand_z = 0.31f;
        g_legs.stride = 0.037f; g_legs.zero_req = 7;
        g_chassis.enable = 1; g_chassis.mode_req = CHASSIS_DRIVE;
        g_chassis.fwd = 0.3f; g_chassis.yaw = 0.2f; g_motorSHS_kill = kill;
        tick(); check_monitor(kill); CHECK(!g_rc.online && g_rc.frames == 0);
        /* 未经历 tick 的 1→0 不曾接管，不能释放手动底盘。 */
        g_rc.enable = 1; g_rc.enable = 0; tick(); check_monitor(kill);
        for (unsigned sb = 0; sb < 3; ++sb) {
            g_legs.mode = sb == 0 ? LEGS_PASSIVE : sb == 1 ? LEGS_STAND : LEGS_TROT;
            for (unsigned sc = 0; sc < 3; ++sc) {
                for (unsigned axis = 0; axis < 3; ++axis) {
                    for (unsigned i = 0; i < 16; ++i) channels[i] = axes[axis];
                    channels[APP_RC_CH_MODE] = switches[sb];
                    channels[APP_RC_CH_WHEEL] = switches[sc];
                    channels[APP_RC_CH_ZERO] = axis == 1 ? 1695 : 353;
                    channels[APP_RC_CH_ESTOP] = axis == 1 ? 1695 : 353;
                    for (unsigned i = 0; i <= APP_RC_SWITCH_STABLE; ++i)
                        monitor_frame(0, kill);
                }
            }
        }
        g_legs.mode = LEGS_PASSIVE; channels[APP_RC_CH_MODE] = 353;
        channels[APP_RC_CH_ESTOP] = 353;
        for (unsigned sa = 0; sa < 2; ++sa) {
            channels[APP_RC_CH_ZERO] = sa ? 353 : 1695;
            for (unsigned i = 0; i <= APP_RC_ZERO_HOLD_MS / 10 + 1; ++i)
                monitor_frame(0, kill);
        }
        monitor_frame(4, kill); monitor_frame(8, kill); monitor_frame(0, kill);
        const uint32_t before = g_rc.frames;
        for (unsigned i = 0; i <= APP_RC_TIMEOUT_MS / 10 + 1; ++i) {
            tick(); check_monitor(kill);
            CHECK(g_rc.frames == before); CHECK(g_rc.age_ms == (i + 1) * 10);
            CHECK(g_rc.online == (g_rc.age_ms <= APP_RC_TIMEOUT_MS));
        }
        CHECK(!g_rc.online); CHECK(g_rc.frame_lost == 1);
        for (unsigned i = 0; i < 300; ++i) { tick(); check_monitor(kill); }
        /* 先失联清除扫描通道时的部分手势，再完整检测；每拍检查全部哨兵。 */
        g_rc.reset_count = 0;
        const uint16_t gesture[] = {1024, 361, 1703, 361, 1703};
        for (unsigned i = 0; i < 5; ++i) {
            channels[APP_RC_CH_RESET] = gesture[i]; monitor_frame(0, kill);
        }
        CHECK(g_rc.reset_count == 1 && g_rc.good_age_ms == 0);
        for (unsigned i = 1; i <= APP_RC_LOST_MS / 10 + 2; ++i) {
            frame(4); check_monitor(kill);
            CHECK(g_rc.good_age_ms == i * 10 && g_rc.age_ms == 0);
            CHECK(g_rc.online == (i * 10 <= APP_RC_LOST_MS));
        }
    }
}
/* (f)：超时和 failsafe 均先处理失联，关闭仍释放且不重复统计。 */
static void test_release_after_loss(void) {
    for (unsigned failsafe = 0; failsafe < 2; ++failsafe) {
        setup(); channels[APP_RC_CH_WHEEL] = 1695;
        channels[APP_RC_CH_FWD] = 1695; frames(APP_RC_SWITCH_STABLE);
        CHECK(g_chassis.enable == 1 && g_chassis.mode_req == CHASSIS_DRIVE);
        if (failsafe) frame(8);
        else { now += APP_RC_TIMEOUT_MS + 1; tick(); }
        CHECK(!g_rc.online && g_rc.lost_count == 1);
        CHECK(g_chassis.enable == 1 && g_chassis.mode_req == LOSS_MODE);
        g_rc.enable = 0; tick();
        CHECK(g_chassis.enable == 0 && g_chassis.mode_req == CHASSIS_HOLD);
        NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
        tick(); CHECK(g_rc.lost_count == 1);
    }
}

/* 接收机持续发送 lost 旧帧：age 始终零，好帧计时单独失联。 */
static void test_good_frame_loss(void) {
    reset(); CHECK(g_rc.good_age_ms == UINT32_MAX);
    frame(4); CHECK(!g_rc.online && g_rc.good_age_ms == UINT32_MAX);
    frame(8); CHECK(!g_rc.online && g_rc.good_age_ms == UINT32_MAX);
    setup();
    for (unsigned i = 1; i <= 9; ++i) {
        frame(4); CHECK(g_rc.online && g_rc.lost_count == 0);
        CHECK(g_rc.good_age_ms == i * 10 && g_rc.age_ms == 0);
    }
    frame(0); CHECK(g_rc.online && g_rc.good_age_ms == 0 && g_rc.lost_count == 0);
    for (unsigned i = 0; i < 20; ++i) {
        frame(4); CHECK(g_rc.online && g_rc.good_age_ms == 10);
        frame(0); CHECK(g_rc.online && g_rc.good_age_ms == 0 && g_rc.lost_count == 0);
    }
    channels[APP_RC_CH_MODE] = channels[APP_RC_CH_WHEEL] = 1695;
    channels[APP_RC_CH_FWD] = 1695; channels[APP_RC_CH_YAW] = 353;
    frames(APP_RC_SWITCH_STABLE);
    g_legs.mode = g_legs.cmd = LEGS_TROT; g_legs.stride = 0.04f;
    for (unsigned i = 1; i <= APP_RC_LOST_MS / 10; ++i) {
        frame(4); CHECK(g_rc.online && g_rc.lost_count == 0 && g_rc.age_ms == 0);
    }
    frame(4); CHECK(!g_rc.online && g_rc.lost_count == 1 && g_rc.age_ms == 0);
    CHECK(g_rc.good_age_ms > APP_RC_LOST_MS && g_rc.good_age_ms <= APP_RC_LOST_MS + 10);
    CHECK(g_legs.cmd == LEGS_STAND && g_chassis.mode_req == LOSS_MODE);
    NEAR(g_legs.stride, 0); NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
    g_legs.cmd = LEGS_HOLD; g_chassis.mode_req = CHASSIS_OFF;
    for (unsigned i = 0; i < 10; ++i) {
        frame(4); CHECK(!g_rc.online && g_rc.lost_count == 1);
        CHECK(g_legs.cmd == LEGS_HOLD && g_chassis.mode_req == CHASSIS_OFF);
    }
    frames(APP_RC_SWITCH_STABLE + 1);
    CHECK(g_rc.online && g_rc.good_age_ms == 0 && g_rc.lost_count == 1);
    CHECK(g_legs.cmd == LEGS_HOLD && g_chassis.mode_req == CHASSIS_OFF);
    frame(8); CHECK(!g_rc.online && g_rc.lost_count == 2);
    /* 好帧时间跨 uint32 回绕。 */
    setup(); now = UINT32_MAX - 15; frame(0);
    frame(4); CHECK(g_rc.good_age_ms == 10 && g_rc.online);
    frame(4); CHECK(g_rc.good_age_ms == 20 && g_rc.online);
    frame(0); CHECK(g_rc.good_age_ms == 0);
}
static void knob(uint16_t value) { channels[APP_RC_CH_RESET] = value; frame(0); }
static void gesture(void) { knob(361); knob(1703); knob(361); knob(1703); }
static void test_reset_action(void) {
    setup();
    channels[APP_RC_CH_MODE] = channels[APP_RC_CH_WHEEL] = 1695;
    channels[APP_RC_CH_FWD] = channels[APP_RC_CH_LEG] = 1695;
    channels[APP_RC_CH_YAW] = 353; frames(APP_RC_SWITCH_STABLE);
    g_legs.mode = LEGS_TROT; g_legs.stride = 0.05f;
    g_legs.zeroed = 1; g_legs.fault = 7; g_legs.zero_req = 3;
    knob(1032); gesture();
    CHECK(g_rc.reset_count == 1 && clears == 1);
    CHECK(g_legs.cmd == LEGS_PASSIVE && g_chassis.mode_req == CHASSIS_OFF);
    NEAR(g_legs.stride, 0); NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
    CHECK(g_legs.zeroed == 1 && g_legs.fault == 7 && g_legs.zero_req == 3);
    CHECK(!g_motorSHS_kill && !releases && g_rc.enable == 1 && g_chassis.enable == 1);
    for (unsigned i = 0; i < APP_MOTORQZB_COUNT; ++i) CHECK(g_motorQZB[i].clear_error == 1);
    frames(APP_RC_RETRY_MS / 10 + APP_RC_SWITCH_STABLE + 1);
    CHECK(g_legs.cmd == LEGS_PASSIVE && g_chassis.mode_req == CHASSIS_OFF && clears == 1);
    NEAR(g_legs.stride, 0); NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
    channels[APP_RC_CH_MODE] = channels[APP_RC_CH_WHEEL] = 1024;
    frames(APP_RC_SWITCH_STABLE);
    CHECK(g_legs.cmd == LEGS_STAND && g_chassis.mode_req == CHASSIS_HOLD);
    channels[APP_RC_CH_MODE] = channels[APP_RC_CH_WHEEL] = 1695;
    frames(APP_RC_SWITCH_STABLE);
    CHECK(g_legs.cmd == LEGS_TROT && g_chassis.mode_req == CHASSIS_DRIVE);
    /* 复位后关闭沿仍然只释放一次。 */
    gesture(); CHECK(clears == 2);
    g_rc.enable = 0; tick();
    CHECK(!g_chassis.enable && g_chassis.mode_req == CHASSIS_HOLD);
    g_chassis.fwd = 0.3f; gesture();
    CHECK(g_rc.reset_count == 3 && clears == 2 && g_chassis.fwd == 0.3f);
}
static void test_reset_sequence(void) {
    setup(); knob(1703); knob(361); knob(1703);
    CHECK(g_rc.reset_count == 0); /* 中/右起步缺少第一左，只有一次到右。 */
    knob(361); CHECK(g_rc.reset_count == 0);
    knob(1703); CHECK(g_rc.reset_count == 1);
    for (unsigned i = 0; i < 5; ++i) { knob(401); knob(1703); }
    CHECK(g_rc.reset_count == 1); /* 未再次到最左。 */
    knob(400); knob(1660); knob(400); knob(1660);
    CHECK(g_rc.reset_count == 2);
    setup(); knob(401); knob(1661); knob(399); knob(1661);
    CHECK(g_rc.reset_count == 0);
    setup(); knob(399); knob(1659); knob(399); knob(1661);
    CHECK(g_rc.reset_count == 0);
    setup(); knob(400); knob(1660); knob(401); knob(1660);
    CHECK(g_rc.reset_count == 0);
    setup(); knob(400); knob(1660); knob(400); knob(1659);
    CHECK(g_rc.reset_count == 0); knob(1660); CHECK(g_rc.reset_count == 1);
    setup(); knob(361); knob(1032); frames(400); knob(1703); knob(361); knob(1703);
    CHECK(g_rc.reset_count == 1); /* S1 中间游走不计入窗口。 */
    /* 窗口内/恰好上限/超时，保持好帧避免误测成失联。 */
    for (unsigned extra = 0; extra < 2; ++extra) {
        setup(); knob(361); knob(1703); knob(361);
        frames(APP_RC_RESET_WINDOW_MS / 10 - 2 + extra); knob(1703);
        CHECK(g_rc.reset_count == (extra ? 0u : 1u));
        gesture(); CHECK(g_rc.reset_count == (extra ? 1u : 2u));
    }
    /* S2 超时落在最左时，以该左端重新开始 S1。 */
    setup(); knob(361); knob(1703);
    frames(APP_RC_RESET_WINDOW_MS / 10); knob(361);
    knob(1703); knob(361); knob(1703); CHECK(g_rc.reset_count == 1);
    /* 同一帧重复 tick 不能推进，回绕也不误判超时。 */
    setup(); now = UINT32_MAX - 35; knob(361); knob(1703);
    tick(); knob(361); knob(1703); CHECK(g_rc.reset_count == 1);
}
static void test_reset_interruption(void) {
    for (unsigned stage = 1; stage <= 3; ++stage) {
        for (unsigned kind = 0; kind < 3; ++kind) {
            setup(); knob(361);
            if (stage >= 2) knob(1703);
            if (stage >= 3) knob(361);
            if (kind == 0) { now += APP_RC_TIMEOUT_MS + 1; tick(); }
            else frame(kind == 1 ? 8 : 4);
            knob(1703); knob(361); knob(1703);
            unsigned reconnect_clears = APP_RC_LOSS_RELEASE_MS == 0u && kind != 2 ? 1u : 0u;
            CHECK(g_rc.reset_count == 0 && clears == reconnect_clears);
            /* 清除上面反例留下的部分手势后重新开始。 */
            frame(4); gesture(); CHECK(g_rc.reset_count == 1 && clears == reconnect_clears + 1);
        }
    }
}
static void test_reset_estop(void) {
    /* 外部急停不会被手势或后续松开 SD 释放。 */
    setup(); g_motorSHS_kill = 1; gesture();
    CHECK(g_motorSHS_kill == 1 && releases == 0 && g_rc.reset_count == 1);
    frame(0); CHECK(g_motorSHS_kill == 1 && releases == 0);
    /* 遥控拥有急停：SB 高档时松开 SD，手势仍保留锁存与所有权。 */
    setup(); channels[APP_RC_CH_MODE] = 1695; frames(APP_RC_SWITCH_STABLE);
    channels[APP_RC_CH_ESTOP] = 1695; frame(0);
    channels[APP_RC_CH_ESTOP] = 353; gesture();
    CHECK(g_motorSHS_kill == 1 && releases == 0 && g_rc.reset_count == 1);
    channels[APP_RC_CH_MODE] = 353; frame(0);
    CHECK(g_motorSHS_kill == 0 && releases == 1); /* 原有规则仍可释放，所有权未清。 */
}


/* 失联计时只从真正执行安全动作的一拍开始；两种接收机失联形式均覆盖。 */
static uint32_t start_loss(unsigned lost_frames, unsigned wrap) {
    setup();
    if (wrap) { now = UINT32_MAX - 160u; frame(0); }
    channels[APP_RC_CH_WHEEL] = channels[APP_RC_CH_FWD] = 1695;
    channels[APP_RC_CH_YAW] = 353; frames(APP_RC_SWITCH_STABLE);
    CHECK(g_chassis.mode_req == CHASSIS_DRIVE && g_chassis.fwd != 0);
    g_legs.mode = g_legs.cmd = LEGS_TROT; g_legs.stride = 0.04f;
    while (g_rc.online) { if (lost_frames) frame(4); else tick(); }
    CHECK(g_rc.lost_count == 1 && g_chassis.mode_req == LOSS_MODE);
    NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
    CHECK(g_legs.cmd == LEGS_STAND && g_legs.stride == 0);
    return now;
}
static void test_loss_release(void) {
    for (unsigned kind = 0; kind < 2; ++kind) {
        for (unsigned wrap = 0; wrap < 2; ++wrap) {
            uint32_t loss = start_loss(kind, wrap);
#if APP_RC_LOSS_RELEASE_MS == 0xFFFFFFFFu
            const uint32_t elapsed[] = {2000u, 60000u, 0xFFFFFFFEu, 0xFFFFFFFFu};
            for (unsigned i = 0; i < 4; ++i) {
                now = loss + elapsed[i]; app_rc_tick();
                CHECK(g_chassis.mode_req == CHASSIS_HOLD);
            }
#else
#if APP_RC_LOSS_RELEASE_MS != 0u
            for (uint32_t elapsed = 10; elapsed < APP_RC_LOSS_RELEASE_MS; elapsed += 10) {
                now = loss + elapsed; app_rc_tick();
                CHECK(g_chassis.mode_req == CHASSIS_HOLD);
            }
            now = loss + APP_RC_LOSS_RELEASE_MS - 1u; app_rc_tick();
            CHECK(g_chassis.mode_req == CHASSIS_HOLD);
#endif
            now = loss + APP_RC_LOSS_RELEASE_MS; app_rc_tick();
            CHECK(g_chassis.mode_req == CHASSIS_OFF && g_chassis.enable == 1);
            frames(APP_RC_SWITCH_STABLE + 2);
            CHECK(g_chassis.mode_req == CHASSIS_OFF);
            channels[APP_RC_CH_WHEEL] = 1024; frames(APP_RC_SWITCH_STABLE);
            CHECK(g_chassis.mode_req == CHASSIS_HOLD);
            loss = start_loss(kind, wrap);
            now = loss + APP_RC_LOSS_RELEASE_MS; app_rc_tick();
            g_chassis.mode_req = CHASSIS_DRIVE;
            for (unsigned i = 0; i < 8; ++i) { tick(); CHECK(g_chassis.mode_req == CHASSIS_DRIVE); }
#endif
        }
    }
    start_loss(1, 0); frame(0); /* 放开前恢复（0 变体已当拍放开）。 */
    CHECK(g_chassis.mode_req == LOSS_MODE);
    for (unsigned i = 0; i < 300; ++i) { frame(0); CHECK(g_chassis.mode_req == LOSS_MODE); }
    gesture(); CHECK(clears == 1u + (APP_RC_LOSS_RELEASE_MS == 0u) && g_chassis.mode_req == CHASSIS_OFF);
    /* 恢复后复位并保持好帧跨过旧截止时间，不能残留释放请求。 */
    g_chassis.mode_req = CHASSIS_DRIVE;
    for (unsigned i = 0; i < 300; ++i) { frame(0); CHECK(g_chassis.mode_req == CHASSIS_DRIVE); }
    start_loss(0, 0); g_rc.enable = 0; tick();
    CHECK(g_chassis.mode_req == CHASSIS_HOLD && !g_chassis.enable);
    g_chassis.mode_req = CHASSIS_DRIVE;
    for (unsigned i = 0; i < 300; ++i) { tick(); CHECK(g_chassis.mode_req == CHASSIS_DRIVE); }
    g_rc.enable = 1; tick(); /* 已经上线过，但再次使能时离线也不挂起。 */
    for (unsigned i = 0; i < 300; ++i) { tick(); CHECK(g_chassis.mode_req == CHASSIS_DRIVE); }
    reset(); g_rc.enable = 1; g_chassis.mode_req = CHASSIS_DRIVE;
    for (unsigned i = 0; i < 300; ++i) { tick(); CHECK(g_chassis.mode_req == CHASSIS_DRIVE); }
}

static void await_loss_release(void) {
#if APP_RC_LOSS_RELEASE_MS == 0xFFFFFFFFu
    now += 60000u;
#else
    now += APP_RC_LOSS_RELEASE_MS;
#endif
    app_rc_tick();
}
static void test_reconnect_clear(void) {
    const unsigned released = APP_RC_LOSS_RELEASE_MS != 0xFFFFFFFFu;
    const unsigned immediate = APP_RC_LOSS_RELEASE_MS == 0u;
    /* (a)(h)：放开后只清一次；永不放开的变体不清，开关保持只同步。 */
    start_loss(0, 0); await_loss_release();
    CHECK(clears == 0);
    CHECK(g_chassis.mode_req == (released ? CHASSIS_OFF : CHASSIS_HOLD));
    g_legs.cmd = LEGS_HOLD;
    channels[APP_RC_CH_MODE] = 1695; channels[APP_RC_CH_WHEEL] = 353;
    frame(0);
    CHECK(clears == released && g_legs.cmd == LEGS_HOLD);
    CHECK(g_chassis.mode_req == (released ? CHASSIS_OFF : CHASSIS_HOLD));
    NEAR(g_chassis.fwd, 0); NEAR(g_chassis.yaw, 0);
    frames(APP_RC_SWITCH_STABLE + 1);
    CHECK(clears == released && g_legs.cmd == LEGS_HOLD);
    CHECK(g_chassis.mode_req == (released ? CHASSIS_OFF : CHASSIS_HOLD));
    channels[APP_RC_CH_WHEEL] = 1024; frames(APP_RC_SWITCH_STABLE);
    CHECK(g_chassis.mode_req == CHASSIS_HOLD && clears == released);
    /* (f)：第一次重连已消费标志，第二次短失联不额外清错（立即放开除外）。 */
    frame(8); frame(0);
    CHECK(clears == released + immediate);
    CHECK(g_chassis.mode_req == LOSS_MODE);
    /* (g)：复位手势自身清错一次，后续短失联不继承旧标志。 */
    gesture(); CHECK(clears == released + immediate + 1);
    frame(8); frame(0);
    CHECK(clears == released + 2 * immediate + 1);
    /* (b)：直接验证第一次短失联；0 变体失联当拍已放开。 */
    start_loss(1, 0); frame(0);
    CHECK(clears == immediate && g_chassis.mode_req == LOSS_MODE);
    /* (c)：离线使能、首次上线、在线使能沿均不视为放开后重连。 */
    reset(); g_rc.enable = 1; tick();
    now += 3000; tick(); frame(0); CHECK(clears == 0);
    reset(); frame(0); g_rc.enable = 1; frame(0); CHECK(clears == 0);
    reset(); g_rc.enable = 1; frame(0); CHECK(clears == 0);
    /* (e)：放开后先关闭再使能，覆盖离线上升沿和上线同拍上升沿。 */
    for (unsigned fresh_rise = 0; fresh_rise < 2; ++fresh_rise) {
        start_loss(0, 0); await_loss_release();
        g_rc.enable = 0; tick(); CHECK(clears == 0);
        g_rc.enable = 1;
        if (!fresh_rise) tick();
        frame(0); CHECK(clears == 0 && g_chassis.mode_req == CHASSIS_HOLD);
    }
    /* (d)：完整监视周期，逐字段保留原有台架哨兵。 */
    reset();
    for (unsigned i = 0; i < APP_MOTORQZB_COUNT; ++i) g_motorQZB[i].clear_error = (uint8_t)(i + 2);
    g_legs.cmd = LEGS_HOLD; g_legs.stand_z = 0.31f;
    g_legs.stride = 0.037f; g_legs.zero_req = 7;
    g_chassis.enable = 1; g_chassis.mode_req = CHASSIS_DRIVE;
    g_chassis.fwd = 0.3f; g_chassis.yaw = 0.2f;
    frame(0); check_monitor(0);
    frame(8); check_monitor(0);
    await_loss_release(); check_monitor(0);
    frame(0); check_monitor(0);
}

/* 每 14 ms 到帧，在下一个 10 ms tick 消费；无新帧的 tick 仍真实运行。 */
static uint32_t diag_next;
static void diag_frame(uint8_t flags) {
    while ((uint32_t)(diag_next - now) > 10u) tick();
    frame(flags); diag_next += 14u;
}
static void diag_begin(unsigned source) {
    static const uint16_t values[] = {353, 1024, 1695};
    reset(); g_rc.enable = 1;
    channels[APP_RC_CH_WHEEL] = values[source]; frame(0);
    g_chassis.mode_req = 77; diag_next = now + 14u;
}
static void test_sc_flip_diagnostic(void) {
    static const uint16_t values[] = {353, 1024, 1695};
    static const uint8_t modes[] = {CHASSIS_OFF, CHASSIS_HOLD, CHASSIS_DRIVE};
    for (unsigned src = 0; src < 3; ++src) for (unsigned dst = 0; dst < 3; ++dst) {
        if (src == dst) continue;
        for (unsigned via = 0; via <= 2; ++via) for (unsigned n = 1; n <= 8; ++n) {
            diag_begin(src);
            /* 相邻档没有物理中间档；额外覆盖第三档短暂绕行。 */
            channels[APP_RC_CH_WHEEL] = values[3u - src - dst];
            for (unsigned i = 0; i < via; ++i) diag_frame(0);
            channels[APP_RC_CH_WHEEL] = values[dst];
            for (unsigned i = 1; i <= n; ++i) {
                diag_frame(0);
                uint8_t expected = i >= APP_RC_SWITCH_STABLE ? modes[dst] : 77;
                if (g_chassis.mode_req != expected)
                    printf("SC invariant src=%u dst=%u via=%u N=%u frame=%u now=%lu mode=%u expected=%u\n",
                           src, dst, via, n, i, (unsigned long)now, g_chassis.mode_req, expected);
                CHECK(g_chassis.mode_req == expected);
            }
        }
    }
    diag_begin(0);
    const unsigned sequence[] = {2, 0, 2};
    for (unsigned k = 0; k < 3; ++k) {
        channels[APP_RC_CH_WHEEL] = values[sequence[k]];
        g_chassis.mode_req = 77;
        for (unsigned i = 1; i <= APP_RC_SWITCH_STABLE + 2; ++i) {
            diag_frame(0);
            CHECK(g_chassis.mode_req == (i >= APP_RC_SWITCH_STABLE ? modes[sequence[k]] : 77));
        }
    }
    /* 只报告观测：before=坏帧前拨档，during=突发中拨档，after=恢复同步后拨档。 */
    const unsigned bursts[] = {50, 90, 110, 200};
    const char *positions[] = {"before", "during", "after"};
    for (unsigned b = 0; b < 4; ++b) for (unsigned pos = 0; pos < 3; ++pos) {
        diag_begin(0); g_chassis.mode_req = CHASSIS_OFF;
        if (pos == 0) { channels[APP_RC_CH_WHEEL] = 1695; diag_frame(0); }
        uint32_t start = now;
        while ((uint32_t)(now - start) < bursts[b]) {
            if (pos == 1 && (uint32_t)(now - start) >= bursts[b] / 2)
                channels[APP_RC_CH_WHEEL] = 1695;
            if ((uint32_t)(diag_next - now) <= 10u) diag_frame(4); else tick();
        }
        diag_frame(0);
        if (pos == 2) channels[APP_RC_CH_WHEEL] = 1695;
        for (unsigned i = 0; i < 8; ++i) diag_frame(0);
        printf("SC burst=%ums flip=%s loss=%lu swallowed=%s final=%u (OFF=%u HOLD=%u DRIVE=%u)\n",
               bursts[b], positions[pos], (unsigned long)g_rc.lost_count,
               g_chassis.mode_req == CHASSIS_DRIVE ? "no" : "yes",
               g_chassis.mode_req, CHASSIS_OFF, CHASSIS_HOLD, CHASSIS_DRIVE);
    }
}

int main(void) {
    test_switch_and_axes(); test_leg_mapping(); test_stride_rearm(); test_loss_sync_kill();
    test_enable_release(); test_monitor_only(); test_release_after_loss();
    test_good_frame_loss(); test_reset_action(); test_reset_sequence();
    test_reset_interruption(); test_reset_estop();
    test_loss_release(); test_reconnect_clear(); test_sc_flip_diagnostic();
    printf("rc PASS=%u FAIL=%u\n", passed, failed);
    return failed != 0;
}
