/*
 * rc全称 Remote Control，即遥控。
 * 本文件属于 App 应用层，组合 bsp_sbus 接收与 sbus 算法实现遥控策略。
 * 依赖 app_ctrl 控制时基、app_dog 整机命令、app_wheel 轮命令、app_motor 急停和标准内存函数。
 * app_rc 与 app_dog 在同一 TIM6 上下文顺序执行，写 g_dog 无并发竞争。
 * 从未上线时不接管台架控制；上线/重连只同步开关，后续稳定拨动才下发模式。
 */
#include "app_rc.h"
#include "bsp_sbus.h"
#include "sbus.h"
#include "app_ctrl.h"
#include "app_dog.h"
#include "app_motor.h"
#include "app_wheel.h"
#include <string.h>

_Static_assert(APP_RC_CH_STRIDE < SBUS_CH_NUM && APP_RC_CH_MODE < SBUS_CH_NUM &&
               APP_RC_CH_ESTOP < SBUS_CH_NUM && APP_RC_CH_ZERO < SBUS_CH_NUM &&
               APP_RC_CH_WHEEL < SBUS_CH_NUM && APP_RC_CH_YAW < SBUS_CH_NUM &&
               APP_RC_CH_VMAX < SBUS_CH_NUM,
               "RC channel index must fit SBUS");
_Static_assert(APP_RC_SWITCH_STABLE > 0u && APP_RC_SWITCH_STABLE <= UINT32_MAX,
               "RC switch stability must be a positive frame count");

volatile rc_debug_t g_rc;
static struct {
    uint32_t seq, last_ms, stable_frames, last_retry_ms;
    uint8_t received, failsafe, online, ever_online, loss_handled, enabled;
    uint8_t synced_mode, candidate_mode, requested;
    uint8_t synced_wheel, candidate_wheel;
    uint32_t wheel_stable_frames;
    uint8_t synced_zero, zero_candidate, zero_timing;
    uint32_t zero_start_ms;
} s_rc;
static uint8_t s_estop_by_rc;

/* sw2：ET07 SA 两挡约为 353（低）/1695（高），按 1024 分界。 */
static uint8_t sw2(uint16_t raw) {
    return raw < 1024u ? 0u : 1u;
}

/* 记录器只读取非 volatile 影子变量，由本任务末尾统一发布。 */
static struct {
    uint8_t online, sw_mode, estop, sw_wheel;
    float stride_cmd;
} s_rc_log;
static const sim_var_desc_t s_rc_vars[] = {
    {"online", SIM_VAR_U8, 0u, &s_rc_log.online},
    {"sw_mode", SIM_VAR_U8, 0u, &s_rc_log.sw_mode},
    {"estop", SIM_VAR_U8, 0u, &s_rc_log.estop},
    {"stride_cmd", SIM_VAR_F32, 0u, &s_rc_log.stride_cmd},
    {"sw_wheel", SIM_VAR_U8, 0u, &s_rc_log.sw_wheel},
};
const sim_vars_t g_rc_vars = {"rc", s_rc_vars, sizeof(s_rc_vars) / sizeof(s_rc_vars[0])};

/* log_snapshot：复制接收统计与记录影子量，避免向记录器暴露 volatile 指针。 */
static void log_snapshot(void) {
    uint32_t bad, err;
    bsp_sbus_stats(&bad, &err);
    g_rc.bad_count = bad;
    g_rc.err_count = err;
    s_rc_log.online = g_rc.online;
    s_rc_log.sw_mode = g_rc.sw_mode;
    s_rc_log.estop = g_rc.estop;
    s_rc_log.stride_cmd = g_rc.stride_cmd;
    s_rc_log.sw_wheel = g_rc.sw_wheel;
}

/* app_rc_init：复位内部状态及调试接口，不修改整机命令或电机急停。 */
void app_rc_init(void) {
    memset((void *)&g_rc, 0, sizeof(g_rc));
    memset(&s_rc, 0, sizeof(s_rc));
    s_rc.requested = 0xffu;
    s_estop_by_rc = 0u;
    g_rc.enable = APP_RC_ENABLE_DEFAULT;
    g_rc.age_ms = UINT32_MAX;
    g_rc.init_err = (int8_t)bsp_sbus_init();
    log_snapshot();
}

/* mode_command：把 SB 三挡档位转换为整机命令。 */
static uint8_t mode_command(uint8_t mode) {
    static const uint8_t commands[3] = {DOG_PASSIVE, DOG_STAND, DOG_TROT};
    return commands[mode];
}

/* mode_update：只对新收到的有效帧计数，稳定档位变化才写一次命令。
 * app_dog 只在 STAND 渐变结束后接受 TROT；记录 requested 供后续重发。
 * 同档位期间不覆盖 Live Watch 手动命令；恢复在线时由调用方重新同步基准档位。
 */
static void mode_update(uint8_t mode) {
    if (mode != s_rc.candidate_mode) {
        s_rc.candidate_mode = mode;
        s_rc.stable_frames = 1u;
    } else if (s_rc.stable_frames < APP_RC_SWITCH_STABLE) {
        s_rc.stable_frames++;
    }
    if (s_rc.stable_frames >= APP_RC_SWITCH_STABLE && mode != s_rc.synced_mode) {
        s_rc.synced_mode = mode;
        s_rc.requested = mode_command(mode);
        g_dog.cmd = s_rc.requested;
        s_rc.last_retry_ms = app_ctrl_ms();
    }
}

/* wheel_update：SC 与 SB 一样，仅新有效帧稳定三帧后的拨动沿生效。 */
static uint8_t wheel_update(uint8_t wheel) {
    if (wheel != s_rc.candidate_wheel) {
        s_rc.candidate_wheel = wheel;
        s_rc.wheel_stable_frames = 1u;
    } else if (s_rc.wheel_stable_frames < APP_RC_SWITCH_STABLE) {
        s_rc.wheel_stable_frames++;
    }
    if (s_rc.wheel_stable_frames >= APP_RC_SWITCH_STABLE && wheel != s_rc.synced_wheel) {
        s_rc.synced_wheel = wheel;
        return 1u;
    }
    return 0u;
}

/* wheel_command：按已稳定的 SB/SC 组合发布轮模式，SB 低档始终 OFF。 */
static void wheel_command(void) {
    g_wheel.mode = s_rc.synced_mode == 0u ? WHEEL_OFF : s_rc.synced_wheel;
    g_wheel.use_phase = (uint8_t)(s_rc.synced_mode == 2u && g_wheel.mode == WHEEL_DRIVE);
}

/* app_rc_tick：每 10 ms 读取完整帧并执行遥控策略，超时用无符号差支持时基回绕。 */
void app_rc_tick(void) {
    uint8_t raw[SBUS_FRAME_LEN];
    sbus_frame_t frame;
    uint8_t new_frame = 0u;
    const uint32_t seq = bsp_sbus_read(raw);
    const uint32_t now = app_ctrl_ms();
    const uint8_t enabled = g_rc.enable != 0u;
    const uint8_t enable_rise = enabled && !s_rc.enabled;
    const uint8_t enable_fall = !enabled && s_rc.enabled;
    const uint8_t was_online = s_rc.online;
    if (seq != s_rc.seq && sbus_decode(raw, &frame) == 0) {
        s_rc.seq = seq;
        s_rc.last_ms = now;
        s_rc.received = 1u;
        s_rc.failsafe = frame.failsafe;
        new_frame = 1u;
        g_rc.frames++;
        for (uint8_t i = 0u; i < SBUS_CH_NUM; i++)
            g_rc.ch[i] = frame.ch[i];
        /* lost 仅表示接收机报告单帧丢失，不能据此触发整机失控保护。 */
        g_rc.frame_lost += frame.lost; /* 单帧丢失只统计，不改变 fresh。 */
        g_rc.sw_mode = sbus_switch3(frame.ch[APP_RC_CH_MODE]);
        g_rc.sw_wheel = sbus_switch3(frame.ch[APP_RC_CH_WHEEL]);
        g_rc.sw_zero = sw2(frame.ch[APP_RC_CH_ZERO]);
        const float estop = sbus_norm(frame.ch[APP_RC_CH_ESTOP], 0.0f);
        if (estop > APP_RC_ESTOP_ON)
            g_rc.estop = 1u;
        else if (estop < APP_RC_ESTOP_OFF)
            g_rc.estop = 0u;
    }

    g_rc.age_ms = s_rc.received ? (uint32_t)(now - s_rc.last_ms) : UINT32_MAX;
    const uint8_t fresh = s_rc.received && g_rc.age_ms <= APP_RC_TIMEOUT_MS && !s_rc.failsafe;
    g_rc.online = fresh;
    g_rc.stride_cmd = 0.0f;
    if (fresh) {
        g_rc.stride_cmd = sbus_norm(g_rc.ch[APP_RC_CH_STRIDE], APP_RC_DEADBAND) * APP_RC_STRIDE_MAX;
        s_rc.ever_online = 1u;
    }

    if (enable_fall)
        s_estop_by_rc = 0u;

    if (enabled && (enable_rise || (!was_online && fresh))) {
        /* 使能沿或使能后的首次上线只同步档位，不下发命令，避免调试确认后立即动作。 */
        if (fresh) {
            s_rc.synced_mode = g_rc.sw_mode;
            s_rc.candidate_mode = g_rc.sw_mode;
            s_rc.stable_frames = 0u;
            s_rc.synced_wheel = g_rc.sw_wheel;
            s_rc.candidate_wheel = g_rc.sw_wheel;
            s_rc.wheel_stable_frames = 0u;
            s_rc.synced_zero = g_rc.sw_zero;
            s_rc.zero_timing = 0u;
        }
        s_rc.requested = 0xffu;
        s_rc.loss_handled = 1u;
        s_estop_by_rc = 0u;
    } else if (enabled && fresh) {
        if (new_frame) {
            const uint8_t old_mode = s_rc.synced_mode;
            mode_update(g_rc.sw_mode);
            const uint8_t wheel_edge = wheel_update(g_rc.sw_wheel);
            /* SC 只控制轮子，腿模式只由 SB 拨动沿决定。 */
            if (old_mode != s_rc.synced_mode || wheel_edge)
                wheel_command();
        }
        if (g_rc.sw_zero == s_rc.synced_zero) {
            s_rc.zero_timing = 0u;
        } else {
            if (!s_rc.zero_timing || s_rc.zero_candidate != g_rc.sw_zero) {
                s_rc.zero_candidate = g_rc.sw_zero;
                s_rc.zero_start_ms = now;
                s_rc.zero_timing = 1u;
            } else if ((uint32_t)(now - s_rc.zero_start_ms) >= APP_RC_ZERO_HOLD_MS) {
                /* app_dog 还会要求 PASSIVE 且 8 台电机在线；编码器无法判断腿是否真的折叠，
                 * 操作者须先把腿折叠好再拨 SA。条件不满足时本次拨动作废，不挂起。 */
                if (g_rc.sw_mode == 0u && g_dog.mode == DOG_PASSIVE &&
                    g_rc.estop == 0u && g_motor_kill == 0u) {
                    g_dog.zero_req = 1u;
                    g_rc.zero_count++;
                } else {
                    g_rc.zero_reject++;
                }
                s_rc.synced_zero = g_rc.sw_zero;
                s_rc.zero_timing = 0u;
            }
        }
        if (new_frame && g_rc.sw_mode == 2u &&
            s_rc.synced_mode == 2u && s_rc.requested == DOG_TROT &&
            g_dog.mode == DOG_STAND && (uint32_t)(now - s_rc.last_retry_ms) >= APP_RC_RETRY_MS) {
            /* app_dog 的 TROT 门控会改写未接受的命令；若只在拨动沿写一次，快速拨档会丢请求。
             * 只在开关仍为高档时重试，不会覆盖 Live Watch 对其他模式的写入。
             */
            g_dog.cmd = DOG_TROT;
            s_rc.last_retry_ms = now;
        }
        s_rc.loss_handled = 0u;
        /* 仅小跑时接管步长，平滑仍由 app_dog 内已有的 0.1 m/s 斜坡限速负责。 */
        if (g_dog.mode == DOG_TROT)
            g_dog.stride = g_rc.stride_cmd;

        if (g_wheel.mode == WHEEL_DRIVE) {
            g_wheel.fwd = sbus_norm(g_rc.ch[APP_RC_CH_STRIDE], APP_RC_DEADBAND);
            g_wheel.yaw = sbus_norm(g_rc.ch[APP_RC_CH_YAW], APP_RC_DEADBAND);
            g_wheel.vmax = (sbus_norm(g_rc.ch[APP_RC_CH_VMAX], 0.0f) + 1.0f) * 0.5f * APP_WHEEL_VMAX;
        }

        const float estop = sbus_norm(g_rc.ch[APP_RC_CH_ESTOP], 0.0f);
        if (estop > APP_RC_ESTOP_ON) {
            /* 已有的 Live Watch 急停不归遥控所有，不能在松开 SD 时擅自解除。 */
            if (g_motor_kill == 0u)
                s_estop_by_rc = 1u;
            app_motor_kill();
        } else if (s_estop_by_rc && estop < APP_RC_ESTOP_OFF && g_rc.sw_mode == 0u) {
            /* 只解除本模块触发的急停，且要求在线、松开 SD、SB 回到低档。 */
            app_motor_kill_release();
            s_estop_by_rc = 0u;
        }
    } else if (enabled && s_rc.ever_online && !s_rc.loss_handled) {
        /* 一次离线仅处理一次；收步后由小跑退回站立，不急停，避免落地瘫倒。 */
        g_dog.stride = 0.0f;
        g_wheel.mode = WHEEL_BRAKE;
        g_wheel.fwd = 0.0f;
        g_wheel.yaw = 0.0f;
        if (g_dog.mode == DOG_TROT)
            g_dog.cmd = DOG_STAND;
        g_rc.lost_count++;
        s_rc.loss_handled = 1u;
        s_rc.zero_timing = 0u;
    }
    /* 从未 fresh 时两个分支均不写整机/急停，允许关闭发射机进行台架调试。 */
    s_rc.online = fresh;
    s_rc.enabled = enabled;
    g_rc.ever_online = s_rc.ever_online;
    log_snapshot();
}
