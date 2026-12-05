/* App 层：折叠零位校准、共享反馈检查与控制核心入口。 */
#include "app_legs.h"
#include "app_motorSHS.h"
#include "leg_kin.h"
#include "app_ctrl.h"
#include "app_legs_next.h"
#include <math.h>
#include <string.h>

#ifndef LEGS_L1
/* 大腿杆长，单位 m。 */
#define LEGS_L1 0.210f
#endif
#ifndef LEGS_L2
/* 小腿杆长，单位 m。 */
#define LEGS_L2 0.250f
#endif
#ifndef LEGS_L_MIN
/* 上一代工程膝角 33°~143° 对应腿长范围的下限，单位 m。 */
#define LEGS_L_MIN 0.136f
#endif
#ifndef LEGS_L_MAX
/* 上一代工程膝角 33°~143° 对应腿长范围的上限，单位 m。 */
#define LEGS_L_MAX 0.436f
#endif
#ifndef LEGS_GEAR
/* 转子圈数 / 关节圈数。 */
#define LEGS_GEAR 8.0f
#endif
#ifndef LEGS_Q_FOLD_HIP
/* 折叠零位髋角，单位 rad；上一代两点标定换算得到 -55.44°。 */
#define LEGS_Q_FOLD_HIP -0.96761f
#endif
#ifndef LEGS_Q_FOLD_KNEE
/* 折叠零位膝角，单位 rad；上一代两点标定换算得到 124.47°，足端约 (0.077, 0.112) m。 */
#define LEGS_Q_FOLD_KNEE 2.17241f
#endif

/* 按 |stand_x| <= 0.05 m 校验；距最大腿长另留 0.01 m 余量。 */
__extension__ _Static_assert(LEGS_Z_MIN >= LEGS_L_MIN && LEGS_Z_MIN <= LEGS_Z_MAX &&
    0.05f * 0.05f + LEGS_Z_MAX * LEGS_Z_MAX <=
    (LEGS_L_MAX - 0.01f) * (LEGS_L_MAX - 0.01f), "stand height exceeds leg reach");

_Static_assert(APP_MOTORSHS_NUM == 8u, "legs requires eight motors");

/* 参数含义:
 * hip: 髋关节
 * knee: 膝关节
 * s_hip/s_knee: sign_hip/sign_knee,髋/膝关节方向
 * x_sign: x 轴方向。

 * 腿与电机映射：
 * (app_motorSHS.c)里的电机数组 motors[] 下标：0~3 = CAN1 节点 1~4（前腿），4~7 = CAN2 节点 1~4（后腿）；
 * 节点 2/1 = 左腿 髋/膝，节点 4/3 = 右腿 髋/膝（与上一代一致）。
 * 安装：以狗为参照，节点 1、2 在左侧且输出轴朝左，节点 3、4 在右侧且输出轴朝右。

 * 推导过程：
 * 实测：力矩模式 target 为正时，正对输出轴看电机顺时针转；且 fb.pos 增大、fb.vel 为正，
 * 即编码器正方向与力矩正方向一致，关节角与力矩共用 s_hip/s_knee。
 * 左右腿机械镜像，四条腿的腿系都与机体系 x 同向（+x 前，+z 下），折叠时足端都在髋前。
 * 推导：左侧顺时针 = 足端向前 = 腿系 q 增大，符号 +1；
 * 右侧顺时针 = 足端向后 = 腿系 q 减小，符号 -1。
 * x_sign：四条腿均为 +1（腿系 x = 机体 x * x_sign），保留该字段便于以后适配其他构型。 */
static const struct {
    uint8_t hip, knee;
    int8_t s_hip, s_knee, x_sign;
} legs[4] = {
    {1, 0, +1, +1, +1}, /* LF：CAN1 髋=节点2，膝=节点1 */
    {3, 2, -1, -1, +1}, /* RF：CAN1 髋=节点4，膝=节点3 */
    {5, 4, +1, +1, +1}, /* LB：CAN2 髋=节点2，膝=节点1 */
    {7, 6, -1, -1, +1}, /* RB：CAN2 髋=节点4，膝=节点3 */
};

/* 腿杆长度。 */
static const leg_geom_t geometry = {LEGS_L1, LEGS_L2, LEGS_L_MIN, LEGS_L_MAX};
/* Live Watch 唯一公开的整机调试状态。 */
volatile legs_debug_t g_legs;

/* MCU 零位与安全门控所需的跨拍状态。 */
static struct {
    float pos0[8];             /* 折叠零位的转子圈数。 */
    legs_mode_t mode;
    uint32_t last_rotor_valid_ms;
    uint8_t waiting_zero_samples;
    uint32_t zero_pos_rx[8], zero_vel_rx[8]; /* Receipt counters at calibration request. */
    uint8_t zero_rearm_pending; /* 校准成功后，等待后续 PASSIVE 控制拍。 */
} s_legs;

/* 可选轮组接口：保留现有的对角参考偏移，不宣称是控制核心的实时相位。 */
float app_legs_trot_phase(uint8_t leg) {
    if (g_legs.mode != LEGS_TROT || leg >= 4u)
        return 0.75f;
    return (leg == 0u || leg == 3u) ? 0.0f : 0.5f;
}

/* 单拍腿系反馈，不保存跨拍历史。 
 * q[2] = {qh, qk}，是关节角
 * p[2] = {x, z}，是足端位置
 * J[2][2] = {dx/dqh, dx/dqk; dz/dqh, dz/dqk}，是雅可比矩阵
 * v[2] = {dx/dt, dz/dt}，是足端速度
*/

typedef struct {
    float q[2], p[2], J[2][2], v[2];
} leg_feedback_t;

/* update_feedback：把转子反馈的转子位置，电机速度换算为关节角，再把关节角换算为足端位置、足端速度和雅可比矩阵(足端位置 {x, z} 对两个电机角 {qh, qk} 的偏导数)
 * 参数：fb 为同一拍电机快照；state 接收四腿运动学结果
 * 返回：任一腿运动学失败或出现非有限反馈时为 1，否则为 0。
 */
static uint8_t update_feedback(const mwSHS_motor_t fb[8], leg_feedback_t state[4]) {
    const float angle_scale = 6.2831853071795864769f / LEGS_GEAR;
    uint8_t kin_error = 0u;
    for (uint8_t i = 0u; i < 4u; i++) {
        const uint8_t h = legs[i].hip, k = legs[i].knee;
        leg_feedback_t *leg = &state[i];
        const float qd[2] = {legs[i].s_hip * fb[h].vel * angle_scale,
                             legs[i].s_knee * fb[k].vel * angle_scale};
        leg->q[0] = legs[i].s_hip * (fb[h].pos - s_legs.pos0[h]) * angle_scale + LEGS_Q_FOLD_HIP;
        leg->q[1] = legs[i].s_knee * (fb[k].pos - s_legs.pos0[k]) * angle_scale + LEGS_Q_FOLD_KNEE;
        g_legs.q[i][0] = leg->q[0];
        g_legs.q[i][1] = leg->q[1];
        if (!isfinite(leg->q[0]) || !isfinite(leg->q[1]) ||
            !isfinite(qd[0]) || !isfinite(qd[1]) ||
            leg_fk(&geometry, leg->q[0], leg->q[1], leg->p) != 0 ||
            !isfinite(leg->p[0]) || !isfinite(leg->p[1])) {
            kin_error = 1u;
            continue;
        }
        leg_jacobian(&geometry, leg->q[0], leg->q[1], leg->J);
        for (unsigned axis = 0; axis < 2; ++axis)
            leg->v[axis] = leg->J[axis][0] * qd[0] + leg->J[axis][1] * qd[1];
        if (!isfinite(leg->v[0]) || !isfinite(leg->v[1]))
            kin_error = 1u;
        g_legs.p[i][0] = leg->p[0] * legs[i].x_sign;
        g_legs.p[i][1] = leg->p[1];
    }
    return kin_error;
}


/* app_legs_init：复位整机内部状态与调试接口，设置默认控制参数
 * 参数：无
 * 返回：无
 * 说明：初始化后保持 PASSIVE，自动请求折叠零位校准。
 */
void app_legs_init(void) {
    memset((void *)&g_legs, 0, sizeof(g_legs));
    memset(&s_legs, 0, sizeof(s_legs));
    g_legs.zero_req = 1u; /* 上电或 MCU 复位后自动请求折叠零位校准。 */
    g_legs.stand_z = 0.28f;
    g_legs.tau_max = 15.0f; /* 调试限幅；实际命令仍经驱动包络限制。 */
    app_legs_next_init();
}

/* app_legs_tick：处理反馈、零位和模式切换，最后统一发布每腿与每电机目标
 * 参数：无
 * 返回：无
 * 说明：非 PASSIVE 模式仅在全部电机 RUN 且入口初始化完成后输出力矩。
 * 离线、电机故障和运动学错误由新版控制与安全仲裁处理。
 */
void app_legs_tick(void) {
    const uint32_t now = app_ctrl_ms();

    /* 只有校准完成后的后续控制拍，才允许确认 PASSIVE。 */
    if (s_legs.zero_rearm_pending && g_legs.cmd == LEGS_PASSIVE)
        s_legs.zero_rearm_pending = 0u;

    mwSHS_motor_t fb[8];
    leg_feedback_t state[4] = {0};
    uint8_t online = 1u, running = 1u, motor_fault = 0u;
    for (uint8_t i = 0u; i < 8u; i++) {
        memcpy(&fb[i], (const void *)&g_motorSHS[i].fb, sizeof(fb[i]));
        const app_motorSHS_phase_t phase = g_motorSHS[i].phase;
        /* Preserve the original paired 0x009 RUN feedback. While disabled
         * or waiting for closed-loop confirmation, use tagged SDO values. */
        if (phase != APP_SHS_PH_RUN) {
            fb[i].pos = fb[i].rotor_pos;
            fb[i].vel = fb[i].rotor_vel;
        }
        if (phase == APP_SHS_PH_OFFLINE)
            online = 0u;
        if (phase != APP_SHS_PH_RUN)
            running = 0u;
        if (phase == APP_SHS_PH_FAULT)
            motor_fault = 1u;
    }

    uint8_t rotor_valid = 1u, profiles_verified = 1u;
    uint8_t zero_ready = online && !g_motorSHS_kill && g_legs.cmd == LEGS_PASSIVE;
    for (uint8_t i = 0; i < 8u; ++i) {
        if (!g_motorSHS[i].profile_verified) profiles_verified = 0u;
        if (!g_motorSHS[i].rotor_valid)
            rotor_valid = 0u;
        if (g_motorSHS[i].phase != APP_SHS_PH_IDLE || g_motorSHS[i].enable ||
            fb[i].state != MWSHS_STATE_IDLE || fb[i].axis_error || fb[i].motor_err ||
            fb[i].encoder_err || fb[i].controller_err || fb[i].system_err)
            zero_ready = 0u;
    }
    /* A lost reference (including a possible drive reboot) requires an
     * explicit folded calibration. Do not re-zero at an unknown pose. */
    if (rotor_valid) s_legs.last_rotor_valid_ms = now;
    /* Block actuation immediately on missing feedback. Retain only the
     * stored reference during the normal RUN -> IDLE SDO reacquisition. */
    if (g_legs.zeroed && (!profiles_verified || !online || (uint32_t)(now - s_legs.last_rotor_valid_ms) > 100u)) {
        g_legs.zeroed = 0u;
        g_legs.fault = LEGS_FAULT_MOTOR;
    }
    uint8_t kin_error = g_legs.zeroed && (!rotor_valid || update_feedback(fb, state));
    zero_ready = zero_ready && rotor_valid && g_legs.zero_req && s_legs.mode == LEGS_PASSIVE;
    if (zero_ready) {
        for (uint8_t i = 0; i < 8u; ++i) {
            if (!s_legs.waiting_zero_samples) {
                s_legs.zero_pos_rx[i] = fb[i].rotor_pos_rx_count;
                s_legs.zero_vel_rx[i] = fb[i].rotor_vel_rx_count;
            }
            if (s_legs.zero_pos_rx[i] == fb[i].rotor_pos_rx_count ||
                s_legs.zero_vel_rx[i] == fb[i].rotor_vel_rx_count)
                zero_ready = 0u;
        }
        s_legs.waiting_zero_samples = 1u;
    } else {
        s_legs.waiting_zero_samples = 0u;
    }
    /* 零位校准前清除失能电机的看门狗超时故障。 */
    if (g_legs.zero_req && s_legs.mode == LEGS_PASSIVE && !g_motorSHS_kill) {
        for (uint8_t i = 0u; i < 8u; i++) {
            if (fb[i].axis_error == 0x800u)
                app_motorSHS_clear_watchdog(i);
        }
    }

    if (zero_ready) {
        s_legs.waiting_zero_samples = 0u;
        for (uint8_t i = 0u; i < 8u; i++) {
            s_legs.pos0[i] = fb[i].rotor_pos;
            g_legs.zero_pos0[i] = s_legs.pos0[i];
        }
        /* 校准当拍保持内部 PASSIVE，不覆盖外部命令；
         * 若外部请求了 STAND/TROT，必须等待其主动切回 PASSIVE。
         */
        kin_error = update_feedback(fb, state);
        g_legs.zeroed = !kin_error;
        if (g_legs.zeroed) {
            ++g_legs.zero_seq;
            s_legs.zero_rearm_pending = 1u;
            g_legs.zero_req = 0u;
            g_legs.fault = LEGS_FAULT_NONE;
        } else {
            g_legs.fault = LEGS_FAULT_KIN;
        }
    }

    g_legs.mode=s_legs.mode=app_legs_next_step(running,motor_fault || !online || kin_error,
                                              s_legs.zero_rearm_pending);
}
