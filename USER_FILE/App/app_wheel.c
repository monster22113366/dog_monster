/*
 * 本文件属于 App 应用层，实现足端四轮混控、制动及整组故障退回。
 * 依赖 wheel_mix、app_dog 只读相位、app_motor 共享急停及 app_log 描述符。
 * 遥控由 app_rc 写 g_wheel，本模块读整机模式并写 g_motorevo。
 * 本工程 Motorevo 走 FDCAN3（CANFD），Bsp 适配见 bsp_can_fd。
 * 独立空载调试依赖 Bsp 统计接口，由主循环慢任务调用，默认关闭。
 */
#include "app_wheel.h"
#include "wheel_mix.h"
#include "app_dog.h"
#include "bsp_can_fd.h"
#include <math.h>
#include <string.h>

/* 只依赖共享急停变量，不引入原电机 Bsp/HAL 头文件。 */
extern volatile uint8_t g_motor_kill;

_Static_assert(APP_MOTOREVO_MAX_MOTORS >= 4u, "wheel requires four motors");
_Static_assert(APP_WHEEL_PERIOD_MS > 0u, "wheel period must be positive");

/* 需按电机上位机实际值填写；参数 67=-1，反馈 ID=node。
 * 手册示例量程不是出厂默认值；使能前逐项核对参数 24..35。
 * LF/RF/LB/RB，配置保持单播，不推断未定义的广播空槽。 */
static const app_motorevo_config_t s_config[4] = {
    {APP_WHEEL_BUS, 1u, 1u, MR_CAN_FD,
     {{APP_WHEEL_POS_MIN, APP_WHEEL_POS_MAX}, {APP_WHEEL_VEL_MIN, APP_WHEEL_VEL_MAX},
      {APP_WHEEL_KP_MIN, APP_WHEEL_KP_MAX}, {APP_WHEEL_KD_MIN, APP_WHEEL_KD_MAX},
      {APP_WHEEL_KI_MIN, APP_WHEEL_KI_MAX}, {APP_WHEEL_TQ_MIN, APP_WHEEL_TQ_MAX}}},
    {APP_WHEEL_BUS, 2u, 2u, MR_CAN_FD,
     {{APP_WHEEL_POS_MIN, APP_WHEEL_POS_MAX}, {APP_WHEEL_VEL_MIN, APP_WHEEL_VEL_MAX},
      {APP_WHEEL_KP_MIN, APP_WHEEL_KP_MAX}, {APP_WHEEL_KD_MIN, APP_WHEEL_KD_MAX},
      {APP_WHEEL_KI_MIN, APP_WHEEL_KI_MAX}, {APP_WHEEL_TQ_MIN, APP_WHEEL_TQ_MAX}}},
    {APP_WHEEL_BUS, 3u, 3u, MR_CAN_FD,
     {{APP_WHEEL_POS_MIN, APP_WHEEL_POS_MAX}, {APP_WHEEL_VEL_MIN, APP_WHEEL_VEL_MAX},
      {APP_WHEEL_KP_MIN, APP_WHEEL_KP_MAX}, {APP_WHEEL_KD_MIN, APP_WHEEL_KD_MAX},
      {APP_WHEEL_KI_MIN, APP_WHEEL_KI_MAX}, {APP_WHEEL_TQ_MIN, APP_WHEEL_TQ_MAX}}},
    {APP_WHEEL_BUS, 4u, 4u, MR_CAN_FD,
     {{APP_WHEEL_POS_MIN, APP_WHEEL_POS_MAX}, {APP_WHEEL_VEL_MIN, APP_WHEEL_VEL_MAX},
      {APP_WHEEL_KP_MIN, APP_WHEEL_KP_MAX}, {APP_WHEEL_KD_MIN, APP_WHEEL_KD_MAX},
      {APP_WHEEL_KI_MIN, APP_WHEEL_KI_MAX}, {APP_WHEEL_TQ_MIN, APP_WHEEL_TQ_MAX}}},
};
/* 左轮 -1、右轮 +1 为占位，装机后实测确认，使车体前进为正。 */
static const float s_dir[4] = {-1.0f, 1.0f, -1.0f, 1.0f};
volatile wheel_debug_t g_wheel = {
    .vmax = APP_WHEEL_VMAX, .kp = APP_WHEEL_KP, .ki = APP_WHEEL_KI
};
static const app_motorevo_port_t *s_port;
static uint8_t s_initialized;
volatile wheel_bringup_t g_wheel_bringup = {
    .motor_mask = 0x01u, .max_vel = 5.0f, .max_torque = 1.0f,
    .vel_kp = APP_WHEEL_KP, .vel_ki = APP_WHEEL_KI
};
static uint8_t s_bringup_active, s_bringup_mode;
static uint8_t s_bringup_ready[4], s_bringup_running[4];
static float s_bringup_origin[4];
_Static_assert(APP_WHEEL_BUS == BSP_CAN_FD_BUS, "wheel bus mismatch");
static float s_speed[4];
static struct {
    uint8_t mode, running_mask;
    float target[4], vel[4];
} s_wheel_log;
static const sim_var_desc_t s_wheel_vars[] = {
    {"mode", SIM_VAR_U8, 0u, &s_wheel_log.mode},
    {"target", SIM_VAR_F32, 4u, s_wheel_log.target},
    {"vel", SIM_VAR_F32, 4u, s_wheel_log.vel},
    {"running_mask", SIM_VAR_U8, 0u, &s_wheel_log.running_mask},
};
const sim_vars_t g_wheel_vars = {"wheel", s_wheel_vars, sizeof(s_wheel_vars) / sizeof(s_wheel_vars[0])};

/* bsp_can_motorevo_port：默认无硬件适配，Bsp 实现强符号后自动覆盖。 */
__attribute__((weak)) const app_motorevo_port_t *bsp_can_motorevo_port(void) {
    return NULL;
}

/* log_snapshot：发布非 volatile 影子量，供后续 app_log 接入。 */
static void log_snapshot(void) {
    s_wheel_log.mode = g_wheel.mode;
    s_wheel_log.running_mask = g_wheel.running_mask;
    for (uint8_t i = 0u; i < 4u; i++) {
        s_wheel_log.target[i] = g_wheel.target[i];
        s_wheel_log.vel[i] = g_wheel.vel[i];
    }
}

/* app_wheel_init：port 缺失或配置非法则保持 OFF，不初始化驱动。 */
void app_wheel_init(void) {
    if (s_initialized)
        return;
    memset((void *)&g_wheel, 0, sizeof(g_wheel));
    memset(s_speed, 0, sizeof(s_speed));
    g_wheel.vmax = APP_WHEEL_VMAX;
    g_wheel.kp = APP_WHEEL_KP;
    g_wheel.ki = APP_WHEEL_KI;
    s_port = bsp_can_motorevo_port();
    if (s_port == NULL || !app_motorevo_init(s_config, 4u, s_port)) {
        g_wheel.fault = WHEEL_FAULT_INIT;
    } else {
        app_motorevo_link_kill(&g_motor_kill);
        s_initialized = 1u;
    }
    log_snapshot();
}

/* check_fault：任一轮故障或离线时整组撤销使能，保留最近故障。 */
static void check_fault(void) {
    for (uint8_t i = 0u; i < 4u; i++) {
        if (g_motorevo[i].phase == APP_MR_FAULT || g_motorevo[i].phase == APP_MR_OFFLINE) {
            g_wheel.mode = WHEEL_OFF;
            g_wheel.fault = g_motorevo[i].phase == APP_MR_OFFLINE ?
                            APP_MR_FAULT_OFFLINE : (uint8_t)g_motorevo[i].fault;
            for (uint8_t j = 0u; j < 4u; j++)
                g_motorevo[j].enable = 0u;
            return;
        }
    }
}

/* app_wheel_tick：目标在共享临界区成组发布，故障前后均检查，避免故障后重新请求运行。 */
void app_wheel_tick(void) {
    /* 调试及关闭边沿由主循环独占驱动，避免 OFF 链路重复推进状态机。 */
    if (g_wheel.mode == WHEEL_OFF && (g_wheel_bringup.enable == 1u || s_bringup_active))
        return;
    if (!s_initialized) {
        g_wheel.mode = WHEEL_OFF;
        g_wheel.fault = WHEEL_FAULT_INIT;
        log_snapshot();
        return;
    }
    uint32_t key = s_port->enter(s_port->user);
    check_fault();
    const uint8_t mode = g_wheel.mode;
    float mixed[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (mode == WHEEL_DRIVE) {
        const wheel_cmd_t cmd = {g_wheel.fwd, g_wheel.yaw, g_wheel.vmax};
        wheel_mix(&cmd, mixed);
    }
    for (uint8_t i = 0u; i < 4u; i++) {
        if (mode == WHEEL_DRIVE && g_wheel.use_phase && g_dog.mode == DOG_TROT)
            mixed[i] *= wheel_phase_scale(app_dog_trot_phase(i), APP_WHEEL_BLEND);
        if (mode == WHEEL_BRAKE || mode == WHEEL_DRIVE) {
            s_speed[i] = wheel_ramp(s_speed[i], mixed[i], APP_WHEEL_ACC, APP_WHEEL_DEC,
                                    (float)APP_WHEEL_PERIOD_MS * 0.001f);
            g_motorevo[i].mode = MR_MODE_VELOCITY;
            g_motorevo[i].command.vel = s_speed[i] * s_dir[i];
            g_motorevo[i].command.kp = g_wheel.kp;
            g_motorevo[i].command.ki = g_wheel.ki;
            g_motorevo[i].command.kd = 0.0f; /* 手册未定义速度模式 Kd 作用，保持零。 */
            g_motorevo[i].enable = 1u;
        } else {
            s_speed[i] = 0.0f;
            g_motorevo[i].enable = 0u;
        }
        g_wheel.target[i] = s_speed[i];
    }
    s_port->leave(s_port->user, key);
    app_motorevo_tick();
    key = s_port->enter(s_port->user);
    check_fault();
    g_wheel.online_mask = 0u;
    g_wheel.running_mask = 0u;
    for (uint8_t i = 0u; i < 4u; i++) {
        g_wheel.vel[i] = g_motorevo[i].fb.vel * s_dir[i];
        if (g_motorevo[i].online)
            g_wheel.online_mask |= (uint8_t)(1u << i);
        if (g_motorevo[i].phase == APP_MR_RUN)
            g_wheel.running_mask |= (uint8_t)(1u << i);
    }
    s_port->leave(s_port->user, key);
    log_snapshot();
}

/* bringup_clamp：调试限幅；NaN 按零处理。 */
static float bringup_clamp(float value, float limit) {
    if (isnan(value))
        return 0.0f;
    if (value > limit)
        return limit;
    if (value < -limit)
        return -limit;
    return value;
}

/* bringup_range：位置与增益按已配置的协议量程饱和。 */
static float bringup_range(float value, float min, float max) {
    if (isnan(value))
        value = 0.0f;
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

/* bringup_snapshot：发布四台原始反馈、阶段和 Bsp 统计，进入 RUN 时锁定位置基准。 */
static void bringup_snapshot(void) {
    const bsp_can_fd_stats_t *stats = bsp_can_fd_stats();
    uint32_t key = s_port->enter(s_port->user);
    for (uint8_t i = 0u; i < 4u; i++) {
        uint8_t running = g_motorevo[i].phase == APP_MR_RUN;
        if (running && !s_bringup_running[i])
            s_bringup_origin[i] = g_motorevo[i].fb.pos;
        s_bringup_running[i] = running;
        g_wheel_bringup.phase[i] = g_motorevo[i].phase;
        g_wheel_bringup.fault[i] = g_motorevo[i].fault;
        g_wheel_bringup.online[i] = g_motorevo[i].online;
        g_wheel_bringup.ranges_verified[i] = g_motorevo[i].ranges_verified;
        g_wheel_bringup.fb_pos[i] = g_motorevo[i].fb.pos;
        g_wheel_bringup.fb_vel[i] = g_motorevo[i].fb.vel;
        g_wheel_bringup.fb_torque[i] = g_motorevo[i].fb.torque;
        g_wheel_bringup.temp[i] = g_motorevo[i].fb.temperature;
        g_wheel_bringup.status[i] = g_motorevo[i].fb.status;
        g_wheel_bringup.undefined_status_count[i] = g_motorevo[i].undefined_status_count;
    }
    g_wheel_bringup.tx = stats->tx;
    g_wheel_bringup.tx_drop = stats->tx_drop;
    g_wheel_bringup.rx = stats->rx;
    g_wheel_bringup.rx_reject = stats->rx_reject;
    g_wheel_bringup.rx_unmatched = stats->rx_unmatched;
    g_wheel_bringup.bus_off = stats->bus_off;
    s_port->leave(s_port->user, key);
}

/* app_wheel_bringup_tick：空载独立入口，默认关闭；关闭边沿仅推进一次失能。
 * app_motorevo 核验 ranges_verified==1 后才发硬件使能，禁止跳过量程核验。
 * 首次启动先观察失能/在线 IDLE；模式切换先失能一拍，下一拍才改模式。
 * 位置目标仅在 RUN 后发布，相对进入 RUN 时的反馈位置，不经过四轮混控。 */
void app_wheel_bringup_tick(void) {
    if (g_wheel_bringup.enable != 1u && !s_bringup_active)
        return;
    if (!s_initialized || s_port == NULL || g_wheel.fault == WHEEL_FAULT_INIT)
        return;
    uint32_t key = s_port->enter(s_port->user);
    g_wheel_bringup.blocked = g_wheel.mode != WHEEL_OFF;
    if (g_wheel_bringup.blocked) {
        s_bringup_active = 0u;
        memset(s_bringup_ready, 0, sizeof(s_bringup_ready));
        memset(s_bringup_running, 0, sizeof(s_bringup_running));
        s_port->leave(s_port->user, key);
        bringup_snapshot();
        return;
    }
    if (g_wheel_bringup.enable != 1u) {
        for (uint8_t i = 0u; i < 4u; i++) {
            g_motorevo[i].enable = 0u;
            s_bringup_ready[i] = 0u;
            s_bringup_running[i] = 0u;
        }
        s_bringup_active = 0u;
        s_port->leave(s_port->user, key);
        app_motorevo_tick();
        bringup_snapshot();
        return;
    }
    uint8_t mode = g_wheel_bringup.mode;
    uint8_t switching = s_bringup_active && mode != s_bringup_mode;
    if (!s_bringup_active)
        s_bringup_mode = mode;
    s_bringup_active = 1u;
    float max_vel = g_wheel_bringup.max_vel;
    float max_torque = g_wheel_bringup.max_torque;
    if (isnan(max_vel) || max_vel < 0.0f)
        max_vel = 0.0f;
    if (isnan(max_torque) || max_torque < 0.0f)
        max_torque = 0.0f;
    max_vel = bringup_clamp(max_vel, APP_WHEEL_BRINGUP_VEL_LIMIT);
    max_torque = bringup_clamp(max_torque, APP_WHEEL_BRINGUP_TORQUE_LIMIT);
    g_wheel_bringup.max_vel = max_vel;
    g_wheel_bringup.max_torque = max_torque;
    g_wheel_bringup.vel = bringup_clamp(g_wheel_bringup.vel, max_vel);
    g_wheel_bringup.torque = bringup_clamp(g_wheel_bringup.torque, max_torque);
    for (uint8_t i = 0u; i < 4u; i++) {
        uint8_t selected = (g_wheel_bringup.motor_mask & (1u << i)) != 0u;
        if (switching || !selected || mode > 2u) {
            g_motorevo[i].enable = 0u;
            s_bringup_ready[i] = 0u;
            continue;
        }
        if (!s_bringup_ready[i]) {
            g_motorevo[i].enable = 0u;
            if (g_motorevo[i].online && g_motorevo[i].phase == APP_MR_IDLE)
                s_bringup_ready[i] = 1u;
            continue;
        }
        mr_command_t command = {0};
        command.vel = mode == 1u ? 0.0f : g_wheel_bringup.vel;
        command.kp = mode == 0u ? g_wheel_bringup.vel_kp :
                     (mode == 2u ? g_wheel_bringup.kp : 0.0f);
        command.kd = mode == 2u ? g_wheel_bringup.kd : 0.0f;
        command.ki = mode == 0u ? g_wheel_bringup.vel_ki : 0.0f;
        command.torque = mode == 0u ? 0.0f : g_wheel_bringup.torque;
        command.kp = bringup_range(command.kp, s_config[i].limits.kp.min, s_config[i].limits.kp.max);
        command.kd = bringup_range(command.kd, s_config[i].limits.kd.min, s_config[i].limits.kd.max);
        command.ki = bringup_range(command.ki, s_config[i].limits.ki.min, s_config[i].limits.ki.max);
        /* 保持状态机中性位置；仅 RUN 后覆盖为相对目标。 */
        command.pos = g_motorevo[i].command.pos;
        if (mode == 2u && g_motorevo[i].phase == APP_MR_RUN)
            command.pos = bringup_range(s_bringup_origin[i] +
                                       bringup_range(g_wheel_bringup.pos_target, -INFINITY, INFINITY),
                                       s_config[i].limits.pos.min, s_config[i].limits.pos.max);
        g_motorevo[i].mode = mode == 0u ? MR_MODE_VELOCITY : MR_MODE_MIT;
        g_motorevo[i].command = command;
        g_motorevo[i].enable = 1u;
    }
    s_bringup_mode = mode;
    s_port->leave(s_port->user, key);
    app_motorevo_tick();
    bringup_snapshot();
}
