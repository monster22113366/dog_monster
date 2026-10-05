/*
 * 本文件属于 App 应用层，定义足端轮整机调试接口。
 * 依赖 app_log 描述符和 app_motorevo 接口，组合 wheel_mix 与 app_dog 相位。
 * 本工程 Motorevo 走 FDCAN3（CANFD），Bsp 适配见 bsp_can_fd。
 * 手册待确认项仍保留：Servo 速度字段/限速关系、Servo/Velocity 的 Kd 作用，
 * 量化端点矛盾、固件版本边界及 FD/BRS 标志等均须实测确认，不补全协议定义。
 */
#ifndef APP_WHEEL_H
#define APP_WHEEL_H

#include "app_log.h"
#include "app_motorevo.h"

#ifndef APP_WHEEL_VMAX
#define APP_WHEEL_VMAX 10.0f
#endif
/* 电机内部速度环保守初值，须实测整定。 */
#ifndef APP_WHEEL_KP
#define APP_WHEEL_KP 0.5f
#endif
#ifndef APP_WHEEL_KI
#define APP_WHEEL_KI 0.0f
#endif
#ifndef APP_WHEEL_ACC
#define APP_WHEEL_ACC 20.0f
#endif
#ifndef APP_WHEEL_DEC
#define APP_WHEEL_DEC 40.0f
#endif
#ifndef APP_WHEEL_PERIOD_MS
#define APP_WHEEL_PERIOD_MS 2u
#endif
#ifndef APP_WHEEL_BLEND
#define APP_WHEEL_BLEND 0.1f
#endif
/* 需按电机上位机实际值填写；逻辑 bus=0 由 Bsp 映射到 FDCAN3。 */
#ifndef APP_WHEEL_BUS
#define APP_WHEEL_BUS 0u
#endif
/* 以下是手册示例量程，不是出厂默认值！Ki 0..50 为待实测占位。
 * app_motorevo 使能前会逐项读回参数 24..35 核对，不一致将拒绝使能。
 * 所有量程均需按电机上位机实际值填写。 */
#ifndef APP_WHEEL_POS_MIN
#define APP_WHEEL_POS_MIN -12.5f
#endif
#ifndef APP_WHEEL_POS_MAX
#define APP_WHEEL_POS_MAX 12.5f
#endif
#ifndef APP_WHEEL_VEL_MIN
#define APP_WHEEL_VEL_MIN -10.0f
#endif
#ifndef APP_WHEEL_VEL_MAX
#define APP_WHEEL_VEL_MAX 10.0f
#endif
#ifndef APP_WHEEL_KP_MIN
#define APP_WHEEL_KP_MIN 0.0f
#endif
#ifndef APP_WHEEL_KP_MAX
#define APP_WHEEL_KP_MAX 250.0f
#endif
#ifndef APP_WHEEL_KD_MIN
#define APP_WHEEL_KD_MIN 0.0f
#endif
#ifndef APP_WHEEL_KD_MAX
#define APP_WHEEL_KD_MAX 50.0f
#endif
#ifndef APP_WHEEL_KI_MIN
#define APP_WHEEL_KI_MIN 0.0f
#endif
#ifndef APP_WHEEL_KI_MAX
#define APP_WHEEL_KI_MAX 50.0f
#endif
#ifndef APP_WHEEL_TQ_MIN
#define APP_WHEEL_TQ_MIN -50.0f
#endif
#ifndef APP_WHEEL_TQ_MAX
#define APP_WHEEL_TQ_MAX 50.0f
#endif

typedef enum { WHEEL_OFF=0, WHEEL_BRAKE=1, WHEEL_DRIVE=2 } wheel_mode_t;
typedef enum {
    WHEEL_FAULT_NONE=0, WHEEL_FAULT_INIT=255
} wheel_fault_t; /* 其余值沿用 app_motorevo_fault_t。 */

typedef struct {
    uint8_t mode;              /* 输入：wheel_mode_t，故障后需人工重新写入。 */
    float fwd, yaw, vmax;      /* 输入：归一化前进/转向，输出侧最高角速度 rad/s。 */
    float kp, ki;             /* 输入：内部速度环增益，保守初值须实测整定。 */
    uint8_t use_phase;         /* 输入：1 = TROT 时按对应腿相位缩放。 */
    float target[4];           /* 输出：方向符号处理前的斜坡轮速 rad/s，LF/RF/LB/RB。 */
    float vel[4];              /* 输出：反馈轮速 rad/s，已转换为车体前进为正。 */
    uint8_t online_mask, running_mask;
    uint8_t fault;             /* 输出：最近故障，初始化失败为 WHEEL_FAULT_INIT。 */
} wheel_debug_t;

extern volatile wheel_debug_t g_wheel;
/* 空载调试硬上限；max_vel/max_torque 和目标均在每拍饱和。 */
#define APP_WHEEL_BRINGUP_VEL_LIMIT 10.0f
#define APP_WHEEL_BRINGUP_TORQUE_LIMIT 3.0f
typedef struct {
    uint8_t enable, mode;      /* 默认关闭；0 速度、1 MIT 力矩、2 MIT 位置。 */
    uint8_t blocked;           /* 输出：正式轮控非 OFF 时阻止调试入口。 */
    uint8_t motor_mask;        /* bit0..3 = LF/RF/LB/RB，默认仅 LF。 */
    float vel, torque, pos_target; /* rad/s、Nm、相对进入 RUN 反馈位置的 rad 偏移。 */
    float kp, kd, vel_kp, vel_ki;
    float max_vel, max_torque;
    app_motorevo_phase_t phase[4];
    app_motorevo_fault_t fault[4];
    uint8_t online[4], ranges_verified[4];
    float fb_pos[4], fb_vel[4], fb_torque[4];
    int16_t temp[4];
    uint16_t status[4];
    uint32_t undefined_status_count[4];
    uint32_t tx, tx_drop, rx, rx_reject, rx_unmatched, bus_off;
} wheel_bringup_t;
extern volatile wheel_bringup_t g_wheel_bringup;
/* app_wheel_bringup_tick：主循环 2 ms 空载入口，不经过混控或 TIM6 控制链。
 * 使能前必须先核验 ranges_verified==1；由 app_motorevo 保证硬件使能门槛。 */
void app_wheel_bringup_tick(void);
extern const sim_vars_t g_wheel_vars;
/* bsp_can_motorevo_port：Bsp 提供强符号覆盖默认 NULL 实现。 */
const app_motorevo_port_t *bsp_can_motorevo_port(void);
/* app_wheel_init：启动时初始化四轮，port 缺失时记录初始化失败。 */
void app_wheel_init(void);
/* app_wheel_tick：预定每 2 ms 运行，发布目标并推进 Motorevo 状态机。 */
void app_wheel_tick(void);

#endif
