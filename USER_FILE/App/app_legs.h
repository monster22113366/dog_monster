/* App 层的 PASSIVE、STAND、TROT 请求及校准/观测接口。
 * 腿：LF/RF/LB/RB；每腿关节：髋/膝。控制周期 2 ms。
 * 校准必须在已知机械折叠姿态且全部电机 IDLE 时进行。
 */
#ifndef APP_LEGS_H
#define APP_LEGS_H

#include <stdint.h>

#ifndef APP_LEGS_PERIOD_MS
/* 整机控制调度周期，单位毫秒。 */
#define APP_LEGS_PERIOD_MS 2u
#endif

/* 用户指定站高范围 m；变化速率 m/s，默认慢速调节。 */
#ifndef LEGS_Z_MIN
#define LEGS_Z_MIN 0.20f
#endif
#ifndef LEGS_Z_MAX
#define LEGS_Z_MAX 0.38f
#endif
/* 保留现有遥测和控制接口编码；编号 1 不再使用。 */
typedef enum { LEGS_PASSIVE=0, LEGS_STAND=2, LEGS_TROT=3 } legs_mode_t;

/* 故障类型：
 * NONE 为无故障、NOT_ZEROED 为零位未记录、MOTOR 为电机故障、
 * KIN 为运动学错误、BAD_CMD 为无效命令。
*/
typedef enum {
    LEGS_FAULT_NONE=0, LEGS_FAULT_NOT_ZEROED, LEGS_FAULT_MOTOR,
    LEGS_FAULT_KIN, LEGS_FAULT_BAD_CMD
} legs_fault_t;

typedef struct {  /* 调试接口：输入由调试器写，输出由 app_legs 写 */
    volatile uint8_t cmd;       /* 输入：请求模式 legs_mode_t */
    volatile uint8_t zero_req;  /* 输入：写 1 = 在 PASSIVE 且 8 个电机在线时把当前姿态记为折叠零位；完成后清 0 */
    volatile float stand_z;    /* 站立高度请求，m。 */
    volatile float tau_max;    /* 关节侧调试上限，仍受驱动力矩包络约束。 */
    volatile float stride;     /* CH3 行程刻度的遥测量，不是新版步长设定。 */
    volatile uint8_t mode;      /* 输出：当前模式 legs_mode_t */
    volatile uint8_t zeroed;    /* 输出：1 = 零位已记录 */
    volatile float zero_pos0[8]; /* Recorded rotor reference, turns. */
    volatile uint32_t zero_seq; /* 输出：每次成功记录零位后递增。 */
    volatile uint8_t fault;     /* 输出：legs_fault_t，最近一次故障 */
    volatile float q[4][2], p[4][2], tau[4][2];
    /* 输出：关节角 rad、足端位置 m、关节力矩 Nm */
} legs_debug_t;

extern volatile legs_debug_t g_legs;

/* app_legs_init：清空整机状态并设置调试参数默认值
 * 说明：由 app_ctrl 在定时器启动前调用一次，默认保持 PASSIVE。
 */
void app_legs_init(void);
/* app_legs_tick：采样电机反馈、处理模式请求并计算整机力矩目标
 * 说明：每 APP_LEGS_PERIOD_MS 调用，核心使用 DWT 入口时戳。
 */
void app_legs_tick(void);

/* app_legs_trot_phase：轮组使用的对角参考偏移，非 TROT 返回 0.75。 */
float app_legs_trot_phase(uint8_t leg);

#endif
