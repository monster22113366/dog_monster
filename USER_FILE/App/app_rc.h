/*
 * 本文件属于 App 应用层，定义 ET07 / RF207S（W.BUS 兼容 SBUS）遥控接口。
 * 依赖 app_log.h 的描述符类型；实现组合 Bsp SBUS 与纯算法 sbus 组件。
 * 由 app_ctrl 每 10 ms 在 TIM6 中断中调用，排在 app_dog 之前。
 * 使用说明：① enable=0，开发射机，确认 online=1、frames 递增、拨动各通道 ch[] 与 sw_mode/estop 变化正确；
 * ② 确认无误后写 enable=1；③ 正式使用可把 APP_RC_ENABLE_DEFAULT 改为 1。
 * SB 低档为 PASSIVE + 轮 OFF；SB 中/高为 STAND/TROT，SC 低/中/高为 OFF/BRAKE/DRIVE。
 * TROT + DRIVE 自动使用腿相位；SB/SC 上线、重连或使能时只同步，稳定拨动才发布模式。
 * 零位校准：先把腿折叠好、SB 置低档、狗处于 PASSIVE，拨动一次 SA 并保持 1 s；
 * 观察 g_rc.zero_count 增加、g_dog.zeroed=1。
 */
#ifndef APP_RC_H
#define APP_RC_H

#include "app_log.h"

/* ET07 默认映射，下标从 0 起：CH2 右摇杆纵向、CH5 SB 三挡、CH9 SD 瞬时。 */
#ifndef APP_RC_CH_STRIDE
#define APP_RC_CH_STRIDE 1u
#endif
#ifndef APP_RC_CH_MODE
#define APP_RC_CH_MODE 4u
#endif
#ifndef APP_RC_CH_WHEEL
#define APP_RC_CH_WHEEL 7u /* CH8 SC 三挡，低/中/高 = OFF/BRAKE/DRIVE。 */
#endif
#ifndef APP_RC_CH_YAW
#define APP_RC_CH_YAW 0u /* CH1 右摇杆横向。 */
#endif
#ifndef APP_RC_CH_VMAX
#define APP_RC_CH_VMAX 2u /* CH3 左摇杆纵向，线性映射到 0..APP_WHEEL_VMAX。 */
#endif
#ifndef APP_RC_CH_ESTOP
#define APP_RC_CH_ESTOP 8u
#endif
#ifndef APP_RC_CH_ZERO
#define APP_RC_CH_ZERO 9u
#endif
#ifndef APP_RC_STRIDE_MAX
/* 最大步长 m，取负可反转摇杆方向。 */
#define APP_RC_STRIDE_MAX 0.06f
#endif
#ifndef APP_RC_DEADBAND
#define APP_RC_DEADBAND 0.12f
#endif
#ifndef APP_RC_TIMEOUT_MS
#define APP_RC_TIMEOUT_MS 100u
#endif
#ifndef APP_RC_SWITCH_STABLE
/* 三挡开关需要连续收到的相同档位帧数，不按 tick 重复计数。 */
#define APP_RC_SWITCH_STABLE 3u
#endif
#ifndef APP_RC_RETRY_MS
/* TROT 请求在 app_dog 渐变门控期间的重发间隔，单位毫秒。 */
#define APP_RC_RETRY_MS 100u
#endif
#ifndef APP_RC_ENABLE_DEFAULT
/* 遥控控制默认关闭；调试确认通道后可覆盖为 1。 */
#define APP_RC_ENABLE_DEFAULT 0u
#endif
#ifndef APP_RC_ZERO_HOLD_MS
/* SA 新档位需连续保持的时长，单位毫秒。 */
#define APP_RC_ZERO_HOLD_MS 1000u
#endif
#ifndef APP_RC_ESTOP_ON
#define APP_RC_ESTOP_ON 0.5f
#endif
#ifndef APP_RC_ESTOP_OFF
#define APP_RC_ESTOP_OFF 0.2f
#endif

typedef struct {
    volatile uint8_t enable;   /* 输入：1 = 遥控器控制整机（写 g_dog / 急停），0 = 只监视（解码、统计照常，不写任何控制量）；默认 0 */
    int8_t init_err;            /* 输出：bsp_sbus_init 返回值。 */
    uint8_t online;             /* 输出：当前 fresh。 */
    uint8_t ever_online;        /* 输出：曾经 fresh，失控保护的启用条件。 */
    uint32_t frames;            /* 输出：本任务消费的有效帧数。 */
    uint32_t lost_count;        /* 输出：在线后丢失信号次数；每次失控保护只计一次。 */
    volatile uint32_t frame_lost; /* 输出：接收机报告的单帧丢失次数（f[23] bit2），只统计。 */
    uint32_t bad_count;         /* 输出：Bsp 坏帧数。 */
    uint32_t err_count;         /* 输出：Bsp UART 错误数。 */
    uint32_t age_ms;            /* 输出：距有效帧的毫秒数；从未收到为 UINT32_MAX。 */
    uint16_t ch[16];            /* 输出：最近有效帧的原始通道值。 */
    uint8_t sw_mode;            /* 输出：SB 当前原始档位，低/中/高 = 0/1/2。 */
    uint8_t sw_wheel;           /* 输出：SC 当前原始档位，低/中/高 = 0/1/2。 */
    uint8_t sw_zero;            /* 输出：SA 当前档位 0/1。 */
    uint8_t estop;              /* 输出：CH9 按下状态，按 ON/OFF 阈值滞回。 */
    float stride_cmd;          /* 输出：在线时摇杆请求步长 m，离线为 0。 */
    uint32_t zero_count;        /* 输出：已下发零位请求次数。 */
    uint32_t zero_reject;       /* 输出：因前置条件不满足而作废的拨动次数。 */
} rc_debug_t;

extern volatile rc_debug_t g_rc;
extern const sim_vars_t g_rc_vars;

/* app_rc_init：在电机初始化后、控制定时器启动前复位遥控状态并启动接收。 */
void app_rc_init(void);

/* app_rc_tick：消费最新帧，更新模式、步长、急停及一次性失控保护。 */
void app_rc_tick(void);

#endif
