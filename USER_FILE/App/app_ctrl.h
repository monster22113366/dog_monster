/*
 * 本文件属于 App 应用层，声明 TIM6 控制链入口与统一控制时基。
 * 初始化在主循环启动前完成，tick 在中断中执行。
 */
#ifndef APP_CTRL_H
#define APP_CTRL_H

#include <stdint.h>

#ifndef APP_CTRL_PERIOD_MS
#define APP_CTRL_PERIOD_MS 2u
#endif

/* 任务数由 app_ctrl.c 按任务表 sizeof 静态校验。 */
#include "app_config.h"
typedef enum {
#define CTRL_TASK(name, callback, div) APP_TASK_##name,
#include "app_ctrl_tasks.def"
#undef CTRL_TASK
    APP_CTRL_TASK_NUM,
    APP_TASK_PREVIOUS_CYCLE, APP_TASK_CYCLE_END
} app_ctrl_task_t;

enum {
#define CTRL_TASK(name, callback, div) APP_DIV_##name = div,
#include "app_ctrl_tasks.def"
#undef CTRL_TASK
    APP_CTRL_HZ = 1000u / APP_CTRL_PERIOD_MS
};

/* s_ctrl_dwt_status 可在 ELF 中查看。DWT 初始化失败时，耗时/超时字段
 * 均为各自类型最大值，tick_count、ms 和 start_err 仍按原语义更新。 */
typedef struct {
    uint8_t start_err;          /* 输出：1 = 定时器启动失败。 */
    uint32_t exec_us;           /* 输出：上一已完成拍的控制函数测量区间，单位 us，向下取整。 */
    uint32_t exec_max_us;       /* 输出：控制链历史最大耗时 us。 */
    volatile uint16_t task_us[APP_CTRL_TASK_NUM];     /* 输出：各任务耗时 us，未到期为 0，超出 65535 饱和。 */
    volatile uint16_t task_max_us[APP_CTRL_TASK_NUM]; /* 输出：各任务历史最大耗时 us。 */
    uint32_t overrun_count;     /* 输出：耗时严格超过周期的拍数，按内核周期比较，饱和累计。 */
    uint32_t tick_count;        /* 输出：已完成控制拍数。 */
    uint32_t ms;                /* 输出：控制节拍 ms，与 app_ctrl_ms 同值。 */
} ctrl_debug_t;

extern volatile ctrl_debug_t g_ctrl;

/* app_ctrl_init：定时器启动前初始化 DWT、控制状态、IMU、整机、底盘与遥控。 */
void app_ctrl_init(void);

/* app_ctrl_start：启动 TIM6 控制链，结果写入 g_ctrl.start_err。 */
void app_ctrl_start(void);

/* app_ctrl_tick：在 TIM6 中断中按任务表分频执行，并更新控制时基及统计。 */
void app_ctrl_tick(void);

/* app_ctrl_ms：无锁读取 32 位控制节拍 ms；被中断打断时允许返回最多晚 2 ms 的值。 */
uint32_t app_ctrl_ms(void);

#endif
