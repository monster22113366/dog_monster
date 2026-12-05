/*
 * 本文件属于 App 应用层，组织 TIM6 驱动的 500 Hz 控制链。
 * 依赖 Bsp 定时器接口及 IMU、遥控、整机、电机任务，不直接访问硬件。
 * 各任务只在 TIM6 中断中执行；初始化中的硬件延时在启动定时器前完成。
 */
#include "app_ctrl.h"
#include "app_imu.h"
#include "app_rc.h"
#include "app_legs.h"
#if APP_LEGS_NEXT
#include "app_legs_next.h"
#endif
#include "app_chassis.h"
#include "app_motorSHS.h"
#include "app_motorQZB.h"
#include "bsp_dwt.h"
#include "telemetry.h"
#include "bsp_tim.h"
#include <stdbool.h>
#include <string.h>

typedef struct {
    void (*task)(void);
    uint8_t div;
} ctrl_task_t;

_Static_assert(APP_CTRL_PERIOD_MS == 2u, "telemetry owner rates require the 500 Hz control scheduler");
static const ctrl_task_t tasks[] = {
#define CTRL_TASK(name, callback, div) {callback, div},
#include "app_ctrl_tasks.def"
#undef CTRL_TASK
};
_Static_assert(sizeof(tasks) / sizeof(tasks[0]) == APP_CTRL_TASK_NUM,
               "tasks must match APP_CTRL_TASK_NUM");
static uint8_t s_div_count[sizeof(tasks) / sizeof(tasks[0])];
static volatile uint32_t app_ctrl_ms_cnt;
volatile ctrl_debug_t g_ctrl;
static bsp_dwt_status_t s_ctrl_dwt_status;
static uint32_t s_ctrl_period_cycles, s_previous_cycles;
static bool s_completed;

static uint16_t saturate_u16(uint32_t value) {
    return value > UINT16_MAX ? UINT16_MAX : (uint16_t)value;
}

/* app_ctrl_init：先复位时间，再保留各模块原有初始化语义，最后初始化遥测。 */
void app_ctrl_init(void) {
    app_ctrl_ms_cnt = 0u;
    s_completed = false;
    memset((void *)&g_ctrl, 0, sizeof(g_ctrl));
    memset(s_div_count, 0, sizeof(s_div_count));
    s_ctrl_dwt_status = bsp_dwt_init();
    s_ctrl_period_cycles = (uint32_t)((uint64_t)bsp_dwt_clock_hz() * APP_CTRL_PERIOD_MS / 1000u);
    /* 失败时把耗时/超时字段标为无效。控制拍号与时基照常推进。 */
    if (s_ctrl_dwt_status != BSP_DWT_READY) {
        g_ctrl.exec_us = UINT32_MAX;
        g_ctrl.exec_max_us = UINT32_MAX;
        g_ctrl.overrun_count = UINT32_MAX;
        for (unsigned i = 0; i < APP_CTRL_TASK_NUM; ++i) {
            g_ctrl.task_us[i] = UINT16_MAX;
            g_ctrl.task_max_us[i] = UINT16_MAX;
        }
    }
    app_imu_init();
    app_legs_init();
#if APP_WHEEL_ENABLE
    app_chassis_init();
#endif
    /* 腿/轮电机已在 app_can_attach() 中于 CAN 启动前初始化，这里不得重复。 */
    app_rc_init();
    telemetry_init(s_ctrl_dwt_status);
}

/* app_ctrl_start：登记控制入口，仅由初始化流程调用一次。 */
void app_ctrl_start(void) {
    g_ctrl.start_err = bsp_ctrl_timer_start(app_ctrl_tick) != 0;
}

/* The next entry publishes the preceding completed interval before touching its task
 * times or tick number. Both tail sampling and the previous statistics publication
 * fall between DWT reads. Exception/HAL entry, final cycle store and return do not. */
void app_ctrl_tick(void) {
    const bool timed = s_ctrl_dwt_status == BSP_DWT_READY;
    const uint32_t t0 = timed ? bsp_dwt_now() : 0u;
#if APP_LEGS_NEXT
    app_legs_next_tick_entry(timed,t0,g_ctrl.tick_count);
#endif
    telemetry_clock_tick();
    if (s_completed) {
        if (timed) {
            const uint32_t cycles = s_previous_cycles;
            g_ctrl.exec_us = bsp_dwt_cycles_to_us(cycles);
            if (g_ctrl.exec_us > g_ctrl.exec_max_us)
                g_ctrl.exec_max_us = g_ctrl.exec_us;
            if (cycles > s_ctrl_period_cycles && g_ctrl.overrun_count < UINT32_MAX)
                g_ctrl.overrun_count++;
        }
        telemetry_sample_task(APP_TASK_PREVIOUS_CYCLE);
    }
    for (uint32_t i = 0u; i < sizeof(tasks) / sizeof(tasks[0]); i++) {
        s_div_count[i]++;
        if (s_div_count[i] >= tasks[i].div) {
            s_div_count[i] = 0u;
            const uint32_t task_t0 = timed ? bsp_dwt_now() : 0u;
            tasks[i].task();
            if (timed) {
                const uint32_t cycles = bsp_dwt_elapsed_cycles(task_t0, bsp_dwt_now());
                const uint16_t us = saturate_u16(bsp_dwt_cycles_to_us(cycles));
                g_ctrl.task_us[i] = us;
                if (us > g_ctrl.task_max_us[i])
                    g_ctrl.task_max_us[i] = us;
            }
            telemetry_sample_task((app_ctrl_task_t)i);
        } else if (timed) {
            g_ctrl.task_us[i] = 0u;
        }
    }
    g_ctrl.tick_count++;
    app_ctrl_ms_cnt += APP_CTRL_PERIOD_MS;
    g_ctrl.ms = app_ctrl_ms_cnt;
    telemetry_sample_task(APP_TASK_CYCLE_END);
    s_completed = true;
    if (timed) s_previous_cycles = bsp_dwt_elapsed_cycles(t0, bsp_dwt_now());
}

/* app_ctrl_ms：对齐的 uint32_t 仅作一次 volatile 读取，不屏蔽中断。 */
uint32_t app_ctrl_ms(void) {
    return app_ctrl_ms_cnt;
}
