#ifndef TELEMETRY_H
#define TELEMETRY_H
#include "app_config.h"

#include "app_ctrl.h"
#if APP_TELEMETRY_ENABLE
#include "bsp_dwt.h"

void telemetry_init(bsp_dwt_status_t status);
void telemetry_clock_tick(void); /* TIM6, every 2 ms, even if no groups are due. */
void telemetry_sample_task(app_ctrl_task_t task);
void telemetry_drain(void); /* Main only, at most two complete frames. */
#else
#define telemetry_init(status) ((void)0)
#define telemetry_clock_tick() ((void)0)
#define telemetry_sample_task(task) ((void)0)
#define telemetry_drain() ((void)0)
#endif
#endif
