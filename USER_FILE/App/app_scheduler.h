/* Startup and bounded Main service. Control schedule: app_ctrl_tasks.def. */
#ifndef APP_SCHEDULER_H
#define APP_SCHEDULER_H
#ifdef __cplusplus
extern "C" {
#endif

/* CAN 启动前登记全部协议适配；仅调用一次，重复调用会清状态。 */
void app_can_attach(void);
void task_init(void);
void task_run(void);

#ifdef __cplusplus
}
#endif

#endif //APP_SCHEDULER_H