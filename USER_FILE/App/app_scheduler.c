#include "app_scheduler.h"
#include "app_config.h"
#include "app_ctrl.h"
#include "app_motorQZB.h"
#include "app_motorSHS.h"
#include "telemetry.h"
#include "app_uart_bench.h"

/* 仅启动期、CAN 硬件启动前调用一次。重复调用会清空电机状态及接收缓存，
 * 并重新挂起轮电机清错；运行期间不得重新调用。 */
void app_can_attach(void)
{
    app_motorSHS_init();
#if APP_WHEEL_ENABLE
    app_motorQZB_init();
#endif
}

void task_init(void)
{
    app_ctrl_init();
    app_uart_bench_init();
    app_ctrl_start();
}
/* Main is the only RTT writer. Control tasks run in TIM6. */
void task_run(void)
{
    telemetry_drain();
    app_uart_bench_service();
}
