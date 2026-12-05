#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#ifndef APP_LEGS_NEXT
#define APP_LEGS_NEXT 0
#endif
_Static_assert(APP_LEGS_NEXT == 0 || APP_LEGS_NEXT == 1, "invalid APP_LEGS_NEXT");

/* 硬件和遥控安全配置；编译参数可覆盖。 */
#ifndef APP_WHEEL_ENABLE
#define APP_WHEEL_ENABLE 0u
#endif
/* 关闭时仅保留控制链自身的 DWT 性能统计。 */
#ifndef APP_TELEMETRY_ENABLE
#define APP_TELEMETRY_ENABLE 1u
#endif
/* Independent UART7 link test; rate counts complete wire bytes, 0 = saturation. */
#ifndef APP_UART_BENCH_ENABLE
#define APP_UART_BENCH_ENABLE 0u
#endif
#ifndef APP_UART_BENCH_RATE
#define APP_UART_BENCH_RATE 60000u
#endif
_Static_assert(APP_UART_BENCH_ENABLE == 0 || APP_UART_BENCH_ENABLE == 1, "invalid APP_UART_BENCH_ENABLE");
_Static_assert(APP_UART_BENCH_RATE == 0 || APP_UART_BENCH_RATE == 60000 ||
               APP_UART_BENCH_RATE == 100000, "invalid APP_UART_BENCH_RATE");

#ifndef APP_RC_ENABLE_DEFAULT
#define APP_RC_ENABLE_DEFAULT 1u
#endif
/* 仅限轮子悬空的台架：1 绕过腿 PASSIVE 时强制底盘 OFF 的联锁。 */
#ifndef APP_CHASSIS_IGNORE_LEGS
#define APP_CHASSIS_IGNORE_LEGS 0u
#endif

_Static_assert(APP_TELEMETRY_ENABLE == 0 || APP_TELEMETRY_ENABLE == 1, "invalid APP_TELEMETRY_ENABLE");
_Static_assert(APP_WHEEL_ENABLE == 0 || APP_WHEEL_ENABLE == 1, "invalid APP_WHEEL_ENABLE");
_Static_assert(APP_RC_ENABLE_DEFAULT == 0 || APP_RC_ENABLE_DEFAULT == 1, "invalid APP_RC_ENABLE_DEFAULT");
_Static_assert(APP_CHASSIS_IGNORE_LEGS == 0 || APP_CHASSIS_IGNORE_LEGS == 1, "invalid APP_CHASSIS_IGNORE_LEGS");
#endif
