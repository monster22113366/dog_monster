#ifndef APP_UART_BENCH_H
#define APP_UART_BENCH_H
#include "app_config.h"

#if APP_UART_BENCH_ENABLE
#include <stdint.h>
typedef struct {
    int init_result;
    uint32_t target_Bps, clock_hz, due_frames, generated_frames, skipped_frames, next_seq;
    uint32_t service_calls, service_last_cycles, service_max_cycles;
    uint64_t service_total_cycles;
} app_uart_bench_stats_t;
extern volatile app_uart_bench_stats_t g_uart_bench;
void app_uart_bench_init(void);
void app_uart_bench_service(void);
#else
#define app_uart_bench_init() ((void)0)
#define app_uart_bench_service() ((void)0)
#endif
#endif
