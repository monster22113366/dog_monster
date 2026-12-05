#include "app_uart_bench.h"
#if APP_UART_BENCH_ENABLE
#include "app_ctrl.h"
#include "bsp_uart.h"
#include "bsp_time.h"
#include "bsp_critical.h"
#include "bsp_dwt.h"
#include <string.h>

enum { FRAME_BYTES = 200, METRIC_WORDS = 19, PAYLOAD_BYTES = FRAME_BYTES - 12 - 4*METRIC_WORDS,
       MAX_FRAMES_PER_PASS = 2 };
_Static_assert(PAYLOAD_BYTES > 0 && FRAME_BYTES <= BSP_UART_TX_CAPACITY, "benchmark frame capacity");
volatile app_uart_bench_stats_t g_uart_bench;
static uint8_t bench_frame[FRAME_BYTES];
#if APP_UART_BENCH_RATE
static uint32_t last_ms, credit; /* 1/1000 byte units. */
#endif

static void put_u32(uint8_t **p, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) {
        *(*p)++ = (uint8_t)value;
        value >>= 8;
    }
}

static uint16_t crc16(const uint8_t *p, size_t size)
{
    static const uint16_t nibble[16] = {
        0x0000,0x1021,0x2042,0x3063,0x4084,0x50a5,0x60c6,0x70e7,
        0x8108,0x9129,0xa14a,0xb16b,0xc18c,0xd1ad,0xe1ce,0xf1ef
    };
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)p[i] << 8;
        crc = (uint16_t)((crc << 4) ^ nibble[crc >> 12]);
        crc = (uint16_t)((crc << 4) ^ nibble[crc >> 12]);
    }
    return crc;
}

static void make_frame(uint32_t now, const bsp_uart_stats_t *s)
{
    uint32_t seq = g_uart_bench.next_seq;
    uint8_t *p = bench_frame;
    memcpy(p,"U7B1",4);
    p += 4;
    put_u32(&p,seq);
    *p++ = PAYLOAD_BYTES;
    *p++ = PAYLOAD_BYTES >> 8;
    uint32_t key = bsp_critical_enter();
    uint32_t tick = g_ctrl.tick_count, exec = g_ctrl.exec_us;
    uint32_t maximum = g_ctrl.exec_max_us, overruns = g_ctrl.overrun_count;
    bsp_critical_leave(key);
    const uint32_t metrics[METRIC_WORDS] = {
        now, APP_UART_BENCH_RATE, g_uart_bench.due_frames, g_uart_bench.generated_frames, g_uart_bench.skipped_frames,
        s->enqueued_bytes, s->completed_bytes, s->errors, s->dropped_bytes,
        tick, exec, maximum, overruns, g_uart_bench.clock_hz,
        g_uart_bench.service_calls, g_uart_bench.service_last_cycles, g_uart_bench.service_max_cycles,
        (uint32_t)g_uart_bench.service_total_cycles, (uint32_t)(g_uart_bench.service_total_cycles >> 32)
    };
    for (unsigned i = 0; i < METRIC_WORDS; ++i) put_u32(&p,metrics[i]);
    for (unsigned i = 0; i < PAYLOAD_BYTES; ++i) *p++ = (uint8_t)(seq + (seq >> 8) + 29u*i);
    uint16_t crc = crc16(bench_frame+4, FRAME_BYTES-6);
    *p++ = (uint8_t)crc;
    *p = (uint8_t)(crc >> 8);
}

void app_uart_bench_init(void)
{
    g_uart_bench.target_Bps = APP_UART_BENCH_RATE;
    g_uart_bench.clock_hz = bsp_dwt_clock_hz();
    if (!g_uart_bench.clock_hz) {
        g_uart_bench.service_last_cycles = UINT32_MAX;
        g_uart_bench.service_max_cycles = UINT32_MAX;
    }
#if APP_UART_BENCH_RATE
    last_ms = bsp_millis();
#endif
    g_uart_bench.init_result = bsp_uart_init(BSP_UART_MASK(BSP_UART_PORT7));
}

void app_uart_bench_service(void)
{
    if (g_uart_bench.init_result) return;
    uint32_t start = g_uart_bench.clock_hz ? bsp_dwt_now() : 0u;
    bsp_uart_service();
    if (g_uart_bench.clock_hz) {
        uint32_t elapsed = bsp_dwt_elapsed_cycles(start,bsp_dwt_now());
        g_uart_bench.service_last_cycles = elapsed;
        g_uart_bench.service_total_cycles += elapsed;
        if (elapsed > g_uart_bench.service_max_cycles) g_uart_bench.service_max_cycles = elapsed;
    }
    g_uart_bench.service_calls++;
    const bsp_uart_stats_t *s = bsp_uart_stats(BSP_UART_PORT7);
    if (s->state != BSP_UART_IDLE && s->state != BSP_UART_ACTIVE) return;
    uint32_t now = bsp_millis();
    unsigned budget = MAX_FRAMES_PER_PASS;
#if APP_UART_BENCH_RATE
    uint32_t delta_ms = now - last_ms;
    if (!delta_ms) return;
    last_ms = now;
    uint64_t available = credit + (uint64_t)delta_ms * APP_UART_BENCH_RATE;
    uint32_t due = (uint32_t)(available / (FRAME_BYTES * 1000u));
    credit = (uint32_t)(available % (FRAME_BYTES * 1000u));
    g_uart_bench.due_frames += due;
    if (due > budget) g_uart_bench.skipped_frames += due - budget;
    else budget = due;
#endif
    for (unsigned i = 0; i < budget; ++i) {
#if !APP_UART_BENCH_RATE
        if (BSP_UART_TX_CAPACITY - s->queued_bytes < FRAME_BYTES) break;
        g_uart_bench.due_frames++;
#endif
        g_uart_bench.generated_frames++;
        make_frame(now,s);
        if (bsp_uart_send(BSP_UART_PORT7,bench_frame,FRAME_BYTES) == 1)
            g_uart_bench.next_seq++;
        else
            g_uart_bench.skipped_frames++;
    }
}
#endif
