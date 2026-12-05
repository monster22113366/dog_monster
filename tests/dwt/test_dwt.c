#include "stm32h7xx.h"
#include "bsp_dwt.h"
#include "bsp_tim.h"
#include "app_ctrl.h"
#include "app_legs_next.h"
#include "telemetry.h"
#include "app_scheduler.h"
#include <string.h>
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>

uint32_t SystemCoreClock;
struct mock_coredebug mock_coredebug;
struct mock_dwt mock_dwt;
static bool stall, deny_trace, deny_unlock;
static uint32_t imu_cycles, imu_calls, rc_calls;
#if APP_TELEMETRY_ENABLE
static uint32_t sampled_exec;
static uint32_t sample_charge;
#endif
static void (*timer_callback)(void);
static int timer_result;

void mock_sync(void) {
    if (deny_trace)
        CoreDebug->DEMCR &= ~CoreDebug_DEMCR_TRCENA_Msk;
    if (DWT->LAR == 0xC5ACCE55u && !deny_unlock)
        DWT->LSR &= ~2u;
    if (DWT->LSR & 2u)
        DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk;
}

void mock_nop(void) {
    if (!stall && (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk))
        ++DWT->CYCCNT;
}

int bsp_ctrl_timer_start(void (*cb)(void)) {
    timer_callback = cb;
    return timer_result;
}

void app_imu_init(void) {}
void app_rc_init(void) {}
void app_legs_init(void) {}
void app_chassis_init(void) {}
#if APP_TELEMETRY_ENABLE
void telemetry_init(bsp_dwt_status_t status) { (void)status; }
void telemetry_clock_tick(void) {}
#endif
static char order[8];
static unsigned order_size;
static bool record_order;
static void ran(char name) {
    if (record_order) {
        assert(order_size < sizeof(order)-1);
        order[order_size++] = name;
        order[order_size] = 0;
    }
}
int app_motorQZB_init(void) { return 1; }
void app_motorSHS_init(void) {}
void app_imu_tick(void) { ran('I'); ++imu_calls; DWT->CYCCNT += imu_cycles; }
void app_rc_tick(void) { ran('R'); ++rc_calls; DWT->CYCCNT += 100u; }
void app_legs_tick(void) { ran('L'); }
void app_chassis_tick(void) { ran('C'); }
void app_motorSHS_tick(void) { ran('S'); }
void app_motorQZB_tick(void) { ran('Q'); }
#if APP_TELEMETRY_ENABLE
void telemetry_drain(void) {}
void telemetry_sample_task(app_ctrl_task_t owner) {
    if (owner == APP_TASK_PREVIOUS_CYCLE) sampled_exec = g_ctrl.exec_us;
    DWT->CYCCNT += sample_charge;
}
#endif

static void test_counter(void) {
    assert(bsp_dwt_init() == BSP_DWT_NO_CLOCK);
    assert(bsp_dwt_cycles_to_us(1u) == UINT32_MAX);
    SystemCoreClock = 123456789u;
    deny_trace = true;
    assert(bsp_dwt_init() == BSP_DWT_TRACE_DISABLED);
    deny_trace = false;
    DWT->CTRL = DWT_CTRL_NOCYCCNT_Msk;
    assert(bsp_dwt_init() == BSP_DWT_NO_CYCCNT);
    DWT->CTRL = 0x40000000u;
    DWT->LSR = 3u;
    deny_unlock = true;
    assert(bsp_dwt_init() == BSP_DWT_ENABLE_FAILED);
    deny_unlock = false;
    stall = true;
    assert(bsp_dwt_init() == BSP_DWT_STALLED);
    assert(bsp_dwt_clock_hz() == 0u);
    stall = false;
    DWT->CYCCNT = 12345u;
    assert(bsp_dwt_init() == BSP_DWT_READY);
    assert(bsp_dwt_now() > 12345u);
    DWT->LAR = 0u;
    uint32_t before = bsp_dwt_now();
    assert(bsp_dwt_init() == BSP_DWT_READY && bsp_dwt_now() > before);
    assert(DWT->LAR == 0u && DWT->CTRL == 0x40000001u);
    assert(bsp_dwt_clock_hz() == SystemCoreClock);
    assert(bsp_dwt_elapsed_cycles(UINT32_MAX - 2u, 4u) == 7u);
    assert(bsp_dwt_cycles_to_us(UINT32_MAX) == 34789235u);
    SystemCoreClock = 1u;
    assert(bsp_dwt_init() == BSP_DWT_READY);
    assert(bsp_dwt_cycles_to_us(UINT32_MAX) == UINT32_MAX);
}

static void test_control(void) {
    SystemCoreClock = 100000000u;
    app_ctrl_init();
    app_ctrl_start();
    assert(timer_callback == app_ctrl_tick && !g_ctrl.start_err);
    DWT->CYCCNT = UINT32_MAX - 10u;
    imu_cycles = 199999u;
    timer_callback();
    imu_cycles = 200000u;
    timer_callback();
    assert(g_ctrl.exec_us == 1999u && g_ctrl.overrun_count == 0u);
    imu_cycles++;
    timer_callback();
    assert(g_ctrl.exec_us == 2000u && g_ctrl.overrun_count == 0u);
    imu_cycles = 6553600u;
    timer_callback();
    assert(g_ctrl.exec_us == 2000u && g_ctrl.overrun_count == 1u);
    assert(g_ctrl.task_us[0] == UINT16_MAX && g_ctrl.task_max_us[0] == UINT16_MAX);
    g_ctrl.tick_count = UINT16_MAX;
    g_ctrl.overrun_count = UINT16_MAX;
    imu_cycles = 0u;
    timer_callback(); /* RC every fifth tick */
    assert(g_ctrl.exec_us == 65536u && g_ctrl.exec_max_us == 65536u);
    assert(g_ctrl.overrun_count == 65536u && g_ctrl.tick_count == 65536u);
#if APP_TELEMETRY_ENABLE
    assert(sampled_exec == 65536u);
#endif
    assert(imu_calls == 5u && rc_calls == 1u && g_ctrl.task_us[1] == 1u);
    timer_callback();
    assert(g_ctrl.task_us[1] == 0u && g_ctrl.task_max_us[1] == 1u);

    SystemCoreClock = 123456789u;
    app_ctrl_init();
    imu_cycles = 246913u;
    timer_callback();
    ++imu_cycles;
    timer_callback();
    assert(g_ctrl.overrun_count == 0u);
    timer_callback();
    assert(g_ctrl.overrun_count == 1u);
    g_ctrl.overrun_count = UINT32_MAX;
    timer_callback();
    assert(g_ctrl.overrun_count == UINT32_MAX);

    SystemCoreClock = 100000000u;
    app_ctrl_init();
    imu_cycles = 1000u;
#if APP_TELEMETRY_ENABLE
    sample_charge = 100u;
#endif
    timer_callback();
    timer_callback();
    timer_callback();
    assert(g_ctrl.task_us[0] == 10u);
#if APP_TELEMETRY_ENABLE
    /* Previous Ctrl hook + business hooks + tail System hook all fall inside. */
    assert(g_ctrl.exec_us == 15u + 2u*APP_WHEEL_ENABLE && sampled_exec == g_ctrl.exec_us);
    sample_charge = 0u;
#else
    assert(g_ctrl.exec_us == 10u);
#endif
}

static void test_schedule(void) {
    app_ctrl_init();
    imu_calls = rc_calls = 0;
    record_order = true;
    for (unsigned tick = 1; tick <= 500; ++tick) {
        order[0] = 0;
        order_size = 0;
        task_run();
        assert(!order_size);
        timer_callback();
        const char *expected = APP_WHEEL_ENABLE ?
            (tick%5 == 0 ? "IRLCSQ" : "ILCSQ") : (tick%5 == 0 ? "IRLS" : "ILS");
        assert(strcmp(order,expected) == 0);
    }
    assert(imu_calls == 500 && rc_calls == 100 && app_ctrl_ms() == 1000u);
    record_order = false;
}

static void test_failed_timing(void) {
    stall = true;
    app_ctrl_init();
    timer_callback = NULL;
    app_ctrl_start();
    assert(timer_callback == app_ctrl_tick && !g_ctrl.start_err);
    uint32_t previous_calls = imu_calls;
    timer_callback();
    assert(imu_calls == previous_calls + 1u && g_ctrl.tick_count == 1u);
    assert(g_ctrl.ms == 2u && app_ctrl_ms() == 2u);
#if APP_TELEMETRY_ENABLE
    timer_callback();
    assert(sampled_exec == UINT32_MAX);
#endif
    assert(g_ctrl.exec_us == UINT32_MAX && g_ctrl.exec_max_us == UINT32_MAX);
    assert(g_ctrl.overrun_count == UINT32_MAX);
    for (unsigned i = 0; i < APP_CTRL_TASK_NUM; ++i) {
        assert(g_ctrl.task_us[i] == UINT16_MAX && g_ctrl.task_max_us[i] == UINT16_MAX);
    }
    timer_result = -1;
    app_ctrl_start();
    assert(g_ctrl.start_err == 1u);
}

int main(void) {
    test_counter();
    test_control();
    test_schedule();
    test_failed_timing();
    puts("PASS: DWT initialization, wrap, conversion, control deadlines, task saturation and failure handling");
}

void app_legs_next_tick_entry(int ok, uint32_t now, uint32_t tick) { (void)ok; (void)now; (void)tick; }
