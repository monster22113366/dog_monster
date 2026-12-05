#include "app_legs_next.h"
/* Exercise production generator, scheduler hooks, queues, encoder and SEGGER's C ring. */
#include "telemetry_generated.h"
#include "telemetry_wire.h"
#include "telemetry_system.h"
#include "SEGGER_RTT.h"
#include "app_ctrl.h"
#include "app_imu.h"
#include "app_rc.h"
#include "app_legs.h"
#include "app_chassis.h"
#include "app_motorSHS.h"
#include <assert.h>
#include <stdio.h>

AppNextDebug g_next_ctrl;
AppShsDriveTrace g_shs_drive_trace;
volatile ctrl_debug_t g_ctrl;
volatile imu_debug_t g_imu;
volatile rc_debug_t g_rc;
volatile legs_debug_t g_legs;
volatile chassis_debug_t g_chassis;
volatile app_motorSHS_state_t g_motorSHS[8];
volatile uint8_t g_motorSHS_kill, g_motorQZB_kill;
volatile app_motorQZB_t g_motorQZB[4];
uint32_t mock_primask;
static uint32_t cycles = UINT32_MAX - 10u, hz = 100000000u;
uint32_t bsp_dwt_now(void) { return cycles; }
uint32_t bsp_dwt_clock_hz(void) { return hz; }
float app_legs_trot_phase(uint8_t leg) { return leg * 0.25f; }

/* The host linker reserves _edata. The test build maps it to fixture_edata. */
__asm__(".pushsection .rodata\n.global g_pfnVectors,_sidata,_sdata,fixture_edata\n"
        "g_pfnVectors: .ascii \"R06!\"\n_sidata:\n_sdata:\nfixture_edata:\n.popsection\n");

static void sample_imu(void) {
    for (unsigned i = 0; i < 10; ++i)
        telemetry_sample_task(APP_TASK_IMU);
}
static uint8_t ring_bytes[BUFFER_SIZE_UP];
static unsigned read_ring(void) {
    return SEGGER_RTT_ReadUpBuffer(0, ring_bytes, sizeof(ring_bytes));
}

int main(int argc, char **argv) {
    assert(argc == 2);
    assert(telemetry_crc16((const uint8_t *)"123456789",9) == 0x29b1u);
    if (strcmp(argv[1], "invalid") == 0) hz = 0;
    telemetry_init(hz ? BSP_DWT_READY : BSP_DWT_STALLED);
    mock_primask = 1;
    cycles += 300u;
    telemetry_clock_tick();
    assert(mock_primask == 1);
    mock_primask = 0;
    g_imu.roll = -1.5f;
    g_imu.init_err = -3;
    for (unsigned slot = 0; slot < TELEMETRY_GROUP_COUNT; ++slot) {
        if (!telemetry_rate[slot]) continue;
        telemetry_values_t values;
        uint8_t payload[TELEMETRY_FRAME_MAX];
        memset(payload,0x77,sizeof(payload));
        telemetry_snapshot(slot,&values);
        assert(telemetry_encode(slot,&values,payload) == telemetry_payload_size[slot]);
        assert(payload[telemetry_payload_size[slot]] == 0x77);
    }
    if (strcmp(argv[1],"registry") == 0) {
        sample_imu();
        telemetry_drain();
        unsigned n = read_ring();
        assert(fwrite(ring_bytes,n,1,stdout) == 1);
        return 0;
    }
    for (unsigned i = 0; i < 9; ++i) sample_imu();
    assert(telemetry_system.attempts[1] == 9 && telemetry_system.queue_drop[1] == 1);
    assert(telemetry_system.queue_peak[1] == 8);
    telemetry_drain();
    unsigned first_frames = 2u;
    assert(read_ring() == first_frames * (20u + telemetry_payload_size[1]));
    assert(fwrite(ring_bytes, 20u + telemetry_payload_size[1], 1, stdout) == 1);
    assert(SEGGER_RTT_WriteSkipNoLock(0,ring_bytes,sizeof(ring_bytes) - 1u) == 1);
    telemetry_drain();
    assert(telemetry_system.rtt_drop[1] == first_frames);
    assert(read_ring() == sizeof(ring_bytes) - 1u);
    for (unsigned i = 0; i < 8; ++i) telemetry_drain();
    read_ring();
    sample_imu();
    telemetry_drain();
    assert(read_ring() == 20u + telemetry_payload_size[1]);
    assert(ring_bytes[6] == 9 && telemetry_system.sent[1] == 9u - first_frames);
#if APP_WHEEL_ENABLE
    g_motorQZB[3].fb.vel = 4.5f;
    for (unsigned i = 0; i < 10; ++i) telemetry_sample_task(APP_TASK_MOTOR_QZB);
    g_motorQZB[3].fb.vel = -9.0f;
    sample_imu();
    for (unsigned i = 0; i < 70; ++i) telemetry_sample_task(APP_TASK_MOTOR_QZB);
    assert(telemetry_system.queue_drop[6] == 1 && telemetry_system.queue_peak[6] == 8);
    telemetry_drain();
    unsigned n = read_ring();
    assert(n == 40u + telemetry_payload_size[6] + telemetry_payload_size[1]);
    assert(ring_bytes[3] == 6 && ring_bytes[20u+telemetry_payload_size[6]+3u] == 1);
    assert(fwrite(ring_bytes,20u + telemetry_payload_size[6],1,stdout) == 1);
    for (unsigned i = 0; i < 3; ++i) { telemetry_drain(); read_ring(); }
#endif
    /* Accumulate over 100 hardware wraps, keeping every update sub-wrap. */
    for (unsigned i = 0; i < 202; ++i) {
        cycles += UINT32_C(0x80000000);
        telemetry_clock_tick();
    }
    for (unsigned i = 0; i < 500; ++i) telemetry_sample_task(APP_TASK_CYCLE_END);
    telemetry_drain();
    unsigned nsys = read_ring();
    assert(nsys == 20u + telemetry_payload_size[0]);
    assert(fwrite(ring_bytes,nsys,1,stdout) == 1);
    assert(!mock_primask);
}
