#include "telemetry_generated.h"
#include "telemetry_wire.h"
#include "SEGGER_RTT.h"
#include "telemetry_system.h"
#include <stdatomic.h>

typedef struct {
    uint64_t timestamp;
    uint32_t seq;
    uint8_t group;
    telemetry_values_t values;
} sample_t;

/* TIM6 publishes head, Main releases tail only after encoding the snapshot. */
enum { QUEUE_CAPACITY = 8 };
_Static_assert(ATOMIC_INT_LOCK_FREE == 2, "SPSC counters must be lock-free");
static sample_t isr_slots[QUEUE_CAPACITY];
static atomic_uint head, tail;
static uint16_t phase[TELEMETRY_GROUP_COUNT];
static uint32_t last_cycle, clock_hz;
static uint64_t total_cycles;
static uint8_t frame[TELEMETRY_FRAME_MAX];
volatile telemetry_system_t telemetry_system;
_Static_assert(offsetof(telemetry_system_t, attempts) == 0, "SWD watermark offset");

/* Hash the initialized flash load image once, before TIM6 starts. The host checks
 * the identical physical PT_LOAD intervals from the supplied ELF. */
extern const uint8_t g_pfnVectors[], _sidata[], _sdata[], _edata[];
static uint32_t firmware_crc(void) {
    uintptr_t end = (uintptr_t)_sidata + ((uintptr_t)_edata - (uintptr_t)_sdata);
    uint32_t crc = UINT32_MAX;
    for (uintptr_t addr = (uintptr_t)g_pfnVectors; addr < end; ++addr) {
        crc ^= *(const uint8_t *)addr;
        for (unsigned i = 0; i < 8; ++i)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0u);
    }
    return ~crc;
}

void telemetry_init(bsp_dwt_status_t status) {
    SEGGER_RTT_Init();
    telemetry_system.up_free = (uint16_t)SEGGER_RTT_GetAvailWriteSpace(0);
    telemetry_system.version = 1u;
    telemetry_system.schema_tag = TELEMETRY_SCHEMA_TAG;
    telemetry_system.firmware_crc = firmware_crc();
    telemetry_system.dwt_status = status;
    clock_hz = bsp_dwt_clock_hz();
    telemetry_system.clock_hz = clock_hz;
    if (clock_hz) last_cycle = bsp_dwt_now();
}

/* After startup only TIM6 extends CYCCNT. Main reads the published slot. */
static uint64_t clock_cycles(void) {
    uint32_t now = bsp_dwt_now();
    total_cycles += bsp_dwt_elapsed_cycles(last_cycle, now);
    last_cycle = now;
    return total_cycles;
}
void telemetry_clock_tick(void) {
    if (clock_hz) (void)clock_cycles();
}

static void snapshot(uint8_t id) {
    uint32_t seq = telemetry_system.attempts[id]++;
    unsigned write = atomic_load_explicit(&head, memory_order_relaxed);
    unsigned depth = write - atomic_load_explicit(&tail, memory_order_acquire);
    if (depth == QUEUE_CAPACITY) {
        telemetry_system.queue_drop[id]++;
        return;
    }
    sample_t *s = &isr_slots[write % QUEUE_CAPACITY];
    s->group = id;
    s->seq = seq;
    s->timestamp = clock_hz ? clock_cycles() : UINT64_MAX;
    if (depth + 1u > telemetry_system.queue_peak[id])
        telemetry_system.queue_peak[id] = (uint8_t)(depth + 1u);
    if (id == TELEMETRY_SYSTEM) telemetry_system.isr_pending = (uint8_t)depth;
    telemetry_snapshot(id, &s->values);
    atomic_store_explicit(&head, write + 1u, memory_order_release);
}

void telemetry_sample_group(uint8_t id) {
    uint32_t start = clock_hz ? bsp_dwt_now() : 0u;
    phase[id] += telemetry_rate[id];
    if (phase[id] >= telemetry_owner_rate[id]) {
        phase[id] -= telemetry_owner_rate[id];
        snapshot(id);
    }
    if (clock_hz) {
        uint32_t elapsed = bsp_dwt_elapsed_cycles(start, bsp_dwt_now());
        if (elapsed > telemetry_system.sample_max_cycles[id])
            telemetry_system.sample_max_cycles[id] = elapsed;
    }
}

static int drain_one(void) {
    unsigned read = atomic_load_explicit(&tail, memory_order_relaxed);
    if (read == atomic_load_explicit(&head, memory_order_acquire)) return 0;
    const sample_t *s = &isr_slots[read % QUEUE_CAPACITY];
    uint8_t id = s->group;
    uint16_t length = telemetry_payload_size[id];
    uint64_t us = UINT64_MAX;
    if (clock_hz) {
        uint64_t cycles = s->timestamp;
        us = cycles / clock_hz * 1000000u + cycles % clock_hz * 1000000u / clock_hz;
    }
    uint8_t *payload = wire_header(frame, telemetry_wire_id[id], length, s->seq, us);
    size_t written = telemetry_encode(id, &s->values, payload);
    atomic_store_explicit(&tail, read + 1u, memory_order_release);
    if (written != length) {
        ++telemetry_system.encode_drop;
        return 1;
    }
    unsigned size = wire_finish(frame, length);
    if (SEGGER_RTT_WriteSkipNoLock(0, frame, size))
        telemetry_system.sent[id]++;
    else
        telemetry_system.rtt_drop[id]++;
    telemetry_system.up_free = (uint16_t)SEGGER_RTT_GetAvailWriteSpace(0);
    return 1;
}

void telemetry_drain(void) {
    if (drain_one()) (void)drain_one();
}
