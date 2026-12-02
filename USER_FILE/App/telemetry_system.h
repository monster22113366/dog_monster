#pragma once
#include "telemetry_generated.h"

typedef struct {
    /* capture reads attempts[0] once via SWD before accepting live frames. */
    uint32_t attempts[TELEMETRY_GROUP_COUNT], queue_drop[TELEMETRY_GROUP_COUNT];
    uint32_t rtt_drop[TELEMETRY_GROUP_COUNT], sent[TELEMETRY_GROUP_COUNT];
    uint32_t sample_max_cycles[TELEMETRY_GROUP_COUNT];
    uint8_t queue_peak[TELEMETRY_GROUP_COUNT];
    uint32_t firmware_crc, clock_hz, encode_drop;
    uint64_t schema_tag;
    uint16_t up_free;
    uint8_t version, dwt_status, isr_pending;
} telemetry_system_t;
extern volatile telemetry_system_t telemetry_system;

