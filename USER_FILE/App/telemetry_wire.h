#ifndef TELEMETRY_WIRE_H
#define TELEMETRY_WIRE_H
#include <float.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
               FLT_MAX_EXP == 128, "telemetry requires binary32");

static inline void wire_u8(uint8_t **p, uint8_t v) { *(*p)++ = v; }
static inline void wire_i8(uint8_t **p, int8_t v) { wire_u8(p, (uint8_t)v); }
static inline void wire_u16(uint8_t **p, uint16_t v) {
    wire_u8(p, (uint8_t)v);
    wire_u8(p, (uint8_t)(v >> 8));
}
static inline void wire_i16(uint8_t **p, int16_t v) { wire_u16(p, (uint16_t)v); }
static inline void wire_u32(uint8_t **p, uint32_t v) {
    wire_u16(p, (uint16_t)v);
    wire_u16(p, (uint16_t)(v >> 16));
}
static inline void wire_i32(uint8_t **p, int32_t v) { wire_u32(p, (uint32_t)v); }
static inline void wire_u64(uint8_t **p, uint64_t v) {
    wire_u32(p, (uint32_t)v);
    wire_u32(p, (uint32_t)(v >> 32));
}
static inline void wire_f32(uint8_t **p, float v) {
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    wire_u32(p, bits);
}

static inline uint16_t telemetry_crc16(const uint8_t *data, size_t length) {
    uint16_t crc = 0xffffu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (unsigned b = 0; b < 8; ++b)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}
/* Caller supplies space for the checked payload size plus the 20-byte V1 overhead. */
static inline uint8_t *wire_header(uint8_t *frame, uint8_t group, uint16_t length,
                                   uint32_t sequence, uint64_t timestamp_us) {
    uint8_t *p = frame;
    wire_u16(&p, 0x5aa5);
    wire_u8(&p, 1);
    wire_u8(&p, group);
    wire_u16(&p, length);
    wire_u32(&p, sequence);
    wire_u64(&p, timestamp_us);
    return p;
}

static inline unsigned wire_finish(uint8_t *frame, uint16_t length) {
    uint8_t *end = frame + 18u + length;
    wire_u16(&end, telemetry_crc16(frame + 2, 16u + length));
    return (unsigned)(end - frame);
}
#endif
