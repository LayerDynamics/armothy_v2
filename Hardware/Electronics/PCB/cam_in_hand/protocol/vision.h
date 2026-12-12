#ifndef ARMOTHY_VISION_H
#define ARMOTHY_VISION_H
#include <stdint.h>
/* Normalized single-view range, 54 columns by 42 rows, six bytes per cell. */
enum { VISION_RANGE_L9 = 7, VISION_L9_BYTES = 54*42*6 };
#include <string.h>
#ifdef ESP_PLATFORM
#include "esp_rom_crc.h"
#endif
/* Wire v1. Every field is little endian. CRC32 is IEEE as in zlib. */
static inline uint32_t vision_crc(const void *src, uint32_t n) {
#ifdef ESP_PLATFORM
    return esp_rom_crc32_le(0, (const uint8_t *)src, n);
#else
    const uint8_t *p = (const uint8_t *)src;
    uint32_t x = UINT32_MAX;
    while (n--) {
        x ^= *p++;
        for (unsigned i = 0; i < 8; ++i)
            x = (x >> 1) ^ ((0u - (x & 1u)) & 0xedb88320u);
    }
    return ~x;
#endif
}
static inline void vision_put32(uint8_t *out, uint32_t x) {
    for (unsigned i = 0; i < 4; ++i) out[i] = (uint8_t)(x >> (8*i));
}
static inline void vision_header(uint8_t out[56], uint8_t type, uint16_t flags,
    uint32_t device, uint32_t epoch, uint32_t sequence, uint32_t pair,
    uint64_t acquired_us, uint32_t exposure_us, uint32_t calibration,
    const void *payload, uint32_t size) {
    memcpy(out, "AVIS", 4);
    out[4]=1; out[5]=type; out[6]=(uint8_t)flags; out[7]=(uint8_t)(flags>>8);
    vision_put32(out+8,device); vision_put32(out+12,epoch);
    vision_put32(out+16,sequence); vision_put32(out+20,pair);
    vision_put32(out+24,(uint32_t)acquired_us);
    vision_put32(out+28,(uint32_t)(acquired_us>>32));
    vision_put32(out+32,exposure_us); vision_put32(out+36,calibration);
    vision_put32(out+40,size); vision_put32(out+44,vision_crc(payload,size));
    vision_put32(out+48,0);
    vision_put32(out+52,vision_crc(out,52));
}
#endif
