#pragma once
#include <stdint.h>
#include <stddef.h>
typedef struct { uint16_t reg; uint8_t value; uint16_t wait_ms; } write_t_cam;
typedef struct { const write_t_cam *items; size_t n; } script_t;
typedef struct {
    unsigned w, h, hz, lane_rate, rail_ms, boot_ms;
    const char *digest;
    script_t scripts[4];
} mode_t_cam;
extern const mode_t_cam mode;
