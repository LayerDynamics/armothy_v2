#include "exposure.h"
#pragma once
#include <stdint.h>
#include <stddef.h>
typedef struct { uint16_t reg; uint8_t value; uint16_t wait_ms; } write_t_cam;
typedef struct { const write_t_cam *items; size_t n; } script_t;
typedef struct { uint16_t reg; uint8_t mask, expected; } check_t_cam;
typedef struct { const check_t_cam *items; size_t n; } checks_t_cam;
typedef struct {
    unsigned w, h, hz, lane_rate, rail_ms, boot_ms;
    const char *digest;
    script_t scripts[4];
    timing_t timing;
    checks_t_cam standby_checks[2];
} mode_t_cam;
extern const mode_t_cam mode;
extern const bool timing_verified;
