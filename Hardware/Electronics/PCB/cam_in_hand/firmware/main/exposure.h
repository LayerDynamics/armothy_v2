#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "../../protocol/vision.h"

typedef struct {
    int32_t midpoint_offset_us;
    uint32_t duration_us, min_eof_us, max_eof_us, uncertainty_us;
} window_t;
typedef struct { uint32_t device, revision; window_t eye[2]; } timing_t;
typedef struct { int64_t us; uint32_t id, epoch; } trigger_t;
typedef struct { int64_t us; uint32_t id, duration, revision; } exposure_t;

// Calibrated fixed-exposure mode only. A DMA finish can identify a trigger
// only inside its measured latency window, never by nearest timestamp.
static inline bool resolve_window(const timing_t *t, uint32_t device, uint32_t epoch,
                                  unsigned eye, int64_t eof, const trigger_t *edges,
                                  unsigned n, exposure_t *result)
{
    if (eye > 1 || !epoch || !t->revision || t->device != device) return false;
    const window_t w = t->eye[eye];
    unsigned hits = 0;
    for (unsigned j = 0; j < n; ++j) {
        trigger_t edge = edges[j];
        int64_t latency = eof - edge.us;
        if (!edge.id || edge.epoch != epoch || latency < w.min_eof_us || latency > w.max_eof_us)
            continue;
        ++hits;
        *result = (exposure_t){edge.us + w.midpoint_offset_us, edge.id, w.duration_us, t->revision};
    }
    return hits == 1 && result->us > (w.duration_us+1)/2 && w.duration_us &&
           result->us + (w.duration_us+1)/2 <= eof;
}

static inline void image_header(uint8_t *header, unsigned eye, bool precision,
    uint32_t device, uint32_t epoch, uint32_t seq, bool verified, int64_t eof, exposure_t stamp,
    const void *payload, uint32_t size)
{
    const bool timed = verified && stamp.revision && stamp.id && stamp.duration &&
                       stamp.us > (stamp.duration+1)/2 && stamp.us+(stamp.duration+1)/2 <= eof;
    vision_header(header, eye+1, 1 | (precision ? 4 : 0) | (timed ? 2 : 0),
                  device,epoch,seq,stamp.id,timed ? stamp.us : eof,
                  timed ? stamp.duration : 0,timed ? stamp.revision : 0,payload,size);
}

// AVIS calibration record. The ring is a history, not eight assigned exposures.
#define TIMING_BYTES (84+8*12)
static inline void timing_packet(uint8_t *header, uint8_t *p, uint32_t device,
    uint32_t epoch, uint32_t seq, uint32_t pair, uint64_t left, uint64_t right,
    const trigger_t *edges, unsigned count, const char *digest)
{
    memset(p,0,TIMING_BYTES);
    memcpy(p,"TIM1",4);
    memcpy(p+4,digest,64);
    vision_put32(p+68,left);
    vision_put32(p+72,left>>32);
    vision_put32(p+76,right);
    vision_put32(p+80,right>>32);
    for (unsigned i=0;i<count && i<8;i++) {
        if (edges[i].epoch!=epoch) continue;
        uint8_t *slot = p+84+12*i;
        vision_put32(slot,edges[i].id);
        vision_put32(slot+4,edges[i].us);
        vision_put32(slot+8,(uint64_t)edges[i].us>>32);
    }
    vision_header(header,5,1,device,epoch,seq,pair,0,0,0,p,TIMING_BYTES);
}
