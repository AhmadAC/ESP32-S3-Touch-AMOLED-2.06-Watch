// File: Smartwatch_OS/main/camera_reasm.h
//
// Transport-independent JPEG frame reassembler. Pure C (no ESP-IDF
// dependencies) so it can be unit-tested on a PC.
//
// Handles: lost chunks, duplicated chunks, out-of-order chunks, and new frames
// starting before the previous one finished (the previous frame is dropped
// instead of stalling forever).
#ifndef CAMERA_REASM_H
#define CAMERA_REASM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CAM_MAX_JPEG_BYTES   (96 * 1024)
#define CAM_MAX_CHUNKS       2048            // => smallest usable chunk = 48 bytes

typedef enum {
    CAM_REASM_PENDING = 0,   // chunk accepted (or ignored), frame not complete yet
    CAM_REASM_FRAME_DONE,    // a full, plausible JPEG is now in r->buf
    CAM_REASM_REJECTED       // chunk was malformed / inconsistent
} cam_reasm_result_t;

typedef struct {
    uint8_t  *buf;           // caller-owned; the caller may swap it after FRAME_DONE
    uint32_t  cap;

    bool      active;        // a frame is currently being assembled
    bool      has_id;
    uint32_t  frame_id;
    uint16_t  total;
    uint16_t  chunk_size;
    uint16_t  received;
    uint16_t  last_idx;      // highest idx seen (id-less protocols must be in order)
    uint32_t  last_len;      // payload length of the final chunk (idx == total-1)
    bool      have_last;
    uint8_t   seen[CAM_MAX_CHUNKS / 8];

    // statistics
    uint32_t  frames_ok;
    uint32_t  frames_dropped;   // frames abandoned before completion
    uint32_t  chunks_bad;
} cam_reasm_t;

void cam_reasm_init(cam_reasm_t *r, uint8_t *buf, uint32_t cap);

// has_id == false for protocols without a frame counter: chunk 0 then marks the
// start of a new frame.
cam_reasm_result_t cam_reasm_push(cam_reasm_t *r,
                                  bool has_id, uint32_t frame_id,
                                  uint16_t idx, uint16_t total, uint16_t chunk_size,
                                  const uint8_t *data, uint16_t len,
                                  uint32_t *out_len);

#endif // CAMERA_REASM_H
