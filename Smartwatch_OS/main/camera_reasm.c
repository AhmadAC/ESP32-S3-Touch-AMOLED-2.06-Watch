// File: Smartwatch_OS/main/camera_reasm.c
#include "camera_reasm.h"
#include <string.h>

#define SEEN_GET(r, i)  ((r)->seen[(i) >> 3] &  (1u << ((i) & 7)))
#define SEEN_SET(r, i)  ((r)->seen[(i) >> 3] |= (uint8_t)(1u << ((i) & 7)))

void cam_reasm_init(cam_reasm_t *r, uint8_t *buf, uint32_t cap)
{
    memset(r, 0, sizeof(*r));
    r->buf = buf;
    r->cap = cap;
}

static void start_frame(cam_reasm_t *r, bool has_id, uint32_t frame_id,
                        uint16_t total, uint16_t chunk_size)
{
    if (r->active && r->received < r->total) {
        r->frames_dropped++;
    }
    memset(r->seen, 0, (total + 7u) / 8u);
    r->active     = true;
    r->has_id     = has_id;
    r->frame_id   = frame_id;
    r->total      = total;
    r->chunk_size = chunk_size;
    r->received   = 0;
    r->last_idx   = 0;
    r->last_len   = 0;
    r->have_last  = false;
}

cam_reasm_result_t cam_reasm_push(cam_reasm_t *r,
                                  bool has_id, uint32_t frame_id,
                                  uint16_t idx, uint16_t total, uint16_t chunk_size,
                                  const uint8_t *data, uint16_t len,
                                  uint32_t *out_len)
{
    if (!r->buf || !data ||
        total == 0 || total > CAM_MAX_CHUNKS || idx >= total ||
        chunk_size == 0 || len == 0 || len > chunk_size) {
        r->chunks_bad++;
        return CAM_REASM_REJECTED;
    }
    // Every chunk except the last must be exactly chunk_size bytes, otherwise
    // the offset arithmetic below would leave holes in the JPEG.
    if (idx != total - 1 && len != chunk_size) {
        r->chunks_bad++;
        return CAM_REASM_REJECTED;
    }
    if ((uint32_t)idx * chunk_size + len > r->cap) {
        r->chunks_bad++;
        return CAM_REASM_REJECTED;
    }

    // ---- frame boundary detection ------------------------------------------
    if (has_id) {
        if (!r->active || !r->has_id || r->frame_id != frame_id ||
            r->total != total || r->chunk_size != chunk_size) {
            start_frame(r, true, frame_id, total, chunk_size);
        }
    } else {
        // No frame counter: chunk 0 starts a frame. A repeated chunk 0 right
        // after the first one is treated as a duplicate, not a restart.
        if (idx == 0) {
            bool dup = r->active && !r->has_id && r->received == 1 &&
                       SEEN_GET(r, 0) && r->total == total;
            if (!dup) start_frame(r, false, 0, total, chunk_size);
        } else if (!r->active || r->has_id || r->total != total ||
                   r->chunk_size != chunk_size) {
            // We missed the start of this frame; wait for the next chunk 0.
            return CAM_REASM_PENDING;
        } else if (idx < r->last_idx) {
            // Index went backwards without a chunk 0: the previous frame's tail
            // was lost and this is a new frame whose start we missed. Abandon
            // the old frame instead of mixing the two.
            r->frames_dropped++;
            r->active = false;
            return CAM_REASM_PENDING;
        }
    }

    // ---- store the chunk ---------------------------------------------------
    if (SEEN_GET(r, idx)) return CAM_REASM_PENDING;     // duplicate
    memcpy(r->buf + (uint32_t)idx * chunk_size, data, len);
    SEEN_SET(r, idx);
    if (idx > r->last_idx) r->last_idx = idx;
    r->received++;
    if (idx == total - 1) {
        r->last_len  = len;
        r->have_last = true;
    }

    if (r->received < r->total || !r->have_last) return CAM_REASM_PENDING;

    // ---- frame complete ----------------------------------------------------
    r->active = false;
    uint32_t n = (uint32_t)(total - 1) * chunk_size + r->last_len;
    if (n < 4 || r->buf[0] != 0xFF || r->buf[1] != 0xD8) {   // JPEG SOI marker
        r->chunks_bad++;
        return CAM_REASM_REJECTED;
    }
    r->frames_ok++;
    if (out_len) *out_len = n;
    return CAM_REASM_FRAME_DONE;
}
