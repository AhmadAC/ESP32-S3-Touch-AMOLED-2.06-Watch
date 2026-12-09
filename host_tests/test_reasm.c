#include "../main/camera_reasm.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

static uint8_t *make_jpeg(uint32_t n, unsigned seed) {
    uint8_t *p = malloc(n);
    srand(seed);
    for (uint32_t i = 0; i < n; i++) p[i] = rand() & 0xFF;
    p[0] = 0xFF; p[1] = 0xD8; p[n-2] = 0xFF; p[n-1] = 0xD9;
    return p;
}
typedef struct { uint16_t idx, total, len; const uint8_t *d; } chunk_t;
static int split(const uint8_t *j, uint32_t n, uint16_t cs, chunk_t *out) {
    int total = (n + cs - 1) / cs;
    for (int i = 0; i < total; i++) {
        out[i].idx = i; out[i].total = total;
        out[i].len = (i == total-1) ? n - (uint32_t)i*cs : cs;
        out[i].d = j + (uint32_t)i*cs;
    }
    return total;
}
static uint8_t rbuf[CAM_MAX_JPEG_BYTES];
static chunk_t ch[CAM_MAX_CHUNKS];
static int fails = 0;
#define CHECK(c) do { if(!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while(0)

int main(void) {
    cam_reasm_t r; uint32_t out;

    // 1. clean in-order frame, no id (legacy 'CAM' protocol, 1300 B chunks)
    cam_reasm_init(&r, rbuf, sizeof rbuf);
    uint32_t n = 9000; uint8_t *j = make_jpeg(n, 1);
    int t = split(j, n, 1300, ch);
    cam_reasm_result_t res = CAM_REASM_PENDING;
    for (int i = 0; i < t; i++) res = cam_reasm_push(&r, false, 0, ch[i].idx, ch[i].total, 1300, ch[i].d, ch[i].len, &out);
    CHECK(res == CAM_REASM_FRAME_DONE); CHECK(out == n); CHECK(!memcmp(rbuf, j, n));

    // 2. THE ORIGINAL BUG: lose one chunk of frame A, then frame B with the same
    //    chunk count must still decode (old code stalled forever here).
    uint8_t *jb = make_jpeg(n, 2); chunk_t chb[64]; split(jb, n, 1300, chb);
    for (int i = 0; i < t; i++) { if (i == 3) continue; cam_reasm_push(&r, false, 0, ch[i].idx, ch[i].total, 1300, ch[i].d, ch[i].len, &out); }
    res = CAM_REASM_PENDING;
    for (int i = 0; i < t; i++) res = cam_reasm_push(&r, false, 0, chb[i].idx, chb[i].total, 1300, chb[i].d, chb[i].len, &out);
    CHECK(res == CAM_REASM_FRAME_DONE); CHECK(!memcmp(rbuf, jb, n)); CHECK(r.frames_dropped == 1);

    // 3. duplicates + out-of-order (frame ids, robot protocol, 1000 B chunks)
    cam_reasm_init(&r, rbuf, sizeof rbuf);
    t = split(j, n, 1000, ch);
    int order[64]; for (int i = 0; i < t; i++) order[i] = i;
    for (int i = t-1; i > 0; i--) { int k = rand() % (i+1); int x = order[i]; order[i] = order[k]; order[k] = x; }
    int done = 0;
    for (int i = 0; i < t; i++) {
        int c = order[i];
        res = cam_reasm_push(&r, true, 77, ch[c].idx, ch[c].total, 1000, ch[c].d, ch[c].len, &out);
        if (res == CAM_REASM_FRAME_DONE) done++;
        res = cam_reasm_push(&r, true, 77, ch[c].idx, ch[c].total, 1000, ch[c].d, ch[c].len, &out); // dup
        if (res == CAM_REASM_FRAME_DONE) done++;
    }
    CHECK(done == 1); CHECK(out == n); CHECK(!memcmp(rbuf, j, n));

    // 4. frame id change mid-frame drops the old one
    cam_reasm_init(&r, rbuf, sizeof rbuf);
    for (int i = 0; i < t-1; i++) cam_reasm_push(&r, true, 1, ch[i].idx, ch[i].total, 1000, ch[i].d, ch[i].len, &out);
    res = CAM_REASM_PENDING;
    for (int i = 0; i < t; i++) res = cam_reasm_push(&r, true, 2, ch[i].idx, ch[i].total, 1000, ch[i].d, ch[i].len, &out);
    CHECK(res == CAM_REASM_FRAME_DONE); CHECK(r.frames_dropped == 1);

    // 5. last chunk arrives first (out-of-order) -> length must come from the LAST chunk
    cam_reasm_init(&r, rbuf, sizeof rbuf);
    res = cam_reasm_push(&r, true, 5, ch[t-1].idx, ch[t-1].total, 1000, ch[t-1].d, ch[t-1].len, &out);
    for (int i = 0; i < t-1; i++) res = cam_reasm_push(&r, true, 5, ch[i].idx, ch[i].total, 1000, ch[i].d, ch[i].len, &out);
    CHECK(res == CAM_REASM_FRAME_DONE); CHECK(out == n);

    // 6. malformed input never writes out of bounds / never completes
    cam_reasm_init(&r, rbuf, sizeof rbuf);
    uint8_t junk[1400] = {0};
    CHECK(cam_reasm_push(&r, true, 1, 5, 3, 1000, junk, 100, &out) == CAM_REASM_REJECTED);       // idx>=total
    CHECK(cam_reasm_push(&r, true, 1, 0, 0, 1000, junk, 100, &out) == CAM_REASM_REJECTED);       // total 0
    CHECK(cam_reasm_push(&r, true, 1, 0, 3, 1000, junk, 900, &out) == CAM_REASM_REJECTED);       // short non-last
    CHECK(cam_reasm_push(&r, true, 1, 0, 3, 1000, junk, 1400, &out) == CAM_REASM_REJECTED);      // len>chunk
    CHECK(cam_reasm_push(&r, true, 1, 2000, 2048, 1300, junk, 1300, &out) == CAM_REASM_REJECTED);// overflows cap
    // complete frame that is not a JPEG
    cam_reasm_init(&r, rbuf, sizeof rbuf);
    CHECK(cam_reasm_push(&r, true, 9, 0, 1, 1000, junk, 100, &out) == CAM_REASM_REJECTED);

    // 7. legacy mid-frame join (missed chunk 0) is ignored, next frame decodes
    cam_reasm_init(&r, rbuf, sizeof rbuf);
    t = split(j, n, 1300, ch);
    for (int i = 2; i < t; i++) CHECK(cam_reasm_push(&r, false, 0, ch[i].idx, ch[i].total, 1300, ch[i].d, ch[i].len, &out) == CAM_REASM_PENDING);
    res = CAM_REASM_PENDING;
    for (int i = 0; i < t; i++) res = cam_reasm_push(&r, false, 0, ch[i].idx, ch[i].total, 1300, ch[i].d, ch[i].len, &out);
    CHECK(res == CAM_REASM_FRAME_DONE);

    // 8. 5000 frames with 3% random chunk loss + 5% dup: every completed frame must be byte-exact
    cam_reasm_init(&r, rbuf, sizeof rbuf);
    srand(1234); int okc = 0, bad = 0;
    for (int f = 0; f < 5000; f++) {
        uint32_t fn = 4000 + rand() % 40000; uint8_t *fj = make_jpeg(fn, f + 10);
        int ft = split(fj, fn, 1300, ch);
        for (int i = 0; i < ft; i++) {
            if (rand() % 100 < 3) continue;
            int rep = (rand() % 100 < 5) ? 2 : 1;
            for (int k = 0; k < rep; k++) {
                res = cam_reasm_push(&r, false, 0, ch[i].idx, ch[i].total, 1300, ch[i].d, ch[i].len, &out);
                if (res == CAM_REASM_FRAME_DONE) { if (out == fn && !memcmp(rbuf, fj, fn)) okc++; else bad++; }
            }
        }
        free(fj);
    }
    CHECK(bad == 0); CHECK(okc > 1000);
    printf("lossy run: %d frames decoded byte-exact, %d corrupt\n", okc, bad);

    printf(fails ? "\n%d FAILURES\n" : "\nALL TESTS PASSED\n", fails);
    return fails != 0;
}
