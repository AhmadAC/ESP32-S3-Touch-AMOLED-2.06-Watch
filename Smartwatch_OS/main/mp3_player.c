// File: Smartwatch_OS/main/mp3_player.c
#include "mp3_player.h"
#include "file_explorer.h"
#include "volume.h"
#include "ui_app.h"
#include "hardware_button.h"          // is_screen_on
#include "verbose_log.h"
#include "task_util.h"
#include "mp3dec.h"                      // chmorgan/esp-libhelix-mp3
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <dirent.h>

static const char *TAG = "MP3";

#define VIEW_W        410
#define VIEW_H        502
#define RD_BUF_SIZE   6144               // file read buffer
#define MIN_FRAME_BUF 1940               // Helix MAINBUF_SIZE: enough bytes for one frame
#define MAX_TRACKS    200

static void *mp3_psram_malloc(size_t n) {
    void *p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p ? p : malloc(n);
}

static void *mp3_psram_calloc(size_t count, size_t size) {
    void *p = heap_caps_calloc(count, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p ? p : calloc(count, size);
}

// =============================================================================
// Decoder task
// =============================================================================
enum { ST_IDLE = 0, ST_PLAYING, ST_ENDED, ST_ERROR };

static volatile bool     s_stop;
static volatile bool     s_paused;
static volatile int      s_seek_pm = -1;       // 0..1000, -1 = none
static volatile uint32_t s_elapsed_ms;
static volatile uint32_t s_total_ms;
static volatile int      s_state = ST_IDLE;
static volatile bool     s_task_alive;
static volatile bool     s_playlist_done;      // last track has ended and nothing was started since

static int find_xing_frames(const uint8_t *fr, int n) {       // frame count from a Xing/Info header, or -1
    for (int i = 4; i + 12 <= n && i < 48; i++) {
        if (!memcmp(fr + i, "Xing", 4) || !memcmp(fr + i, "Info", 4)) {
            uint32_t flags = ((uint32_t)fr[i+4] << 24) | (fr[i+5] << 16) | (fr[i+6] << 8) | fr[i+7];
            if (flags & 1) return (int)(((uint32_t)fr[i+8] << 24) | (fr[i+9] << 16) | (fr[i+10] << 8) | fr[i+11]);
            return -1;
        }
    }
    return -1;
}

static void mp3_task(void *arg) {
    char *path = (char *)arg;
    vlog_trace(TAG, "task: start %s (stack free %u B)", path, (unsigned)uxTaskGetStackHighWaterMark(NULL));
    FILE *f = fopen(path, "rb");
    HMP3Decoder dec = NULL;
    uint8_t *rd = (uint8_t *)mp3_psram_malloc(RD_BUF_SIZE);
    int16_t *pcm = (int16_t *)mp3_psram_malloc(1152 * 2 * sizeof(int16_t));
    int16_t *mono = (int16_t *)mp3_psram_malloc(1152 * sizeof(int16_t));
    int16_t *zero = (int16_t *)mp3_psram_calloc(512, sizeof(int16_t));
    bool audio_open = false;
    int result = ST_ENDED;

    if (!f || !rd || !pcm || !mono || !zero || !(dec = MP3InitDecoder())) {
        ESP_LOGE(TAG, "cannot start (%s): f=%p rd=%p pcm=%p mono=%p zero=%p dec=%p (int_free=%u largest=%u)",
                 path, (void *)f, (void *)rd, (void *)pcm, (void *)mono, (void *)zero, (void *)dec,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        result = ST_ERROR;
        goto out;
    }

    // --- file layout: skip ID3v2 at the start, ignore ID3v1 at the end ---------------
    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);
    long audio_start = 0, audio_end = fsize;
    uint8_t h[10];
    if (fread(h, 1, 10, f) == 10 && !memcmp(h, "ID3", 3)) {
        audio_start = 10 + (((h[6] & 0x7F) << 21) | ((h[7] & 0x7F) << 14) | ((h[8] & 0x7F) << 7) | (h[9] & 0x7F));
        if (h[5] & 0x10) audio_start += 10;
    }
    if (fsize > 128) {
        char tag[3];
        fseek(f, fsize - 128, SEEK_SET);
        if (fread(tag, 1, 3, f) == 3 && !memcmp(tag, "TAG", 3)) audio_end = fsize - 128;
    }
    if (audio_start >= audio_end) {
        ESP_LOGE(TAG, "invalid MP3 bounds (%ld >= %ld)", audio_start, audio_end);
        result = ST_ERROR;
        goto out;
    }
    fseek(f, audio_start, SEEK_SET);

    int left = 0;
    uint8_t *p = rd;
    bool eof = false, first_frame = true;
    uint32_t cur_rate = 0, base_ms = 0;
    uint64_t samples_done = 0;
    int bad = 0;
    long file_pos_limit = audio_end;

    while (!s_stop) {
        // --- pause: keep the I2S fed with silence ----------------------------------
        if (s_paused && s_seek_pm < 0) {
            if (audio_open) audio_out_write(zero, 512 * sizeof(int16_t));
            else vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        // --- seek --------------------------------------------------------------------
        if (s_seek_pm >= 0) {
            int pm = s_seek_pm;
            s_seek_pm = -1;
            long pos = audio_start + (long)((double)(audio_end - audio_start) * pm / 1000.0);
            fseek(f, pos, SEEK_SET);
            left = 0; p = rd; eof = false;
            MP3FreeDecoder(dec);                       // forget the bit reservoir
            dec = MP3InitDecoder();
            if (!dec) {
                ESP_LOGE(TAG, "MP3InitDecoder failed on seek");
                result = ST_ERROR;
                break;
            }
            base_ms = (uint32_t)((uint64_t)s_total_ms * pm / 1000);
            samples_done = 0;
            s_elapsed_ms = base_ms;
            continue;
        }

        // --- refill the input buffer -------------------------------------------------
        if (left < 2 * MIN_FRAME_BUF && !eof) {
            if (left > 0 && p != rd) memmove(rd, p, (size_t)left);
            p = rd;
            long pos = ftell(f);
            size_t want = RD_BUF_SIZE - (size_t)left;
            if (pos >= file_pos_limit) want = 0;
            else if ((long)want > file_pos_limit - pos) want = (size_t)(file_pos_limit - pos);
            size_t n = want ? fread(rd + left, 1, want, f) : 0;
            if (n == 0) eof = true; else left += (int)n;
        }
        if (left < 4) break;                           // nothing usable left

        int off = MP3FindSyncWord(p, left);
        if (off < 0) {
            if (eof) break;
            left = 0;                                  // junk: drop it and read on
            continue;
        }
        p += off;
        left -= off;

        uint8_t head[64];
        int hn = left < 64 ? left : 64;
        if (first_frame) memcpy(head, p, (size_t)hn);

        uint8_t *before = p;
        int err = MP3Decode(dec, &p, &left, pcm, 0);
        if (err == ERR_MP3_NONE) {
            bad = 0;
            MP3FrameInfo fi;
            MP3GetLastFrameInfo(dec, &fi);
            if (fi.samprate <= 0 || fi.nChans < 1 || fi.outputSamps <= 0) continue;

            if (first_frame) {
                first_frame = false;
                int spf = fi.outputSamps / fi.nChans;
                int frames = find_xing_frames(head, hn);
                if (frames > 0) s_total_ms = (uint32_t)((uint64_t)frames * spf * 1000 / (uint32_t)fi.samprate);
                else if (fi.bitrate > 0) s_total_ms = (uint32_t)((uint64_t)(audio_end - audio_start) * 8000 / (uint32_t)fi.bitrate);
                ESP_LOGI(TAG, "%d Hz, %d ch, %d kbps, ~%u s", fi.samprate, fi.nChans, fi.bitrate / 1000, (unsigned)(s_total_ms / 1000));
            }
            if ((uint32_t)fi.samprate != cur_rate) {
                cur_rate = (uint32_t)fi.samprate;
                audio_out_open(cur_rate, 1, 16);       // the ES8311 is a mono DAC: we mix down
                audio_open = true;
            }

            int n;
            const int16_t *src = pcm;
            if (fi.nChans == 2) {
                n = fi.outputSamps / 2;
                for (int i = 0; i < n; i++) mono[i] = (int16_t)(((int)pcm[2 * i] + (int)pcm[2 * i + 1]) >> 1);
                src = mono;
            } else {
                n = fi.outputSamps;
            }
            if (audio_out_write(src, (size_t)n * sizeof(int16_t)) < 0) vTaskDelay(pdMS_TO_TICKS(5));
            samples_done += (uint64_t)n;
            s_elapsed_ms = base_ms + (uint32_t)(samples_done * 1000 / cur_rate);
        } else if (err == ERR_MP3_INDATA_UNDERFLOW) {
            if (eof) break;
            if (left >= 2 * MIN_FRAME_BUF) { p++; left--; }          // should not happen: force progress
        } else {
            if (p == before) { p++; left--; }                         // bad frame (or MAINDATA_UNDERFLOW after a seek)
            if (err != ERR_MP3_MAINDATA_UNDERFLOW && ++bad > 2000) {
                ESP_LOGE(TAG, "too many bad MP3 frames (last err=%d)", err);
                result = ST_ERROR;
                break;
            }
        }
    }
    if (s_stop) result = ST_IDLE;

    if (audio_open) {                                  // let the DMA drain with silence, then mute the amplifier
        for (int i = 0; i < 6; i++) audio_out_write(zero, 512 * sizeof(int16_t));
    }

out:
    vlog_trace(TAG, "task: cleanup, result %d, stack free %u B", result, (unsigned)uxTaskGetStackHighWaterMark(NULL));
    audio_out_close();
    if (dec) MP3FreeDecoder(dec);
    free(rd); free(pcm); free(mono); free(zero);
    if (f) fclose(f);
    free(path);
    s_state = result;
    s_task_alive = false;
    vlog_trace(TAG, "task: exit");
    vTaskDelete(NULL);
}

static void engine_stop_wait(void) {
    vlog_trace(TAG, "stop: asking the decoder task to stop (alive %d)", (int)s_task_alive);
    s_stop = true;
    for (int i = 0; i < 150 && s_task_alive; i++) vTaskDelay(pdMS_TO_TICKS(10));
    if (s_task_alive) ESP_LOGW(TAG, "stop: decoder task did NOT exit within 1.5 s");
    else vlog_trace(TAG, "stop: decoder task has exited");
}

static bool engine_start(const char *path) {
    engine_stop_wait();
    audio_stop_wav();                                  // one speaker stream at a time
    s_stop = false;
    s_paused = false;
    s_seek_pm = -1;
    s_elapsed_ms = 0;
    s_total_ms = 0;
    s_state = ST_PLAYING;
    s_playlist_done = false;
    char *copy = strdup(path);
    if (!copy) {
        ESP_LOGE(TAG, "strdup failed for %s", path);
        s_state = ST_ERROR;
        return false;
    }
    vlog_trace(TAG, "engine_start: %s", path);
    s_task_alive = true;
    if (task_create_retry(mp3_task, "mp3_play", 8192, copy, 5, NULL, 8) != pdPASS) {
        ESP_LOGE(TAG, "xTaskCreate(mp3_play) failed (int_free=%u largest=%u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        s_task_alive = false;
        s_state = ST_ERROR;
        free(copy);
        return false;
    }
    return true;
}

void mp3_player_stop_audio(void) {
    if (s_task_alive) engine_stop_wait();
}

// =============================================================================
// Player screen
// =============================================================================
static lv_obj_t *s_root, *s_lbl_title, *s_lbl_track, *s_lbl_time, *s_lbl_total, *s_lbl_vol;
static lv_obj_t *s_slider, *s_lbl_play;
static lv_timer_t *s_timer;
static lv_obj_t *s_tv;
static bool s_slider_drag;
static volatile bool s_force_refresh;

static char **s_list;
static int    s_count, s_index;

bool mp3_player_is_open(void) { return s_root != NULL; }

bool mp3_player_is_playing(void) { return s_task_alive && s_state == ST_PLAYING && !s_paused; }

bool mp3_player_playlist_done(void) { return s_root != NULL && s_playlist_done && !s_task_alive; }

static int cmp_names(const void *a, const void *b) {
    return strcasecmp(*(char *const *)a, *(char *const *)b);
}

static void build_playlist(const char *path) {
    char dir[260];
    strncpy(dir, path, sizeof(dir) - 1);
    dir[sizeof(dir) - 1] = 0;
    char *slash = strrchr(dir, '/');
    if (slash) *slash = 0;

    s_list = (char **)mp3_psram_calloc(MAX_TRACKS, sizeof(char *));
    s_count = 0;
    DIR *d = opendir(dir);
    if (d && s_list) {
        struct dirent *e;
        while ((e = readdir(d)) != NULL && s_count < MAX_TRACKS) {
            const char *dot = strrchr(e->d_name, '.');
            if (!dot || strcasecmp(dot, ".mp3") != 0 || e->d_type == DT_DIR) continue;
            char full[sizeof(dir) + sizeof(e->d_name) + 2];
            snprintf(full, sizeof(full), "%s/%s", dir, e->d_name);
            s_list[s_count++] = strdup(full);
        }
        closedir(d);
    }
    if (s_count > 1) qsort(s_list, (size_t)s_count, sizeof(char *), cmp_names);
    s_index = 0;
    for (int i = 0; i < s_count; i++) if (!strcmp(s_list[i], path)) s_index = i;
    if (s_count == 0 && s_list) { s_list[0] = strdup(path); s_count = 1; }
}

static void fmt_time(char *b, size_t n, uint32_t ms) {
    uint32_t s = ms / 1000;
    snprintf(b, n, "%u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
}

static void show_track(void) {
    if (!s_root || s_count == 0) return;
    const char *full = s_list[s_index];
    const char *name = strrchr(full, '/');
    name = name ? name + 1 : full;
    char title[96];
    strncpy(title, name, sizeof(title) - 1);
    title[sizeof(title) - 1] = 0;
    char *dot = strrchr(title, '.');
    if (dot) *dot = 0;
    lv_label_set_text(s_lbl_title, title);
    lv_label_set_text_fmt(s_lbl_track, "Track %d of %d", s_index + 1, s_count);
}

static void play_index(int idx) {
    if (s_count == 0) return;
    if (idx < 0) idx = s_count - 1;
    if (idx >= s_count) idx = 0;
    s_index = idx;
    s_force_refresh = true;
    show_track();
    lv_slider_set_value(s_slider, 0, LV_ANIM_OFF);
    engine_start(s_list[s_index]);
}

// What happens when a track has ended / failed. Runs even while the display is off.
static void track_end_logic(void) {
    if (s_state == ST_ENDED && !s_task_alive) {          // track finished: go on to the next one
        if (s_index + 1 < s_count) play_index(s_index + 1);
        else {
            s_state = ST_IDLE;
            lv_slider_set_value(s_slider, 0, LV_ANIM_OFF);
            s_elapsed_ms = 0;
            s_playlist_done = true;                      // button task puts the watch into low-power mode while the screen is off
        }
    } else if (s_state == ST_ERROR && !s_task_alive) {
        lv_label_set_text(s_lbl_track, "Cannot play this file");
        s_state = ST_IDLE;
        s_playlist_done = true;
    }
}

static void ui_tick(lv_timer_t *t) {
    (void)t;
    if (!s_root) return;
    static uint32_t last_el_s = UINT32_MAX, last_tot_s = UINT32_MAX;
    static int      last_pm = -1, last_vol = -1;
    static int      last_playing = -1, last_muted = -1;
    if (s_force_refresh) {
        last_el_s = last_tot_s = UINT32_MAX; last_pm = last_vol = last_playing = last_muted = -1;
        s_force_refresh = false;
    }

    if (!is_screen_on) {
        s_force_refresh = true;
        track_end_logic();
        return;
    }

    char b[16];
    uint32_t el = s_elapsed_ms, tot = s_total_ms;
    if (el / 1000 != last_el_s) {
        last_el_s = el / 1000;
        fmt_time(b, sizeof(b), el);
        lv_label_set_text(s_lbl_time, b);
    }
    if (tot / 1000 != last_tot_s) {
        last_tot_s = tot / 1000;
        if (tot) { fmt_time(b, sizeof(b), tot); lv_label_set_text(s_lbl_total, b); }
        else     lv_label_set_text(s_lbl_total, "--:--");
    }
    if (!s_slider_drag && tot) {
        int pm = (int)((uint64_t)el * 1000 / tot);
        if (pm > 1000) pm = 1000;
        if (pm / 4 != last_pm / 4 || last_pm < 0) {
            last_pm = pm;
            lv_slider_set_value(s_slider, pm, LV_ANIM_OFF);
        }
    }
    int playing = ((s_state == ST_PLAYING) && !s_paused) ? 1 : 0;
    if (playing != last_playing) {
        last_playing = playing;
        lv_label_set_text(s_lbl_play, playing ? LV_SYMBOL_PAUSE : LV_SYMBOL_PLAY);
    }
    int vol = volume_get(), muted = volume_is_muted() ? 1 : 0;
    if (vol != last_vol || muted != last_muted) {
        last_vol = vol; last_muted = muted;
        lv_label_set_text_fmt(s_lbl_vol, "%s %d%%", muted ? "Muted" : "Volume", vol);
    }

    track_end_logic();
}

static void btn_play_cb(lv_event_t *e) {
    (void)e;
    if (s_task_alive && s_state == ST_PLAYING) s_paused = !s_paused;
    else play_index(s_index);
    s_force_refresh = true;
    ui_tick(NULL);
}
static void btn_prev_cb(lv_event_t *e) { (void)e; if (s_elapsed_ms > 3000) play_index(s_index); else play_index(s_index - 1); }
static void btn_next_cb(lv_event_t *e) { (void)e; play_index(s_index + 1); }
static void btn_vol_cb(lv_event_t *e) {
    volume_step((int)(intptr_t)lv_event_get_user_data(e) * VOLUME_STEP_PCT);
    s_force_refresh = true;
    ui_tick(NULL);
}
static void btn_close_cb(lv_event_t *e) { (void)e; mp3_player_close(); }

static void slider_cb(lv_event_t *e) {
    lv_event_code_t c = lv_event_get_code(e);
    if (c == LV_EVENT_PRESSED) {
        s_slider_drag = true;
    } else if (c == LV_EVENT_RELEASED || c == LV_EVENT_PRESS_LOST) {
        s_slider_drag = false;
        if (s_task_alive && s_total_ms) s_seek_pm = (int)lv_slider_get_value(s_slider);
    }
}

static lv_obj_t *make_btn(lv_obj_t *parent, const char *txt, int w, int h, int x, int y, lv_event_cb_t cb, void *ud) {
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, w, h);
    lv_obj_align(b, LV_ALIGN_TOP_MID, x, y);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    lv_obj_center(l);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);
    return b;
}

void mp3_player_open(lv_obj_t *parent, const char *path) {
    vlog_trace(TAG, "player open: %s", path);
    vlog_heap(TAG, "before player open");
    if (s_root) return;
    build_playlist(path);

    s_root = lv_obj_create(parent);
    lv_obj_remove_style_all(s_root);
    lv_obj_set_size(s_root, VIEW_W, VIEW_H);
    lv_obj_set_pos(s_root, 0, 0);
    lv_obj_set_style_bg_color(s_root, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_root, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_root, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_move_foreground(s_root);

    lv_obj_t *icon = lv_label_create(s_root);
    lv_label_set_text(icon, LV_SYMBOL_AUDIO);
    lv_obj_set_style_text_font(icon, &lv_font_montserrat_32, 0);
    lv_obj_set_style_text_color(icon, lv_palette_main(LV_PALETTE_BLUE), 0);
    lv_obj_align(icon, LV_ALIGN_TOP_MID, 0, 40);

    s_lbl_title = lv_label_create(s_root);
    lv_obj_set_width(s_lbl_title, 340);
    lv_label_set_long_mode(s_lbl_title, LV_LABEL_LONG_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(s_lbl_title, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_lbl_title, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_lbl_title, lv_color_white(), 0);
    lv_obj_align(s_lbl_title, LV_ALIGN_TOP_MID, 0, 120);

    s_lbl_track = lv_label_create(s_root);
    lv_obj_set_style_text_color(s_lbl_track, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(s_lbl_track, LV_ALIGN_TOP_MID, 0, 158);

    s_slider = lv_slider_create(s_root);
    lv_obj_set_size(s_slider, 320, 14);
    lv_obj_align(s_slider, LV_ALIGN_TOP_MID, 0, 215);
    lv_slider_set_range(s_slider, 0, 1000);
    lv_obj_set_ext_click_area(s_slider, 24);
    lv_obj_remove_flag(s_slider, LV_OBJ_FLAG_SCROLL_CHAIN_HOR);
    lv_obj_add_event_cb(s_slider, slider_cb, LV_EVENT_ALL, NULL);

    s_lbl_time = lv_label_create(s_root);
    lv_label_set_text(s_lbl_time, "0:00");
    lv_obj_set_style_text_color(s_lbl_time, lv_color_white(), 0);
    lv_obj_align(s_lbl_time, LV_ALIGN_TOP_LEFT, 45, 240);
    s_lbl_total = lv_label_create(s_root);
    lv_label_set_text(s_lbl_total, "--:--");
    lv_obj_set_style_text_color(s_lbl_total, lv_color_white(), 0);
    lv_obj_align(s_lbl_total, LV_ALIGN_TOP_RIGHT, -45, 240);

    make_btn(s_root, LV_SYMBOL_PREV, 84, 70, -100, 290, btn_prev_cb, NULL);
    lv_obj_t *bp = make_btn(s_root, LV_SYMBOL_PAUSE, 96, 70, 0, 290, btn_play_cb, NULL);
    s_lbl_play = lv_obj_get_child(bp, 0);
    make_btn(s_root, LV_SYMBOL_NEXT, 84, 70, 100, 290, btn_next_cb, NULL);

    make_btn(s_root, "-", 80, 54, -120, 390, btn_vol_cb, (void *)(intptr_t)-1);
    s_lbl_vol = lv_label_create(s_root);
    lv_obj_set_style_text_color(s_lbl_vol, lv_color_white(), 0);
    lv_obj_align(s_lbl_vol, LV_ALIGN_TOP_MID, 0, 405);
    make_btn(s_root, "+", 80, 54, 120, 390, btn_vol_cb, (void *)(intptr_t)1);

    lv_obj_t *bc = lv_button_create(s_root);
    lv_obj_set_size(bc, 52, 52);
    lv_obj_align(bc, LV_ALIGN_TOP_RIGHT, -14, 14);
    lv_obj_set_style_bg_color(bc, lv_color_black(), 0);
    lv_obj_set_style_radius(bc, LV_RADIUS_CIRCLE, 0);
    lv_obj_t *lc = lv_label_create(bc);
    lv_label_set_text(lc, LV_SYMBOL_CLOSE);
    lv_obj_center(lc);
    lv_obj_add_event_cb(bc, btn_close_cb, LV_EVENT_CLICKED, NULL);

    s_tv = tile_tools ? lv_obj_get_parent(tile_tools) : NULL;
    if (s_tv) lv_obj_remove_flag(s_tv, LV_OBJ_FLAG_SCROLLABLE);

    show_track();
    s_force_refresh = true;
    s_timer = lv_timer_create(ui_tick, 250, NULL);
    play_index(s_index);
    ui_full_repaint();
}

void mp3_player_close(void) {
    if (!s_root) return;
    vlog_trace(TAG, "player close");
    if (s_timer) { lv_timer_delete(s_timer); s_timer = NULL; }
    mp3_player_stop_audio();
    if (s_tv) lv_obj_add_flag(s_tv, LV_OBJ_FLAG_SCROLLABLE);
    for (int i = 0; i < s_count; i++) free(s_list[i]);
    free(s_list);
    s_list = NULL;
    s_count = 0;
    s_slider_drag = false;
    lv_obj_t *root = s_root;
    s_root = s_lbl_title = s_lbl_track = s_lbl_time = s_lbl_total = s_lbl_vol = s_slider = s_lbl_play = NULL;
    lv_obj_delete_async(root);
    ui_full_repaint();
}