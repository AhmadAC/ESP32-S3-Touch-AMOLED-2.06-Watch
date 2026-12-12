// File: Smartwatch_OS/main/image_viewer.c
#include "image_viewer.h"
#include "img_core.h"
#include "ui_app.h"
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "verbose_log.h"
#include "task_util.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <stdio.h>
#include <dirent.h>

static const char *TAG = "IMG_VIEW";

#define VIEW_W          410
#define VIEW_H          502
#define ZOOM_IN         3.0f
#define DOUBLE_TAP_MS   400
#define DOUBLE_TAP_PX   60
#define TAP_MAX_MS      500
#define DRAG_START_PX   10
#define SWIPE_PX        70
#define MAX_PICS        300

static lv_obj_t   *s_root;
static lv_obj_t   *s_pic;
static lv_obj_t   *s_msg;
static uint16_t   *s_view_buf;
static lv_image_dsc_t s_dsc;

static img_t       s_im;
static img_view_t  s_view;
static bool        s_ready;
static bool        s_zoomed;

static lv_point_t  s_press, s_last, s_tap_pt;
static uint32_t    s_press_ms, s_tap_ms;
static bool        s_drag, s_tap_valid;

static volatile bool s_cancel;
static volatile bool s_task_running;
static uint32_t      s_gen;
static lv_obj_t     *s_tv;

typedef struct { char *path; uint32_t gen; } load_job_t;

static char  s_dir[256];
static char **s_names;
static int    s_n, s_idx;
static int    s_pending = -1;

bool image_viewer_is_open(void) { return s_root != NULL; }

static void show_message(const char *txt, bool error);

static bool is_pic_name(const char *n) {
    const char *ext = strrchr(n, '.');
    return ext && (!strcasecmp(ext, ".jpg") || !strcasecmp(ext, ".jpeg") || !strcasecmp(ext, ".png"));
}

static void free_list(void) {
    for (int i = 0; i < s_n; i++) free(s_names[i]);
    free(s_names);
    s_names = NULL;
    s_n = s_idx = 0;
    s_pending = -1;
}

static void list_folder(const char *path) {
    free_list();
    const char *slash = strrchr(path, '/');
    const char *base = slash ? slash + 1 : path;
    size_t dl = slash ? (size_t)(slash - path) : 0;
    if (dl == 0) { strcpy(s_dir, slash ? "/" : "."); }
    else { if (dl >= sizeof(s_dir)) dl = sizeof(s_dir) - 1; memcpy(s_dir, path, dl); s_dir[dl] = 0; }

    s_names = (char **)heap_caps_calloc(MAX_PICS, sizeof(char *), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_names) s_names = (char **)calloc(MAX_PICS, sizeof(char *));
    if (!s_names) return;
    DIR *d = opendir(s_dir);
    if (d) {
        struct dirent *e;
        while ((e = readdir(d)) != NULL && s_n < MAX_PICS) {
            if (e->d_type == DT_DIR || !is_pic_name(e->d_name)) continue;
            char *c = strdup(e->d_name);
            if (c) s_names[s_n++] = c;
        }
        closedir(d);
    }
    s_idx = -1;
    for (int i = 0; i < s_n; i++) if (!strcasecmp(s_names[i], base)) { s_idx = i; break; }
    if (s_idx < 0 && s_n < MAX_PICS) {
        char *c = strdup(base);
        if (c) { s_names[s_n] = c; s_idx = s_n++; }
    }
    if (s_idx < 0) s_idx = 0;
    ESP_LOGI(TAG, "folder %s: %d pictures, current #%d", s_dir, s_n, s_idx + 1);
}

static char *make_path(int idx) {
    if (idx < 0 || idx >= s_n) return NULL;
    size_t n = strlen(s_dir) + strlen(s_names[idx]) + 2;
    char *p = (char *)malloc(n);
    if (p) snprintf(p, n, "%s%s%s", s_dir, strcmp(s_dir, "/") ? "/" : "", s_names[idx]);
    return p;
}

static void loading_text(int idx) {
    char t[32];
    if (s_n > 1) snprintf(t, sizeof(t), "Loading %d/%d", idx + 1, s_n);
    else         snprintf(t, sizeof(t), "Loading...");
    show_message(t, false);
}

static void render_view(img_quality_t q) {
    if (!s_ready || !s_view_buf) return;
    img_view_clamp(&s_im, VIEW_W, VIEW_H, &s_view);
    img_render(&s_im, &s_view, s_view_buf, VIEW_W, VIEW_H, VIEW_W, q);
    if (s_pic) lv_obj_invalidate(s_pic);
}

static void toggle_zoom(int tx, int ty) {
    if (s_zoomed) {
        s_zoomed = false;
        img_view_fit(&s_im, &s_view);
    } else {
        float fit = img_fit_scale(&s_im, VIEW_W, VIEW_H);
        float s_old = fit * s_view.zoom;
        float px = s_view.cx + (tx - VIEW_W * 0.5f) / s_old;
        float py = s_view.cy + (ty - VIEW_H * 0.5f) / s_old;
        s_view.zoom = ZOOM_IN;
        float s_new = fit * ZOOM_IN;
        s_view.cx = px - (tx - VIEW_W * 0.5f) / s_new;
        s_view.cy = py - (ty - VIEW_H * 0.5f) / s_new;
        s_zoomed = true;
    }
    render_view(IMG_Q_SMOOTH);
}

static void navigate_locked(int delta);

static void root_event_cb(lv_event_t *e) {
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_PRESSED && code != LV_EVENT_PRESSING &&
        code != LV_EVENT_RELEASED && code != LV_EVENT_PRESS_LOST) return;

    lv_indev_t *in = lv_indev_active();
    if (!in) return;
    lv_point_t p;
    lv_indev_get_point(in, &p);
    lv_area_t a;
    lv_obj_get_coords(s_root, &a);
    p.x -= a.x1;
    p.y -= a.y1;

    if (code == LV_EVENT_PRESSED) {
        s_press = s_last = p;
        s_press_ms = lv_tick_get();
        s_drag = false;
        return;
    }

    if ((code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) && !s_zoomed && !s_drag) {
        int dx = p.x - s_press.x, dy = p.y - s_press.y;
        if (abs(dx) >= SWIPE_PX && abs(dx) > 2 * abs(dy)) {
            s_tap_valid = false;
            navigate_locked(dx < 0 ? +1 : -1);
            return;
        }
    }
    if (!s_ready) return;

    if (code == LV_EVENT_PRESSING) {
        if (!s_zoomed) return;
        if (!s_drag) {
            int moved = abs(p.x - s_press.x) + abs(p.y - s_press.y);
            if (moved < DRAG_START_PX) return;
            s_drag = true;
        }
        float s = img_fit_scale(&s_im, VIEW_W, VIEW_H) * s_view.zoom;
        s_view.cx -= (p.x - s_last.x) / s;
        s_view.cy -= (p.y - s_last.y) / s;
        s_last = p;
        render_view(IMG_Q_FAST);
    } else {
        if (s_drag) {
            s_drag = false;
            render_view(IMG_Q_SMOOTH);
            return;
        }
        if (code != LV_EVENT_RELEASED || lv_tick_elaps(s_press_ms) > TAP_MAX_MS) return;
        uint32_t now = lv_tick_get();
        if (s_tap_valid && lv_tick_diff(now, s_tap_ms) < DOUBLE_TAP_MS &&
            abs(p.x - s_tap_pt.x) + abs(p.y - s_tap_pt.y) < DOUBLE_TAP_PX) {
            s_tap_valid = false;
            toggle_zoom(p.x, p.y);
        } else {
            s_tap_valid = true;
            s_tap_ms = now;
            s_tap_pt = p;
        }
    }
}

static void view_buf_free_cb(lv_event_t *e) {
    void *buf = lv_event_get_user_data(e);
    if (buf) heap_caps_free(buf);
}

static void close_btn_cb(lv_event_t *e) {
    (void)e;
    image_viewer_close();
}

void image_viewer_close(void) {
    if (!s_root) return;
    vlog_trace(TAG, "close: gen %u, ready %d, task_running %d", (unsigned)s_gen, (int)s_ready, (int)s_task_running);
    s_cancel = true;
    s_gen++;
    s_ready = false;
    s_zoomed = false;
    s_drag = false;
    s_tap_valid = false;
    img_release(&s_im);
    if (s_tv) lv_obj_add_flag(s_tv, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *root = s_root;
    s_root = s_pic = s_msg = NULL;
    s_view_buf = NULL;
    free_list();
    lv_obj_delete_async(root);
}

static void show_message(const char *txt, bool error) {
    if (!s_msg) return;
    lv_label_set_text(s_msg, txt);
    lv_obj_set_style_text_color(s_msg, error ? lv_palette_main(LV_PALETTE_RED) : lv_color_white(), 0);
    lv_obj_remove_flag(s_msg, LV_OBJ_FLAG_HIDDEN);
}

// Decodes the picture of `job` (and of any picture queued meanwhile) and frees the job. Runs in the decode task, or,
// when no task can be created (no internal RAM left for its stack), directly in the calling LVGL context.
static void load_run(load_job_t *job) {
    for (;;) {
        vlog_trace(TAG, "load_task: start gen %u, stack free %u B", (unsigned)job->gen, (unsigned)uxTaskGetStackHighWaterMark(NULL));
        img_opts_t o;
        memset(&o, 0, sizeof(o));
        o.max_bytes = img_default_budget();
        o.cancel = &s_cancel;

        img_t im;
        memset(&im, 0, sizeof(im));
        vlog_trace(TAG, "load_task: budget %u B, calling img_load(%s)", (unsigned)o.max_bytes, job->path);
        img_err_t err = img_load(job->path, &o, &im);
        vlog_trace(TAG, "load_task: img_load returned %d, stack free %u B", (int)err, (unsigned)uxTaskGetStackHighWaterMark(NULL));
        ESP_LOGI(TAG, "load %s -> err %d (%s) %dx%d", job->path, (int)err, o.msg, im.w, im.h);

        bool used = false, chain = false;
        vlog_trace(TAG, "load_task: waiting for the LVGL lock");
        if (bsp_display_lock(0)) {
            if (job->gen == s_gen && s_root && s_view_buf) {
                if (err == IMG_OK) {
                    s_im = im;
                    used = true;
                    img_view_fit(&s_im, &s_view);
                    s_zoomed = false;
                    s_ready = true;
                    vlog_trace(TAG, "load_task: first render %dx%d", im.w, im.h);
                    render_view(IMG_Q_SMOOTH);
                    vlog_trace(TAG, "load_task: first render done");
                    if (s_msg) lv_obj_add_flag(s_msg, LV_OBJ_FLAG_HIDDEN);
                } else if (err != IMG_ERR_CANCELLED) {
                    show_message(o.msg[0] ? o.msg : "Cannot show this picture", true);
                }
            }
            if (err == IMG_OK && !used) img_release(&im);
            free(job->path);
            job->path = NULL;
            if (s_pending >= 0 && s_root) {
                char *np = make_path(s_pending);
                s_pending = -1;
                if (np) { job->path = np; job->gen = s_gen; s_cancel = false; chain = true; }
            }
            if (!chain) s_task_running = false;
            bsp_display_unlock();
        } else {
            if (err == IMG_OK) img_release(&im);
            free(job->path);
            s_task_running = false;
        }
        vlog_trace(TAG, "load_task: finished (picture %s)", used ? "shown" : "not shown");
        if (!chain) break;
    }
    free(job);
}

static void load_task(void *arg) {
    load_run((load_job_t *)arg);
    vTaskDelete(NULL);
}

static void launch_load(int idx) {
    load_job_t *job = (load_job_t *)malloc(sizeof(*job));
    char *path = make_path(idx);
    if (!job || !path) {
        ESP_LOGE(TAG, "launch_load alloc failed (int_free=%u largest=%u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        free(job); free(path);
        show_message("Out of memory", true);
        return;
    }
    job->path = path;
    job->gen = s_gen;
    s_cancel = false;
    s_task_running = true;
    loading_text(idx);
    vlog_trace(TAG, "open: creating decode task");
    if (task_create_retry(load_task, "img_load", 5120, job, 4, NULL, 4) != pdPASS) {
        // The internal RAM is too full for a decode task stack. The picture itself is decoded into PSRAM, so it
        // can still be shown: decode right here (the screen is busy for a moment, then the picture appears).
        ESP_LOGW(TAG, "no RAM for a decode task (int_free=%u largest=%u): decoding in the UI task",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        load_run(job);                                   // frees the job; s_task_running is cleared inside
    }
}

static void navigate_locked(int delta) {
    if (!s_root || s_n < 2) return;
    int idx = ((s_idx + delta) % s_n + s_n) % s_n;
    s_idx = idx;
    s_gen++;
    s_ready = s_zoomed = s_drag = s_tap_valid = false;
    img_release(&s_im);
    if (s_view_buf) memset(s_view_buf, 0, (size_t)VIEW_W * VIEW_H * 2);
    if (s_pic) lv_obj_invalidate(s_pic);
    loading_text(idx);
    if (s_task_running) {
        s_cancel = true;
        s_pending = idx;
    } else {
        launch_load(idx);
    }
}

void image_viewer_navigate(int delta) {
    if (!s_root) return;
    if (!bsp_display_lock(500)) return;
    navigate_locked(delta);
    bsp_display_unlock();
}

void image_viewer_open(lv_obj_t *parent, const char *path) {
    vlog_trace(TAG, "open: %s", path);
    vlog_heap(TAG, "before open");
    if (s_root) return;
    if (s_task_running) {
        ESP_LOGW(TAG, "previous decode still running, ignoring");
        return;
    }

    uint16_t *buf = (uint16_t *)heap_caps_aligned_alloc(64, (size_t)VIEW_W * VIEW_H * 2,
                                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) buf = (uint16_t *)heap_caps_malloc((size_t)VIEW_W * VIEW_H * 2, MALLOC_CAP_8BIT);
    if (!buf) { ESP_LOGE(TAG, "no memory for the view buffer"); return; }
    memset(buf, 0, (size_t)VIEW_W * VIEW_H * 2);
    s_view_buf = buf;

    s_cancel = false;
    s_gen++;
    s_ready = s_zoomed = s_drag = s_tap_valid = false;

    s_root = lv_obj_create(parent);
    lv_obj_remove_style_all(s_root);
    lv_obj_set_size(s_root, VIEW_W, VIEW_H);
    lv_obj_set_pos(s_root, 0, 0);
    lv_obj_set_style_bg_color(s_root, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_root, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_root, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_root, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_move_foreground(s_root);
    lv_obj_add_event_cb(s_root, root_event_cb, LV_EVENT_ALL, NULL);
    lv_obj_add_event_cb(s_root, view_buf_free_cb, LV_EVENT_DELETE, buf);

    memset(&s_dsc, 0, sizeof(s_dsc));
    s_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
    s_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
    s_dsc.header.w = VIEW_W;
    s_dsc.header.h = VIEW_H;
    s_dsc.header.stride = VIEW_W * 2;
    s_dsc.data_size = (uint32_t)VIEW_W * VIEW_H * 2;
    s_dsc.data = (const uint8_t *)buf;

    s_pic = lv_image_create(s_root);
    lv_image_set_src(s_pic, &s_dsc);
    lv_obj_set_pos(s_pic, 0, 0);
    lv_obj_remove_flag(s_pic, LV_OBJ_FLAG_CLICKABLE);

    s_msg = lv_label_create(s_root);
    lv_obj_set_width(s_msg, VIEW_W - 60);
    lv_label_set_long_mode(s_msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(s_msg, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_msg, &lv_font_montserrat_20, 0);
    lv_obj_align(s_msg, LV_ALIGN_CENTER, 0, 0);
    show_message("Loading...", false);

    lv_obj_t *btn = lv_button_create(s_root);
    lv_obj_set_size(btn, 52, 52);
    lv_obj_align(btn, LV_ALIGN_TOP_RIGHT, -14, 14);
    lv_obj_set_style_bg_color(btn, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_60, 0);
    lv_obj_set_style_radius(btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, LV_SYMBOL_CLOSE);
    lv_obj_center(lbl);
    lv_obj_add_event_cb(btn, close_btn_cb, LV_EVENT_CLICKED, NULL);

    s_tv = tile_tools ? lv_obj_get_parent(tile_tools) : NULL;
    if (s_tv) lv_obj_remove_flag(s_tv, LV_OBJ_FLAG_SCROLLABLE);

    list_folder(path);
    launch_load(s_idx);
}