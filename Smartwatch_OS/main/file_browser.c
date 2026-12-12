// File: ESP32-S3-Touch-AMOLED-2.06/Smartwatch_OS/main/file_browser.c
#include "file_browser.h"
#include "ui_app.h"
#include "esp_log.h"
#include "verbose_log.h"
#include "video_player.h"
#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <stdint.h>
#include <unistd.h>

static const char *TAG = "FILE_BROWSER";

#define ROOT_DIR       "/sdcard"
#define PAGE_ENTRIES   10
#define ROW_H          80      // row height (was ~40)
#define STRIP_W        72      // empty strip on the right: drag here to scroll, it never selects a file
#if LV_FONT_MONTSERRAT_28
#define ROW_FONT       (&lv_font_montserrat_28)
#else
#define ROW_FONT       (&lv_font_montserrat_32)
#endif
#define NAME_LEN       256
#define DIR_LEN        512

typedef struct {
    char name[NAME_LEN];
    bool is_dir;
} entry_t;

// Button codes (stored directly in the event user data, no heap involved).
enum {
    CODE_ENTRY0  = 0,
    CODE_PARENT  = 100,
    CODE_PREV    = 101,
    CODE_NEXT    = 102,
    CODE_SINE    = 103,
    CODE_SQUARE  = 104,
};

static lv_obj_t           *s_list;
static file_browser_ops_t  s_ops;
static char                s_dir[DIR_LEN] = ROOT_DIR;
static int                 s_page;
static entry_t             s_entries[PAGE_ENTRIES];
static int                 s_count;
static bool                s_has_more;
static bool                s_action_pending;

// --- delete (long press on a file or an empty folder -> confirmation screen) -----------------------------------
static lv_obj_t *s_dlg;                                   // confirmation screen, NULL when closed
static lv_obj_t *s_dlg_title;
static lv_obj_t *s_dlg_name;
static lv_obj_t *s_dlg_del_btn;
static lv_obj_t *s_dlg_cancel_lbl;
static char      s_del_path[DIR_LEN + NAME_LEN + 2];
static bool      s_del_is_dir;
static bool      s_long_fired;                            // a long press was handled: the release must not open the file
static bool      s_dlg_action_pending;

static bool at_root(void) { return strcmp(s_dir, ROOT_DIR) == 0; }

static void read_page(void) {
    s_count = 0;
    s_has_more = false;

    DIR *d = opendir(s_dir);
    if (!d) {
        ESP_LOGE(TAG, "Failed to open directory: %s", s_dir);
        return;
    }
    int skip = s_page * PAGE_ENTRIES;
    int idx = 0;
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        if (!strcmp(e->d_name, ".") || !strcmp(e->d_name, "..")) continue;
        if (idx++ < skip) continue;
        if (s_count >= PAGE_ENTRIES) { s_has_more = true; break; }
        entry_t *en = &s_entries[s_count++];
        strlcpy(en->name, e->d_name, sizeof(en->name));
        en->is_dir = (e->d_type == DT_DIR);
    }
    closedir(d);
}

static const char *symbol_for(const entry_t *en) {
    if (en->is_dir) return LV_SYMBOL_DIRECTORY;
    const char *ext = strrchr(en->name, '.');
    if (ext) {
        if (!strcasecmp(ext, ".mp3") || !strcasecmp(ext, ".wav")) return LV_SYMBOL_AUDIO;
        if (!strcasecmp(ext, ".jpg") || !strcasecmp(ext, ".jpeg") || !strcasecmp(ext, ".png")) return LV_SYMBOL_IMAGE;
        if (video_player_supports(en->name)) return LV_SYMBOL_VIDEO;
    }
    return LV_SYMBOL_FILE;
}

static void action_cb(void *arg);

static void click_cb(lv_event_t *e) {
    if (s_long_fired) { s_long_fired = false; return; }   // the finger was lifted after a long press (delete screen)
    if (s_dlg) return;                                    // confirmation screen is open
    if (s_action_pending) return;
    s_action_pending = true;
    lv_async_call(action_cb, lv_event_get_user_data(e));
}

// ---------------------------------------------------------------------------------------------------------------
// Delete confirmation
// ---------------------------------------------------------------------------------------------------------------
static void dlg_close_now(void) {
    if (s_dlg) lv_obj_delete(s_dlg);
    s_dlg = s_dlg_title = s_dlg_name = s_dlg_del_btn = s_dlg_cancel_lbl = NULL;
}

static void dlg_close_async(void *arg) {
    (void)arg;
    s_dlg_action_pending = false;
    dlg_close_now();
}

static void dlg_cancel_cb(lv_event_t *e) {
    (void)e;
    if (s_dlg_action_pending) return;
    s_dlg_action_pending = true;
    lv_async_call(dlg_close_async, NULL);     // never delete a button from inside its own event handler
}

static void build(void);

static void dlg_delete_async(void *arg) {
    (void)arg;
    s_dlg_action_pending = false;
    if (!s_dlg) return;

    ESP_LOGI(TAG, "delete %s %s", s_del_is_dir ? "folder" : "file", s_del_path);
    if (unlink(s_del_path) == 0) {
        dlg_close_now();
        if (s_page > 0 && s_count <= 1) s_page--;         // that was the only entry of this page
        build();
        return;
    }

    ESP_LOGW(TAG, "delete failed: %s", s_del_path);
    lv_label_set_text(s_dlg_title, "Delete failed");
    lv_obj_set_style_text_color(s_dlg_title, lv_palette_main(LV_PALETTE_RED), 0);
    lv_label_set_text(s_dlg_name, s_del_is_dir ? "The folder is not empty or is in use."
                                               : "The file is in use, or the card is write-protected.");
    if (s_dlg_del_btn) lv_obj_add_flag(s_dlg_del_btn, LV_OBJ_FLAG_HIDDEN);
    if (s_dlg_cancel_lbl) lv_label_set_text(s_dlg_cancel_lbl, "Close");
}

static void dlg_delete_cb(lv_event_t *e) {
    (void)e;
    if (s_dlg_action_pending) return;
    s_dlg_action_pending = true;
    lv_async_call(dlg_delete_async, NULL);
}

static void dlg_open(const entry_t *en) {
    if (s_dlg || !s_list) return;
    int n = snprintf(s_del_path, sizeof(s_del_path), "%s/%s", s_dir, en->name);
    if (n < 0 || (size_t)n >= sizeof(s_del_path)) {
        ESP_LOGW(TAG, "path too long, cannot delete %s", en->name);
        return;
    }
    s_del_is_dir = en->is_dir;

    lv_obj_t *parent = lv_obj_get_parent(s_list);
    s_dlg = lv_obj_create(parent);
    lv_obj_remove_style_all(s_dlg);
    lv_obj_set_size(s_dlg, 410, 502);
    lv_obj_set_pos(s_dlg, 0, 0);
    lv_obj_set_style_bg_color(s_dlg, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_dlg, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_dlg, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_dlg, LV_OBJ_FLAG_CLICKABLE);        // swallows touches so nothing underneath is hit
    lv_obj_move_foreground(s_dlg);

    s_dlg_title = lv_label_create(s_dlg);
    lv_label_set_text(s_dlg_title, en->is_dir ? "Delete this folder?" : "Delete this file?");
    lv_obj_set_style_text_font(s_dlg_title, ROW_FONT, 0);
    lv_obj_set_style_text_color(s_dlg_title, lv_color_white(), 0);
    lv_obj_set_style_text_align(s_dlg_title, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_dlg_title, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(s_dlg_title, 340);
    lv_obj_align(s_dlg_title, LV_ALIGN_TOP_MID, 0, 70);

    s_dlg_name = lv_label_create(s_dlg);
    lv_label_set_text(s_dlg_name, en->name);
    lv_obj_set_style_text_font(s_dlg_name, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_dlg_name, lv_color_make(200, 200, 205), 0);
    lv_obj_set_style_text_align(s_dlg_name, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_dlg_name, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(s_dlg_name, 340);
    lv_obj_set_height(s_dlg_name, 160);                   // very long names are cut, the buttons stay in place
    lv_obj_align(s_dlg_name, LV_ALIGN_TOP_MID, 0, 150);

    s_dlg_del_btn = lv_button_create(s_dlg);
    lv_obj_set_size(s_dlg_del_btn, 170, 76);
    lv_obj_align(s_dlg_del_btn, LV_ALIGN_BOTTOM_LEFT, 24, -70);
    lv_obj_set_style_bg_color(s_dlg_del_btn, lv_color_make(200, 40, 40), 0);
    lv_obj_t *dl = lv_label_create(s_dlg_del_btn);
    lv_label_set_text(dl, "Delete");
    lv_obj_set_style_text_font(dl, &lv_font_montserrat_20, 0);
    lv_obj_center(dl);
    lv_obj_add_event_cb(s_dlg_del_btn, dlg_delete_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *cb = lv_button_create(s_dlg);
    lv_obj_set_size(cb, 170, 76);
    lv_obj_align(cb, LV_ALIGN_BOTTOM_RIGHT, -24, -70);
    lv_obj_set_style_bg_color(cb, lv_color_make(70, 70, 78), 0);
    s_dlg_cancel_lbl = lv_label_create(cb);
    lv_label_set_text(s_dlg_cancel_lbl, "Cancel");
    lv_obj_set_style_text_font(s_dlg_cancel_lbl, &lv_font_montserrat_20, 0);
    lv_obj_center(s_dlg_cancel_lbl);
    lv_obj_add_event_cb(cb, dlg_cancel_cb, LV_EVENT_CLICKED, NULL);
}

// A new press clears the "long press handled" mark; a long press on a file / folder row opens the confirmation.
static void row_event_cb(lv_event_t *e) {
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_PRESSED) { s_long_fired = false; return; }
    if (code != LV_EVENT_LONG_PRESSED) return;

    intptr_t idx = (intptr_t)lv_event_get_user_data(e);
    if (idx < 0 || idx >= s_count || s_dlg) return;
    s_long_fired = true;                                  // the release that follows must not open the file
    dlg_open(&s_entries[idx]);
}

static lv_obj_t *add_btn(const char *symbol, const char *text, intptr_t code) {
    lv_obj_t *b = lv_list_add_button(s_list, symbol, text);
    lv_obj_set_height(b, ROW_H);
    lv_obj_set_style_text_font(b, ROW_FONT, 0);                 // symbol and file name
    // SHORT_CLICKED: released without a long press (a long press deletes, see above)
    lv_obj_add_event_cb(b, click_cb, LV_EVENT_SHORT_CLICKED, (void *)code);
    if (code >= CODE_ENTRY0 && code < CODE_PARENT) {
        lv_obj_add_event_cb(b, row_event_cb, LV_EVENT_PRESSED, (void *)code);
        lv_obj_add_event_cb(b, row_event_cb, LV_EVENT_LONG_PRESSED, (void *)code);
    }
    return b;
}

static void build(void) {
    if (!s_list) return;
    lv_obj_clean(s_list);
    read_page();

    if (at_root() && s_page == 0) {
        ESP_LOGI(TAG, "[UI] Displaying virtual diagnostics channels on root layout");
        add_btn(LV_SYMBOL_AUDIO, " [TEST] Sine 1000Hz (16kHz Mono)", CODE_SINE);
        add_btn(LV_SYMBOL_AUDIO, " [TEST] Square 440Hz (16kHz Mono)", CODE_SQUARE);
    }
    if (!at_root()) add_btn(LV_SYMBOL_DIRECTORY, ".. [Parent]", CODE_PARENT);
    if (s_page > 0) add_btn(LV_SYMBOL_UP, "Previous page", CODE_PREV);

    for (int i = 0; i < s_count; i++) add_btn(symbol_for(&s_entries[i]), s_entries[i].name, CODE_ENTRY0 + i);

    if (s_has_more) add_btn(LV_SYMBOL_DOWN, "Next page", CODE_NEXT);
    if (s_page > 0 || s_has_more) {
        char info[40];
        snprintf(info, sizeof(info), "Page %d", s_page + 1);
        lv_obj_t *pl = lv_list_add_text(s_list, info);
        lv_obj_set_style_text_font(pl, ROW_FONT, 0);
    }
    lv_obj_scroll_to_y(s_list, 0, LV_ANIM_OFF);
    ui_full_repaint();
}

static void go_up_one_folder(void) {
    char *slash = strrchr(s_dir, '/');
    if (slash && slash != s_dir) {
        *slash = '\0';
    } else {
        strlcpy(s_dir, ROOT_DIR, sizeof(s_dir));
    }
    if (strlen(s_dir) < strlen(ROOT_DIR)) {
        strlcpy(s_dir, ROOT_DIR, sizeof(s_dir));
    }
    s_page = 0;
}

static void action_cb(void *arg) {
    intptr_t code = (intptr_t)arg;
    s_action_pending = false;
    ESP_LOGD(TAG, "action code %d in %s, page %d, %d entries", (int)code, s_dir, s_page, s_count);
    if (s_dlg) return;                                    // the delete screen came up in the meantime

    switch (code) {
    case CODE_PARENT:  go_up_one_folder(); build(); return;
    case CODE_PREV:    if (s_page > 0) s_page--; build(); return;
    case CODE_NEXT:    s_page++; build(); return;
    case CODE_SINE:    if (s_ops.test_tone) s_ops.test_tone(0); return;
    case CODE_SQUARE:  if (s_ops.test_tone) s_ops.test_tone(1); return;
    default: break;
    }

    if (code < 0 || code >= s_count) return;
    const entry_t *en = &s_entries[code];

    char path[sizeof(s_dir) + sizeof(en->name) + 2];
    int n = snprintf(path, sizeof(path), "%s/%s", s_dir, en->name);
    if (n < 0 || (size_t)n >= sizeof(path)) {
        ESP_LOGW(TAG, "path too long, ignoring %s", en->name);
        return;
    }

    if (en->is_dir) {
        if (strlen(path) < sizeof(s_dir)) {
            strlcpy(s_dir, path, sizeof(s_dir));
            s_page = 0;
            build();
        } else {
            ESP_LOGW(TAG, "Directory path too deep, cannot open: %s", path);
        }
    } else if (s_ops.open_file) {
        vlog_trace(TAG, "file clicked: %s", path);
        s_ops.open_file(path);
    }
}

void file_browser_attach(lv_obj_t *list, const file_browser_ops_t *ops) {
    s_list = list;
    if (ops) s_ops = *ops;
    if (!list) return;

    // Rows stop STRIP_W px before the right edge. A finger on that strip lands on the list itself, not on a
    // row, so it only scrolls and can never select a file. A faint panel (below the transparent list) and a
    // wide scrollbar mark where to drag.
    lv_obj_set_style_pad_right(list, STRIP_W, 0);
    lv_obj_set_style_bg_opa(list, LV_OPA_TRANSP, 0);
    lv_obj_set_scroll_dir(list, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(list, LV_SCROLLBAR_MODE_ON);
    lv_obj_set_style_width(list, 12, LV_PART_SCROLLBAR);
    lv_obj_set_style_radius(list, 0, LV_PART_SCROLLBAR);
    lv_obj_set_style_bg_color(list, lv_color_hex(0x4FC3F7), LV_PART_SCROLLBAR);
    lv_obj_set_style_bg_opa(list, LV_OPA_80, LV_PART_SCROLLBAR);

    lv_obj_update_layout(list);
    lv_obj_t *strip = lv_obj_create(lv_obj_get_parent(list));
    lv_obj_remove_style_all(strip);
    lv_obj_set_size(strip, STRIP_W, lv_obj_get_height(list));
    lv_obj_align_to(strip, list, LV_ALIGN_RIGHT_MID, 0, 0);
    lv_obj_set_style_bg_color(strip, lv_color_hex(0x141B25), 0);
    lv_obj_set_style_bg_opa(strip, LV_OPA_COVER, 0);
    lv_obj_remove_flag(strip, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_move_to_index(strip, 0);                             // behind the list
}

void file_browser_show(void) { build(); }

bool file_browser_back(void) {
    if (s_dlg) { dlg_close_now(); return true; }                // the delete screen closes first
    if (s_page > 0) { s_page--; build(); return true; }
    if (at_root()) return false;
    go_up_one_folder();
    build();
    return true;
}

const char *file_browser_dir(void) { return s_dir; }
