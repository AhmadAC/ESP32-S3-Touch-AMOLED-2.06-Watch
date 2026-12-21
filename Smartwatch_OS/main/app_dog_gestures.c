// File: Smartwatch_OS/main/app_dog_gestures.c
//
// Second screen of the Dog app: one button per dog gesture / action. The BOOT button switches between this screen and
// the drive screen (app_dog.c). The list scrolls vertically; a tap sends the gesture (the dog runs it once).
//
// Every gesture is one entry of GESTURES[]: to add one, add a DOG_G_* id (robot_link.h + dog_espnow.cpp on the dog),
// map it in run_gesture() on the dog, and add a line here.
#include "app_dog_internal.h"
#include "apps_hub.h"
#include "robot_link.h"
#include <stddef.h>

#define COL_X0     15
#define COL_X1     210
#define BTN_W      185
#define BTN_H      58
#define ROW_PITCH  66
#define LIST_TOP   30            // room for the hint line above the first row
#define SCR_W      410
#define PAGE_TOP   80            // below the header (Back button, title, link status)
#define PAGE_H     422

typedef struct {
    uint8_t     id;
    const char *label;
    uint32_t    col;
} gesture_btn_t;

#define C_POSE     0x1565C0      // posture
#define C_MOVE     0x2E7D32      // gaits
#define C_WAVE     0x7B1FA2      // waves
#define C_STRETCH  0x00796B      // stretches
#define C_SOUND    0xEF6C00      // speaker
#define C_STOP     0xB71C1C      // relax
#define C_MISC     0x455A64      // settings

static const gesture_btn_t GESTURES[] = {
    { DOG_G_STAND,          "STAND",        C_POSE    },
    { DOG_G_SIT,            "SIT",          C_POSE    },
    { DOG_G_RELAX,          "RELAX",        C_STOP    },
    { DOG_G_CRAWL,          "CRAWL",        C_MOVE    },
    { DOG_G_LEAP,           "LEAP",         C_MOVE    },
    // The dog's step animations walk the opposite way to their old names, so the labels are swapped to match.
    { DOG_G_STEP_BACK,      "STEP FWD",     C_MOVE    },
    { DOG_G_STEP_FWD,       "STEP BACK",    C_MOVE    },
    { DOG_G_WAVE_L,         "WAVE L",       C_WAVE    },
    { DOG_G_WAVE_R,         "WAVE R",       C_WAVE    },
    { DOG_G_WAVE_BL,        "BACK WAVE L",  C_WAVE    },
    { DOG_G_WAVE_BR,        "BACK WAVE R",  C_WAVE    },
    { DOG_G_STRETCH_DOWN,   "STRETCH DN",   C_STRETCH },
    { DOG_G_STRETCH_BACK,   "STRETCH BK",   C_STRETCH },
    { DOG_G_BARK,           "BARK",         C_SOUND   },
    { DOG_G_BEEP,           "BEEP",         C_SOUND   },
    { DOG_G_VOL_DOWN,       "VOL -",        C_SOUND   },
    { DOG_G_VOL_UP,         "VOL +",        C_SOUND   },
    { DOG_G_SENSOR_TOGGLE,  "SENSOR ON/OFF", C_MISC   },
};
#define N_GESTURES ((int)(sizeof(GESTURES) / sizeof(GESTURES[0])))

static lv_obj_t *s_hint = NULL;

static void gesture_cb(lv_event_t *e) {
    const gesture_btn_t *g = (const gesture_btn_t *)lv_event_get_user_data(e);
    if (!g) return;
    app_dog_send_gesture(g->id);
    if (s_hint) lv_label_set_text_fmt(s_hint, "BOOT: drive screen     Sent: %s", g->label);
}

lv_obj_t *app_dog_gestures_create(lv_obj_t *root) {
    lv_obj_t *page = lv_obj_create(root);
    lv_obj_remove_style_all(page);
    lv_obj_set_size(page, SCR_W, PAGE_H);
    lv_obj_set_pos(page, 0, PAGE_TOP);
    lv_obj_set_scroll_dir(page, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(page, LV_SCROLLBAR_MODE_OFF);
    lv_obj_add_flag(page, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

    s_hint = lv_label_create(page);
    lv_label_set_text(s_hint, "BOOT: drive screen");
    lv_obj_set_style_text_font(s_hint, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_hint, lv_color_hex(0x9AA5B8), 0);
    lv_obj_set_pos(s_hint, 20, 4);

    for (int i = 0; i < N_GESTURES; i++) {
        int col = i % 2, row = i / 2;
        lv_obj_t *b = apps_button(page, col ? COL_X1 : COL_X0, LIST_TOP + row * ROW_PITCH, BTN_W, BTN_H,
                                  lv_color_hex(GESTURES[i].col), GESTURES[i].label, &lv_font_montserrat_20);
        lv_obj_add_event_cb(b, gesture_cb, LV_EVENT_CLICKED, (void *)&GESTURES[i]);
    }

    int rows = (N_GESTURES + 1) / 2;
    lv_obj_t *pad = lv_obj_create(page);                    // empty spacer: room to scroll the last row clear of the screen edge
    lv_obj_remove_style_all(pad);
    lv_obj_set_size(pad, 1, 1);
    lv_obj_set_pos(pad, 0, LIST_TOP + rows * ROW_PITCH + 50);
    lv_obj_remove_flag(pad, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    return page;
}
