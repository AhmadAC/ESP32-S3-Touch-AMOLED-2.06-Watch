// File: Smartwatch_OS/main/ancs_client.c
//
// ANCS client on top of the NimBLE host that phone_link.c runs. See ancs_client.h.
//
// Threads:  * NimBLE host task : GAP / GATT callbacks (ancs_on_gap_event and the on_* callbacks below)
//           * ancs_wrk task    : request time-outs, NVS saving, waking the screen and showing the banner
//           * LVGL task        : reads the history through the ancs_notif_* / ancs_app_* getters (they copy)
// One mutex (s_mx) protects all state. It is never held while calling into NimBLE or LVGL.
#include "ancs_client.h"
#include "app_notify.h"
#include "cjk_font.h"
#include "hardware_button.h"
#include "low_power.h"
#include "ui_app.h"
#include "notify_dbg.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "bsp/esp-bsp.h"

static const char *TAG = "ANCS";

#if defined(CONFIG_BT_NIMBLE_ENABLED) && defined(CONFIG_BT_NIMBLE_ROLE_PERIPHERAL)
#define ANCS_HAVE_BLE 1
#include "nimble/nimble_port.h"
#include "host/ble_hs.h"
#include "os/os_mbuf.h"
#endif

#define NVS_NS        "smartwatch"
#define NVS_APPS_KEY  "ancs_apps1"       // blob of ancs_app_t[]; the "1" is the struct version
#define REQ_TIMEOUT_MS 4000
#define QUEUE_LEN     16
#define WAKE_SCREEN   1                  // 1: a new (non-silent) notification switches the screen on

typedef enum { ST_NONE, ST_PAIRING, ST_DISCOVER, ST_READY, ST_DENIED } ancs_state_t;
typedef enum { REQ_NONE, REQ_NOTIF, REQ_APP } req_t;

static SemaphoreHandle_t s_mx;
#define LOCK()   xSemaphoreTake(s_mx, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_mx)

static TaskHandle_t s_wrk;
static ancs_notif_t *s_store;            // oldest .. newest
static int           s_cnt;
static ancs_app_t    s_apps[ANCS_MAX_APPS];
static int           s_app_cnt;
static bool          s_apps_dirty;
static uint32_t      s_gen = 1;

static volatile ancs_state_t s_state = ST_NONE;
static req_t   s_req = REQ_NONE;
static uint32_t s_req_ms;
static uint8_t s_ds[ANCS_DS_BUF_LEN];
static size_t  s_ds_len;
static uint32_t s_cur_uid;
static uint8_t  s_cur_event, s_cur_flags, s_cur_cat;
static ancs_attrs_t s_cur;
static struct { uint32_t uid; uint8_t event, flags, cat; } s_q[QUEUE_LEN];
static int s_qn;
static bool     s_popup_pending;
static uint32_t s_popup_uid;

static inline uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// ================================================================================================
// History + app list (all *_locked functions expect s_mx to be held)
// ================================================================================================
static int app_find_locked(const char *appid) {
    for (int i = 0; i < s_app_cnt; i++) if (strcmp(s_apps[i].appid, appid) == 0) return i;
    return -1;
}

static int app_register_locked(const char *appid, const char *name) {
    int i = app_find_locked(appid);
    if (i >= 0) {
        if (name && name[0] && strcmp(s_apps[i].name, name) != 0) {
            snprintf(s_apps[i].name, sizeof(s_apps[i].name), "%s", name);
            s_apps_dirty = true; s_gen++;
        }
        return i;
    }
    if (s_app_cnt >= ANCS_MAX_APPS) {                       // full: forget the oldest app that is not muted
        int v = 0;
        for (int k = 0; k < s_app_cnt; k++) if (!s_apps[k].muted) { v = k; break; }
        memmove(&s_apps[v], &s_apps[v + 1], (size_t)(s_app_cnt - v - 1) * sizeof(s_apps[0]));
        s_app_cnt--;
    }
    ancs_app_t *a = &s_apps[s_app_cnt];
    memset(a, 0, sizeof(*a));
    snprintf(a->appid, sizeof(a->appid), "%s", appid);
    if (name && name[0]) snprintf(a->name, sizeof(a->name), "%s", name);
    else ancs_proto_default_app_name(appid, a->name, sizeof(a->name));
    s_apps_dirty = true; s_gen++;
    return s_app_cnt++;
}

static void store_remove_idx_locked(int i) {
    memmove(&s_store[i], &s_store[i + 1], (size_t)(s_cnt - i - 1) * sizeof(s_store[0]));
    s_cnt--;
}

static int store_find_locked(uint32_t uid) {
    for (int i = 0; i < s_cnt; i++) if (s_store[i].uid == uid) return i;
    return -1;
}

// The notification attributes in s_cur are complete and the app is known: filter, store, maybe pop up.
static void finish_notif_locked(void) {
    int ai = s_cur.appid[0] ? app_register_locked(s_cur.appid, NULL) : -1;
    if (ai >= 0 && s_apps[ai].muted) { ESP_LOGI(TAG, "muted app %s: dropped", s_cur.appid); ndbg("ANCS notif uid=%u app=%s DROPPED: app is muted", (unsigned)s_cur.uid, s_cur.appid); return; }

    ancs_notif_t n;
    memset(&n, 0, sizeof(n));
    n.uid = s_cur.uid;
    snprintf(n.appid, sizeof(n.appid), "%s", s_cur.appid);
    if (ai >= 0) snprintf(n.app, sizeof(n.app), "%s", s_apps[ai].name);
    else snprintf(n.app, sizeof(n.app), "App");
    snprintf(n.title, sizeof(n.title), "%s", s_cur.title);
    snprintf(n.body, sizeof(n.body), "%s", s_cur.body);
    n.flags = s_cur_flags;
    n.category = s_cur_cat;
    n.date = s_cur.date;
    if (!n.date.valid) {                                    // iOS sent no date: use the watch clock
        time_t t = time(NULL);
        struct tm tm;
        localtime_r(&t, &tm);
        n.date.valid = true;
        n.date.year = (uint16_t)(tm.tm_year + 1900); n.date.month = (uint8_t)(tm.tm_mon + 1);
        n.date.day = (uint8_t)tm.tm_mday; n.date.hour = (uint8_t)tm.tm_hour; n.date.min = (uint8_t)tm.tm_min;
    }

    int old = store_find_locked(n.uid);
    bool is_new = (old < 0);
    if (old >= 0) {                                         // "modified": update in place, no new pop-up
        s_store[old] = n;
    } else {
        if (s_cnt >= ANCS_MAX_NOTIFS) store_remove_idx_locked(0);
        s_store[s_cnt++] = n;
    }
    s_gen++;
    if (is_new && !(n.flags & ANCS_FLAG_SILENT)) {
        s_popup_pending = true;
        s_popup_uid = n.uid;
        if (s_wrk) xTaskNotifyGive(s_wrk);
    }
    ESP_LOGI(TAG, "notif %u [%s] \"%s\"", (unsigned)n.uid, n.app, n.title);
    ndbg("ANCS notif uid=%u STORED app=%s(%s) flags=0x%02X cat=%u new=%d silent=%d popup=%d title_len=%u body_len=%u",
         (unsigned)n.uid, n.app, n.appid, n.flags, n.category, is_new, !!(n.flags & ANCS_FLAG_SILENT),
         (is_new && !(n.flags & ANCS_FLAG_SILENT)), (unsigned)strlen(n.title), (unsigned)strlen(n.body));
}

// ---- public getters --------------------------------------------------------------------------
uint32_t ancs_generation(void) { return s_gen; }
int ancs_notif_count(void) { LOCK(); int n = s_cnt; UNLOCK(); return n; }

bool ancs_notif_get(int idx, ancs_notif_t *out) {
    bool ok = false;
    LOCK();
    if (idx >= 0 && idx < s_cnt && out) { *out = s_store[s_cnt - 1 - idx]; ok = true; }
    UNLOCK();
    return ok;
}

bool ancs_notif_find(uint32_t uid, ancs_notif_t *out) {
    bool ok = false;
    LOCK();
    int i = store_find_locked(uid);
    if (i >= 0 && out) { *out = s_store[i]; ok = true; }
    UNLOCK();
    return ok;
}

void ancs_notif_delete(uint32_t uid) {
    LOCK();
    int i = store_find_locked(uid);
    if (i >= 0) { store_remove_idx_locked(i); s_gen++; }
    UNLOCK();
}

void ancs_notif_clear(void) { LOCK(); s_cnt = 0; s_gen++; UNLOCK(); }

int ancs_app_count(void) { LOCK(); int n = s_app_cnt; UNLOCK(); return n; }

bool ancs_app_get(int idx, ancs_app_t *out) {
    bool ok = false;
    LOCK();
    if (idx >= 0 && idx < s_app_cnt && out) { *out = s_apps[idx]; ok = true; }
    UNLOCK();
    return ok;
}

bool ancs_app_is_muted(const char *appid) {
    bool m = false;
    LOCK();
    int i = appid ? app_find_locked(appid) : -1;
    if (i >= 0) m = s_apps[i].muted;
    UNLOCK();
    return m;
}

void ancs_app_set_muted(const char *appid, bool muted) {
    if (!appid) return;
    LOCK();
    int i = app_find_locked(appid);
    if (i >= 0) {
        s_apps[i].muted = muted;
        s_apps_dirty = true;
        if (muted) for (int k = s_cnt - 1; k >= 0; k--) if (strcmp(s_store[k].appid, appid) == 0) store_remove_idx_locked(k);
        s_gen++;
    }
    UNLOCK();
    if (s_wrk) xTaskNotifyGive(s_wrk);                      // the worker saves the list
}

// ---- NVS -------------------------------------------------------------------------------------
static void apps_load(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    size_t sz = 0;
    if (nvs_get_blob(h, NVS_APPS_KEY, NULL, &sz) == ESP_OK && sz >= sizeof(ancs_app_t)) {
        int n = (int)(sz / sizeof(ancs_app_t));
        if (n > ANCS_MAX_APPS) n = ANCS_MAX_APPS;
        sz = (size_t)n * sizeof(ancs_app_t);
        if (nvs_get_blob(h, NVS_APPS_KEY, s_apps, &sz) == ESP_OK) {
            s_app_cnt = n;
            for (int i = 0; i < n; i++) {                   // never trust flash contents: force terminators
                s_apps[i].appid[sizeof(s_apps[i].appid) - 1] = 0;
                s_apps[i].name[sizeof(s_apps[i].name) - 1] = 0;
            }
        }
    }
    nvs_close(h);
    ESP_LOGI(TAG, "%d apps loaded", s_app_cnt);
}

static void apps_save_if_dirty(void) {
    static ancs_app_t copy[ANCS_MAX_APPS];                  // only the worker task uses this
    int n = 0;
    LOCK();
    if (s_apps_dirty) { n = s_app_cnt; memcpy(copy, s_apps, (size_t)n * sizeof(copy[0])); s_apps_dirty = false; }
    UNLOCK();
    if (n == 0) return;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, NVS_APPS_KEY, copy, (size_t)n * sizeof(copy[0]));
        nvs_commit(h);
        nvs_close(h);
    }
}

#ifdef ANCS_HAVE_BLE
// ================================================================================================
// GATT client
// ================================================================================================
static const ble_uuid128_t U_SVC = BLE_UUID128_INIT(ANCS_UUID_SVC_LE);
static const ble_uuid128_t U_NS  = BLE_UUID128_INIT(ANCS_UUID_NS_LE);
static const ble_uuid128_t U_CP  = BLE_UUID128_INIT(ANCS_UUID_CP_LE);
static const ble_uuid128_t U_DS  = BLE_UUID128_INIT(ANCS_UUID_DS_LE);

static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_svc_start, s_svc_end;
static uint16_t s_ns_val, s_cp_val, s_ds_val;
static uint16_t s_ns_cccd, s_ds_cccd;
static struct { uint16_t def, val; int8_t which; } s_chr[6];   // which: 0 NS, 1 CP, 2 DS, -1 other
static int s_nchr;
static bool s_svc_found;
static int  s_sec_retry;
static int  s_disc_retry;
static uint32_t s_retry_at_ms;
static uint32_t s_state_ms;                    // when the current ST_PAIRING / ST_DISCOVER state began (watchdog in worker())
static int      s_sec_kicks;                   // security requests re-sent by the watchdog on this connection

static void pump(void);
static void start_discovery(void);

static void reset_link_locked(void) {
    s_conn = BLE_HS_CONN_HANDLE_NONE;
    s_state = ST_NONE;
    s_req = REQ_NONE;
    s_qn = 0;
    s_ds_len = 0;
    s_ns_val = s_cp_val = s_ds_val = s_ns_cccd = s_ds_cccd = 0;
    s_sec_retry = s_disc_retry = 0;
    s_sec_kicks = 0;
}

static bool is_auth_err(int st) {      // ATT errors arrive as 0x100 + code: 0x05 authentication, 0x08 authorisation, 0x0F encryption
    if (st < 0x100) return false;
    int c = st & 0xFF;
    return c == 0x05 || c == 0x08 || c == 0x0F;
}

// ---- requests --------------------------------------------------------------------------------
static int on_cp_write(uint16_t conn, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg);

static void app_lookup_failed(void) {                      // no display name from iOS: derive one from the bundle id
    LOCK();
    if (s_req == REQ_APP) {
        char nm[ANCS_APPNAME_LEN];
        ancs_proto_default_app_name(s_cur.appid, nm, sizeof(nm));
        app_register_locked(s_cur.appid, nm);
        finish_notif_locked();
        s_req = REQ_NONE;
    }
    UNLOCK();
    pump();
}

static void send_get_app(void) {
    uint8_t req[ANCS_APPID_LEN + 4];
    LOCK();
    size_t n = ancs_proto_build_get_app(req, sizeof(req), s_cur.appid);
    uint16_t conn = s_conn, h = s_cp_val;
    UNLOCK();
    if (n == 0 || ble_gattc_write_flat(conn, h, req, (uint16_t)n, on_cp_write, NULL) != 0) app_lookup_failed();
}

static void pump(void) {
    uint8_t req[24];
    LOCK();
    if (s_state != ST_READY || s_req != REQ_NONE || s_qn == 0) { UNLOCK(); return; }
    s_cur_uid = s_q[0].uid; s_cur_event = s_q[0].event; s_cur_flags = s_q[0].flags; s_cur_cat = s_q[0].cat;
    memmove(&s_q[0], &s_q[1], (size_t)(s_qn - 1) * sizeof(s_q[0]));
    s_qn--;
    size_t n = ancs_proto_build_get_notif(req, sizeof(req), s_cur_uid);
    s_req = REQ_NOTIF; s_ds_len = 0; s_req_ms = now_ms();
    uint16_t conn = s_conn, h = s_cp_val;
    UNLOCK();
    int rc = ble_gattc_write_flat(conn, h, req, (uint16_t)n, on_cp_write, NULL);
    ndbg("ANCS get-notif-attrs uid=%u sent rc=%d", (unsigned)s_cur_uid, rc);
    if (rc != 0) {
        ESP_LOGW(TAG, "control point write rc=%d", rc);
        LOCK(); if (s_req == REQ_NOTIF) s_req = REQ_NONE; UNLOCK();
        if (s_wrk) xTaskNotifyGive(s_wrk);                  // the worker retries on its next tick
    }
}

static int on_cp_write(uint16_t conn, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg) {
    (void)conn; (void)attr; (void)arg;
    if (err->status == 0) return 0;                          // answer follows on the Data Source
    ESP_LOGW(TAG, "control point error %d", err->status);
    ndbg("ANCS control point write ERROR status=%d (0x%X)", err->status, (unsigned)err->status);
    LOCK();
    req_t r = s_req;
    if (r == REQ_NOTIF) s_req = REQ_NONE;
    UNLOCK();
    if (r == REQ_APP) app_lookup_failed(); else pump();
    return 0;
}

// ---- Data Source / Notification Source ---------------------------------------------------------
static void on_ds(const uint8_t *d, size_t n) {
    bool want_app = false;
    ndbg_hex("ANCS DS rx", d, n);
    LOCK();
    if (s_req == REQ_NONE) { UNLOCK(); return; }
    if (s_ds_len + n > sizeof(s_ds)) {
        ESP_LOGW(TAG, "data source overflow");
        ndbg("ANCS data source OVERFLOW (have %u + %u)", (unsigned)s_ds_len, (unsigned)n);
        bool was_app = (s_req == REQ_APP);
        if (!was_app) s_req = REQ_NONE;                      // (an app lookup is finished by app_lookup_failed)
        UNLOCK();
        if (was_app) app_lookup_failed(); else pump();
        return;
    }
    memcpy(s_ds + s_ds_len, d, n);
    s_ds_len += n;

    if (s_req == REQ_NOTIF) {
        ancs_ds_result_t r = ancs_proto_parse_notif_attrs(s_ds, s_ds_len, &s_cur);
        if (r == ANCS_DS_NEED_MORE) { UNLOCK(); return; }
        if (r == ANCS_DS_ERROR || s_cur.uid != s_cur_uid) {
            ndbg("ANCS DS parse %s (got uid=%u expected %u): notification skipped", r == ANCS_DS_ERROR ? "ERROR" : "UID MISMATCH", (unsigned)s_cur.uid, (unsigned)s_cur_uid);
            s_req = REQ_NONE; UNLOCK(); pump(); return; }
        if (s_cur.appid[0] && app_find_locked(s_cur.appid) < 0) {
            s_req = REQ_APP; s_ds_len = 0; s_req_ms = now_ms();   // unknown app: ask iOS for its name first
            want_app = true;
        } else {
            finish_notif_locked();
            s_req = REQ_NONE;
        }
    } else {
        char id[ANCS_APPID_LEN], nm[ANCS_APPNAME_LEN];
        ancs_ds_result_t r = ancs_proto_parse_app_attrs(s_ds, s_ds_len, id, sizeof(id), nm, sizeof(nm));
        if (r == ANCS_DS_NEED_MORE) { UNLOCK(); return; }
        if (r != ANCS_DS_DONE || nm[0] == 0) ancs_proto_default_app_name(s_cur.appid, nm, sizeof(nm));
        app_register_locked(s_cur.appid, nm);
        finish_notif_locked();
        s_req = REQ_NONE;
    }
    UNLOCK();
    if (want_app) send_get_app(); else pump();
}

static void on_ns(const uint8_t *d, size_t n) {
    ancs_ns_event_t ev;
    ndbg_hex("ANCS NS rx", d, n);
    if (!ancs_proto_parse_ns(d, n, &ev)) { ndbg("ANCS NS packet NOT parsed (ignored)"); return; }
    ndbg("ANCS NS event=%u uid=%u flags=0x%02X cat=%u%s", ev.event, (unsigned)ev.uid, ev.flags, ev.category,
         (ev.event != ANCS_EVT_REMOVED && (ev.flags & ANCS_FLAG_PREEXISTING)) ? "  -> PREEXISTING backlog, skipped" : "");
    LOCK();
    if (ev.event == ANCS_EVT_REMOVED) {                      // dismissed / answered on the iPhone
        int i = store_find_locked(ev.uid);
        if (i >= 0) { store_remove_idx_locked(i); s_gen++; }
        for (int k = 0; k < s_qn; k++) if (s_q[k].uid == ev.uid) { memmove(&s_q[k], &s_q[k + 1], (size_t)(s_qn - k - 1) * sizeof(s_q[0])); s_qn--; break; }
    } else if (!(ev.flags & ANCS_FLAG_PREEXISTING)) {        // pre-existing = the backlog iOS replays on every connect: skip
        bool dup = false;
        for (int k = 0; k < s_qn; k++) if (s_q[k].uid == ev.uid) dup = true;
        if (!dup && s_qn < QUEUE_LEN) {
            s_q[s_qn].uid = ev.uid; s_q[s_qn].event = ev.event; s_q[s_qn].flags = ev.flags; s_q[s_qn].cat = ev.category;
            s_qn++;
        } else if (!dup) {
            ESP_LOGW(TAG, "request queue full: notification %u skipped", (unsigned)ev.uid);
            ndbg("ANCS request queue FULL: uid=%u skipped", (unsigned)ev.uid);
        }
    }
    UNLOCK();
    pump();
}

// ---- discovery -------------------------------------------------------------------------------
static int on_subscribed(uint16_t conn, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg);
static int on_disc_dsc(uint16_t conn, const struct ble_gatt_error *err, uint16_t chr_val, const struct ble_gatt_dsc *dsc, void *arg);

static void denied(const char *why) {
    ESP_LOGW(TAG, "ANCS not available: %s", why);
    ndbg("ANCS DENIED: %s (disc_retry=%d, next retry in %s)", why, s_disc_retry, s_disc_retry < 6 ? "8 s" : "30 s");
    LOCK();
    s_state = ST_DENIED;
    s_retry_at_ms = now_ms() + (s_disc_retry < 6 ? 8000 : 30000);   // quick at first, then every 30 s
    UNLOCK();
}

// which: 2 = Data Source first, then 0 = Notification Source (Apple recommends this order)
static void find_cccd(uint16_t conn, int which) {
    uint16_t val = 0, end = s_svc_end;
    for (int i = 0; i < s_nchr; i++) {
        if (s_chr[i].which == which) {
            val = s_chr[i].val;
            if (i + 1 < s_nchr) end = (uint16_t)(s_chr[i + 1].def - 1);
        }
    }
    if (val == 0) { denied("characteristic missing"); return; }
    if (val >= end) {                                        // no room for a descriptor: assume the usual place
        uint16_t *c = (which == 2) ? &s_ds_cccd : &s_ns_cccd;
        *c = (uint16_t)(val + 1);
        on_disc_dsc(conn, &(struct ble_gatt_error){ .status = BLE_HS_EDONE }, val, NULL, (void *)(intptr_t)which);
        return;
    }
    if (ble_gattc_disc_all_dscs(conn, (uint16_t)(val + 1), end, on_disc_dsc, (void *)(intptr_t)which) != 0) denied("descriptor discovery");
}

static int on_subscribed(uint16_t conn, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg) {
    (void)attr;
    int which = (int)(intptr_t)arg;
    if (err->status != 0) {
        ESP_LOGW(TAG, "subscribe(%d) failed: %d", which, err->status);
        ndbg("ANCS subscribe(%s) FAILED status=%d (0x%X) auth_err=%d sec_retry=%d", which == 2 ? "DataSource" : "NotifSource", err->status, (unsigned)err->status, is_auth_err(err->status), s_sec_retry);
        if (is_auth_err(err->status) && s_sec_retry++ < 2) { ble_gap_security_initiate(conn); return 0; }
        denied("subscribe refused (allow notifications for this device in iOS Bluetooth settings)");
        return 0;
    }
    ndbg("ANCS subscribed %s OK", which == 2 ? "DataSource" : "NotifSource");
    if (which == 2) { find_cccd(conn, 0); return 0; }
    LOCK();
    s_state = ST_READY;
    s_disc_retry = 0;
    UNLOCK();
    ESP_LOGI(TAG, "ANCS ready");
    ndbg("ANCS READY: subscribed to Notification Source + Data Source (ns=%u ds=%u cp=%u)", s_ns_val, s_ds_val, s_cp_val);
    pump();
    return 0;
}

static int on_disc_dsc(uint16_t conn, const struct ble_gatt_error *err, uint16_t chr_val, const struct ble_gatt_dsc *dsc, void *arg) {
    (void)chr_val;
    int which = (int)(intptr_t)arg;
    uint16_t *cccd = (which == 2) ? &s_ds_cccd : &s_ns_cccd;
    if (err->status == 0) {
        if (dsc && ble_uuid_u16(&dsc->uuid.u) == BLE_GATT_DSC_CLT_CFG_UUID16) *cccd = dsc->handle;
        return 0;
    }
    if (err->status == BLE_HS_EDONE) {
        if (*cccd == 0) { uint16_t v = (which == 2) ? s_ds_val : s_ns_val; *cccd = (uint16_t)(v + 1); }
        uint8_t on[2] = { 0x01, 0x00 };
        if (ble_gattc_write_flat(conn, *cccd, on, sizeof(on), on_subscribed, (void *)(intptr_t)which) != 0) denied("CCCD write");
    } else {
        denied("descriptor discovery error");
    }
    return 0;
}

static int on_disc_chr(uint16_t conn, const struct ble_gatt_error *err, const struct ble_gatt_chr *chr, void *arg) {
    (void)arg;
    if (err->status == 0) {
        if (s_nchr < (int)(sizeof(s_chr) / sizeof(s_chr[0]))) {
            int8_t w = -1;
            if (ble_uuid_cmp(&chr->uuid.u, &U_NS.u) == 0) { w = 0; s_ns_val = chr->val_handle; }
            else if (ble_uuid_cmp(&chr->uuid.u, &U_CP.u) == 0) { w = 1; s_cp_val = chr->val_handle; }
            else if (ble_uuid_cmp(&chr->uuid.u, &U_DS.u) == 0) { w = 2; s_ds_val = chr->val_handle; }
            s_chr[s_nchr].def = chr->def_handle; s_chr[s_nchr].val = chr->val_handle; s_chr[s_nchr].which = w;
            s_nchr++;
        }
        return 0;
    }
    ndbg("ANCS characteristics done status=%d ns=%u cp=%u ds=%u", err->status, s_ns_val, s_cp_val, s_ds_val);
    if (err->status == BLE_HS_EDONE && s_ns_val && s_cp_val && s_ds_val) {
        find_cccd(conn, 2);
    } else {
        denied("ANCS characteristics missing");
    }
    return 0;
}

static int on_disc_svc(uint16_t conn, const struct ble_gatt_error *err, const struct ble_gatt_svc *svc, void *arg) {
    (void)arg;
    ndbg("ANCS service discovery status=%d (0x%X) found=%d", err->status, (unsigned)err->status, s_svc_found);
    if (err->status == 0) { s_svc_start = svc->start_handle; s_svc_end = svc->end_handle; s_svc_found = true; return 0; }
    if (err->status == BLE_HS_EDONE && s_svc_found) {
        s_nchr = 0;
        if (ble_gattc_disc_all_chrs(conn, s_svc_start, s_svc_end, on_disc_chr, NULL) != 0) denied("characteristic discovery");
    } else if (is_auth_err(err->status) && s_sec_retry++ < 2) {
        ble_gap_security_initiate(conn);
    } else {
        denied("service not found (iOS: Settings > Bluetooth > this device > Show Notifications)");
    }
    return 0;
}

static void start_discovery(void) {
    LOCK();
    uint16_t conn = s_conn;
    if (conn == BLE_HS_CONN_HANDLE_NONE) { UNLOCK(); return; }
    if (s_state == ST_DISCOVER && (uint32_t)(now_ms() - s_state_ms) < 2000) { UNLOCK(); return; }   // already started (ENC_CHANGE and the watchdog can race)
    s_state = ST_DISCOVER;
    s_state_ms = now_ms();
    ndbg("ANCS discovery START conn=%u", conn);
    s_svc_found = false;
    s_ns_cccd = s_ds_cccd = 0;
    s_ns_val = s_cp_val = s_ds_val = 0;
    UNLOCK();
    if (ble_gattc_disc_svc_by_uuid(conn, &U_SVC.u, on_disc_svc, NULL) != 0) denied("service discovery");
}

// ================================================================================================
// GAP events of the phone connection (called from phone_link.c's gap callback, host task)
// ================================================================================================
static void dbg_gap(struct ble_gap_event *ev) {
    struct ble_gap_conn_desc d;
    uint16_t h = BLE_HS_CONN_HANDLE_NONE;
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        ndbg("GAP CONNECT status=%d handle=%u", ev->connect.status, ev->connect.conn_handle);
        h = ev->connect.conn_handle; break;
    case BLE_GAP_EVENT_DISCONNECT:
        ndbg("GAP DISCONNECT reason=%d (0x%X; 0x208=link timeout 0x213=phone hung up 0x216=we hung up) handle=%u was: enc=%d bonded=%d itvl=%u lat=%u timeout=%u",
             ev->disconnect.reason, (unsigned)ev->disconnect.reason, ev->disconnect.conn.conn_handle,
             ev->disconnect.conn.sec_state.encrypted, ev->disconnect.conn.sec_state.bonded,
             ev->disconnect.conn.conn_itvl, ev->disconnect.conn.conn_latency, ev->disconnect.conn.supervision_timeout);
        return;
    case BLE_GAP_EVENT_CONN_UPDATE:
        ndbg("GAP CONN_UPDATE status=%d handle=%u", ev->conn_update.status, ev->conn_update.conn_handle);
        h = ev->conn_update.conn_handle; break;
    case BLE_GAP_EVENT_CONN_UPDATE_REQ:
        ndbg("GAP CONN_UPDATE_REQ (iPhone asks) itvl=%u-%u lat=%u timeout=%u", ev->conn_update_req.peer_params->itvl_min,
             ev->conn_update_req.peer_params->itvl_max, ev->conn_update_req.peer_params->latency,
             ev->conn_update_req.peer_params->supervision_timeout);
        return;
    case BLE_GAP_EVENT_ENC_CHANGE:
        ndbg("GAP ENC_CHANGE status=%d (0=encrypted OK) handle=%u", ev->enc_change.status, ev->enc_change.conn_handle);
        h = ev->enc_change.conn_handle; break;
    case BLE_GAP_EVENT_REPEAT_PAIRING:
        ndbg("GAP REPEAT_PAIRING: iPhone and watch disagree about the bond -> old bond deleted, pairing again");
        return;
    case BLE_GAP_EVENT_IDENTITY_RESOLVED:
        ndbg("GAP IDENTITY_RESOLVED");
        return;
    case BLE_GAP_EVENT_MTU:
        ndbg("GAP MTU handle=%u mtu=%u", ev->mtu.conn_handle, ev->mtu.value);
        return;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        ndbg("GAP ADV_COMPLETE (fast advertising window over -> slow advertising if nobody connected)");
        return;
    case BLE_GAP_EVENT_SUBSCRIBE:
        ndbg("GAP SUBSCRIBE attr=%u notify=%d", ev->subscribe.attr_handle, ev->subscribe.cur_notify);
        return;
    case BLE_GAP_EVENT_NOTIFY_RX:
        ndbg("GAP NOTIFY_RX attr=%u len=%u %s (ns=%u ds=%u)", ev->notify_rx.attr_handle,
             ev->notify_rx.om ? (unsigned)OS_MBUF_PKTLEN(ev->notify_rx.om) : 0u,
             ev->notify_rx.attr_handle == s_ns_val ? "=NotifSource" : ev->notify_rx.attr_handle == s_ds_val ? "=DataSource" : "=other",
             s_ns_val, s_ds_val);
        return;
    default:
        ndbg("GAP event type=%d", ev->type);
        return;
    }
    if (h != BLE_HS_CONN_HANDLE_NONE && ble_gap_conn_find(h, &d) == 0) {
        int bonds = -1;
        ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &bonds);
        ndbg("   link: enc=%d auth=%d bonded=%d itvl=%u(x1.25ms) lat=%u timeout=%u(x10ms) peer=%02X:%02X:%02X:%02X:%02X:%02X type=%u stored_bonds=%d",
             d.sec_state.encrypted, d.sec_state.authenticated, d.sec_state.bonded, d.conn_itvl, d.conn_latency,
             d.supervision_timeout, d.peer_ota_addr.val[5], d.peer_ota_addr.val[4], d.peer_ota_addr.val[3],
             d.peer_ota_addr.val[2], d.peer_ota_addr.val[1], d.peer_ota_addr.val[0], d.peer_ota_addr.type, bonds);
    }
}

void ancs_on_gap_event(struct ble_gap_event *ev) {
    if (!ev || !s_mx) return;
    dbg_gap(ev);
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status != 0) return;
        LOCK();
        reset_link_locked();
        s_conn = ev->connect.conn_handle;
        s_state = ST_PAIRING;
        s_state_ms = now_ms();
        UNLOCK();
        {   // iOS only lets a bonded device read notifications: make sure pairing happens (no-op if already encrypted)
            struct ble_gap_conn_desc d;
            if (ble_gap_conn_find(ev->connect.conn_handle, &d) == 0 && !d.sec_state.encrypted)
                ble_gap_security_initiate(ev->connect.conn_handle);
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        LOCK();
        reset_link_locked();
        UNLOCK();
        break;
    case BLE_GAP_EVENT_ENC_CHANGE:
        if (ev->enc_change.status == 0 && ev->enc_change.conn_handle == s_conn && s_state != ST_READY) start_discovery();
        break;
    case BLE_GAP_EVENT_NOTIFY_RX: {
        if (ev->notify_rx.conn_handle != s_conn || !ev->notify_rx.om) break;
        uint16_t h = ev->notify_rx.attr_handle;
        if (h != s_ns_val && h != s_ds_val) break;
        uint8_t buf[256];
        uint16_t n = OS_MBUF_PKTLEN(ev->notify_rx.om);
        if (n == 0 || n > sizeof(buf)) break;
        if (os_mbuf_copydata(ev->notify_rx.om, 0, n, buf) != 0) break;
        if (h == s_ns_val) on_ns(buf, n); else on_ds(buf, n);
        break;
    }
    default:
        break;
    }
}

bool ancs_linked(void) { return s_state == ST_READY; }

const char *ancs_status(void) {
    switch (s_state) {
    case ST_READY:    return "Linked";
    case ST_DENIED:   return "Allow ANCS";
    case ST_PAIRING:
    case ST_DISCOVER: return "Pairing";
    default:          return "No phone";
    }
}

#else   // ---- NimBLE peripheral role not enabled: the rest of the firmware still builds -----------------------
static void pump(void) {}
void ancs_on_gap_event(struct ble_gap_event *ev) { (void)ev; }
bool ancs_linked(void) { return false; }
const char *ancs_status(void) { return "BT n/a"; }
#endif

// ================================================================================================
// Worker task
// ================================================================================================
static void worker(void *arg) {
    (void)arg;
    static ancs_notif_t n;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        apps_save_if_dirty();

#ifdef ANCS_HAVE_BLE
        // request time-out: the iPhone did not answer
        bool timed_out = false, was_app = false, retry_disc = false;
        LOCK();
        if (s_req != REQ_NONE && (uint32_t)(now_ms() - s_req_ms) > REQ_TIMEOUT_MS) {
            timed_out = true; was_app = (s_req == REQ_APP);
            if (!was_app) s_req = REQ_NONE;
        }
        if (s_state == ST_DENIED && s_conn != BLE_HS_CONN_HANDLE_NONE &&
            (int32_t)(now_ms() - s_retry_at_ms) > 0) { if (s_disc_retry < 6) s_disc_retry++; retry_disc = true; }
        UNLOCK();
        // Watchdog for the connect -> encrypt -> discover sequence. Without it a single missed event leaves ANCS stuck on
        // "Pairing" until the phone disconnects (no notifications, nothing in the log):
        //  * link already encrypted but discovery never started (ENC_CHANGE missed)  -> start discovery now
        //  * not encrypted 8 s after connecting                                        -> ask for security again (3 times)
        //  * discovery silent for 15 s                                                  -> give up and let the normal retry run
        bool wd_disc = false, wd_sec = false, wd_stuck = false;
        uint16_t wd_conn = BLE_HS_CONN_HANDLE_NONE;
        LOCK();
        wd_conn = s_conn;
        if (s_state == ST_PAIRING && wd_conn != BLE_HS_CONN_HANDLE_NONE) wd_sec = true;
        else if (s_state == ST_DISCOVER && (uint32_t)(now_ms() - s_state_ms) > 15000) wd_stuck = true;
        UNLOCK();
        if (wd_sec) {
            struct ble_gap_conn_desc d;
            wd_sec = false;
            if (ble_gap_conn_find(wd_conn, &d) == 0) {
                if (d.sec_state.encrypted) wd_disc = true;
                else {
                    LOCK();
                    if ((uint32_t)(now_ms() - s_state_ms) > 8000 && s_sec_kicks < 3) { s_sec_kicks++; s_state_ms = now_ms(); wd_sec = true; }
                    UNLOCK();
                }
            }
        }
        if (wd_disc) { ndbg("ANCS watchdog: link is encrypted but discovery never started -> starting it"); start_discovery(); }
        if (wd_sec)  { ndbg("ANCS watchdog: still not encrypted -> asking for security again"); ble_gap_security_initiate(wd_conn); }
        if (wd_stuck) denied("discovery timed out");
        if (timed_out) { ndbg("ANCS request TIMED OUT after %d ms (iPhone did not answer)", REQ_TIMEOUT_MS); ESP_LOGW(TAG, "request timed out"); if (was_app) app_lookup_failed(); }
        if (retry_disc) { ndbg("ANCS retrying discovery"); start_discovery(); }     // e.g. the user just switched "Show Notifications" on in iOS
        pump();
#endif

        bool show = false;
        LOCK();
        if (s_popup_pending) {
            s_popup_pending = false;
            int i = store_find_locked(s_popup_uid);
            if (i >= 0) { n = s_store[i]; show = true; }
        }
        UNLOCK();
        if (!show) continue;

        ndbg("BANNER uid=%u: screen_was_on=%d lowpwr=%d", (unsigned)n.uid, (int)is_screen_on, low_power_active());
#if WAKE_SCREEN
        if (!is_screen_on) screen_set_on(true);    // also leaves low-power mode
        else ui_user_activity();
#endif
        ndbg("BANNER screen_now_on=%d lowpwr=%d lvgl_suspended=%d", (int)is_screen_on, low_power_active(), low_power_lvgl_suspended());
        if (bsp_display_lock(1000)) {
            notify_ui_banner(&n);
            bsp_display_unlock();
            ndbg("BANNER shown uid=%u", (unsigned)n.uid);
        } else {
            ndbg("BANNER FAILED: LVGL display lock timeout (1 s) uid=%u", (unsigned)n.uid);
        }
    }
}

void ancs_init(void) {
    if (s_mx) return;
    s_mx = xSemaphoreCreateMutex();
    s_store = heap_caps_calloc(ANCS_MAX_NOTIFS, sizeof(ancs_notif_t), MALLOC_CAP_SPIRAM);
    if (!s_store) s_store = calloc(ANCS_MAX_NOTIFS, sizeof(ancs_notif_t));
    if (!s_mx || !s_store) { ESP_LOGE(TAG, "out of memory"); s_mx = NULL; return; }
    ancs_proto_set_glyph_filter(cjk_font_has);          // keep Chinese text (UTF-8) instead of turning it into '?'
    apps_load();
    xTaskCreate(worker, "ancs_wrk", 6144, NULL, 3, &s_wrk);
    ESP_LOGI(TAG, "ANCS client ready");
}
