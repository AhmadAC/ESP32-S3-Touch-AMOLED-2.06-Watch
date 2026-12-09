// File: Smartwatch_OS/main/camera_ble.c
//
// BLE transport: the watch scans for the camera (service UUID or name prefix),
// connects, enables notifications on the video characteristic and feeds every
// notification (one "CV" v2 packet each) into camera_rx_v2_packet().
#include "camera_ble.h"
#include "camera_recv.h"
#include "phone_link.h"
#include "esp_log.h"
#include <string.h>

#if defined(CONFIG_BT_NIMBLE_ENABLED) && defined(CONFIG_BT_NIMBLE_ROLE_CENTRAL)

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "os/os_mbuf.h"
#include "services/gap/ble_svc_gap.h"

static const char *TAG = "CAM_BLE";

// UUIDs: NimBLE wants little-endian byte order, i.e. the string reversed.
static const ble_uuid128_t SVC_UUID = BLE_UUID128_INIT(
    0xde, 0xc0, 0xc4, 0xa7, 0x57, 0x5e, 0x11, 0x9c, 0x5b, 0x4f, 0x0e, 0x3a, 0x01, 0x00, 0x1c, 0x7d);
static const ble_uuid128_t CHR_UUID = BLE_UUID128_INIT(
    0xde, 0xc0, 0xc4, 0xa7, 0x57, 0x5e, 0x11, 0x9c, 0x5b, 0x4f, 0x0e, 0x3a, 0x02, 0x00, 0x1c, 0x7d);

typedef enum { B_OFF, B_SCANNING, B_CONNECTING, B_DISCOVERING, B_STREAMING } ble_state_t;

static volatile ble_state_t s_state = B_OFF;
static bool     s_inited = false;
static bool     s_synced = false;
static volatile bool s_want = false;
static uint8_t  s_own_addr_type;
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;

static uint16_t s_svc_start, s_svc_end, s_chr_val, s_chr_end, s_cccd;
static bool     s_svc_found, s_chr_found;
static uint8_t  s_pkt[512];

static int gap_event_cb(struct ble_gap_event *event, void *arg);

bool camera_ble_available(void) { return phone_link_bt_enabled(); }   // off unless Bluetooth is on in Settings

const char *camera_ble_state(void)
{
    switch (s_state) {
        case B_SCANNING:    return "scanning";
        case B_CONNECTING:  return "connecting";
        case B_DISCOVERING: return "setting up";
        case B_STREAMING:   return "streaming";
        default:            return "off";
    }
}

static void start_scan(void)
{
    if (!s_want || !s_synced || s_conn != BLE_HS_CONN_HANDLE_NONE) return;
    struct ble_gap_disc_params dp;
    memset(&dp, 0, sizeof(dp));
    dp.filter_duplicates = 1;
    dp.passive = 0;                         // active: names often live in the scan response
    int rc = ble_gap_disc(s_own_addr_type, BLE_HS_FOREVER, &dp, gap_event_cb, NULL);
    if (rc == 0) { s_state = B_SCANNING; ESP_LOGI(TAG, "scanning for camera"); }
    else if (rc != BLE_HS_EALREADY) ESP_LOGW(TAG, "ble_gap_disc rc=%d", rc);
}

static void drop_link(void)
{
    if (s_conn != BLE_HS_CONN_HANDLE_NONE) ble_gap_terminate(s_conn, BLE_ERR_REM_USER_CONN_TERM);
}

static bool is_our_camera(const struct ble_hs_adv_fields *f)
{
    for (int i = 0; i < f->num_uuids128; i++)
        if (ble_uuid_cmp(&f->uuids128[i].u, &SVC_UUID.u) == 0) return true;
    size_t pl = strlen(CAM_BLE_NAME_PREFIX);
    if (f->name && f->name_len >= pl && memcmp(f->name, CAM_BLE_NAME_PREFIX, pl) == 0) return true;
    return false;
}

// ---- GATT discovery chain: service -> characteristic -> CCCD -> subscribe ----
static int on_subscribed(uint16_t conn, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg)
{
    if (err->status == 0) { s_state = B_STREAMING; ESP_LOGI(TAG, "subscribed, streaming"); }
    else { ESP_LOGW(TAG, "CCCD write failed: %d", err->status); drop_link(); }
    return 0;
}

static int on_disc_dsc(uint16_t conn, const struct ble_gatt_error *err, uint16_t chr_val_handle,
                       const struct ble_gatt_dsc *dsc, void *arg)
{
    if (err->status == 0) {
        if (ble_uuid_u16(&dsc->uuid.u) == BLE_GATT_DSC_CLT_CFG_UUID16) s_cccd = dsc->handle;
        return 0;
    }
    if (err->status == BLE_HS_EDONE) {
        if (s_cccd == 0) s_cccd = s_chr_val + 1;      // conventional position
        uint8_t on[2] = { 0x01, 0x00 };
        int rc = ble_gattc_write_flat(conn, s_cccd, on, sizeof(on), on_subscribed, NULL);
        if (rc != 0) { ESP_LOGW(TAG, "subscribe rc=%d", rc); drop_link(); }
    } else {
        drop_link();
    }
    return 0;
}

static int on_disc_chr(uint16_t conn, const struct ble_gatt_error *err, const struct ble_gatt_chr *chr, void *arg)
{
    if (err->status == 0) {
        if (s_chr_found && s_chr_end == 0) s_chr_end = chr->def_handle - 1;   // next characteristic ends ours
        if (!s_chr_found && ble_uuid_cmp(&chr->uuid.u, &CHR_UUID.u) == 0) {
            s_chr_val = chr->val_handle;
            s_chr_found = true;
        }
        return 0;
    }
    if (err->status == BLE_HS_EDONE && s_chr_found) {
        if (s_chr_end == 0) s_chr_end = s_svc_end;
        int rc = ble_gattc_disc_all_dscs(conn, s_chr_val, s_chr_end, on_disc_dsc, NULL);
        if (rc != 0) drop_link();
    } else {
        ESP_LOGW(TAG, "video characteristic not found");
        drop_link();
    }
    return 0;
}

static int on_disc_svc(uint16_t conn, const struct ble_gatt_error *err, const struct ble_gatt_svc *svc, void *arg)
{
    if (err->status == 0) {
        s_svc_start = svc->start_handle; s_svc_end = svc->end_handle; s_svc_found = true;
        return 0;
    }
    if (err->status == BLE_HS_EDONE && s_svc_found) {
        int rc = ble_gattc_disc_all_chrs(conn, s_svc_start, s_svc_end, on_disc_chr, NULL);
        if (rc != 0) drop_link();
    } else {
        ESP_LOGW(TAG, "camera service not found");
        drop_link();
    }
    return 0;
}

// ---- GAP events ----------------------------------------------------------------
static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        struct ble_hs_adv_fields f;
        if (ble_hs_adv_parse_fields(&f, event->disc.data, event->disc.length_data) != 0) return 0;
        if (!is_our_camera(&f) || !s_want) return 0;

        ble_gap_disc_cancel();
        struct ble_gap_conn_params cp;
        memset(&cp, 0, sizeof(cp));
        cp.scan_itvl = 0x0010; cp.scan_window = 0x0010;
        cp.itvl_min = 12; cp.itvl_max = 12;           // 15 ms: good throughput
        cp.latency = 0; cp.supervision_timeout = 400; // 4 s
        s_state = B_CONNECTING;
        int rc = ble_gap_connect(s_own_addr_type, &event->disc.addr, 5000, &cp, gap_event_cb, NULL);
        if (rc != 0) { ESP_LOGW(TAG, "ble_gap_connect rc=%d", rc); s_state = B_OFF; start_scan(); }
        return 0;
    }
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn = event->connect.conn_handle;
            s_state = B_DISCOVERING;
            s_svc_found = s_chr_found = false; s_chr_end = 0; s_cccd = 0;
            ble_gap_set_data_len(s_conn, 251, 2120);   // bigger link-layer packets
            ble_gattc_exchange_mtu(s_conn, NULL, NULL);
            int rc = ble_gattc_disc_svc_by_uuid(s_conn, &SVC_UUID.u, on_disc_svc, NULL);
            if (rc != 0) { ESP_LOGW(TAG, "service discovery rc=%d", rc); drop_link(); }
        } else {
            s_conn = BLE_HS_CONN_HANDLE_NONE;
            s_state = B_OFF;
            start_scan();
        }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "disconnected (reason %d)", event->disconnect.reason);
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        s_state = B_OFF;
        start_scan();                                  // no-op unless still wanted
        return 0;
    case BLE_GAP_EVENT_DISC_COMPLETE:
        if (s_state == B_SCANNING) { s_state = B_OFF; start_scan(); }
        return 0;
    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "MTU = %u", event->mtu.value);
        return 0;
    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint16_t n = OS_MBUF_PKTLEN(event->notify_rx.om);
        if (n > sizeof(s_pkt)) return 0;
        if (os_mbuf_copydata(event->notify_rx.om, 0, n, s_pkt) == 0)
            camera_rx_v2_packet(CAM_XPORT_BLE, s_pkt, n);
        return 0;
    }
    default:
        return 0;
    }
}

// ---- host lifecycle --------------------------------------------------------------
static void on_reset(int reason) { ESP_LOGW(TAG, "host reset, reason=%d", reason); s_synced = false; }

static void on_sync(void)
{
    if (ble_hs_util_ensure_addr(0) != 0) { ESP_LOGE(TAG, "no BLE address"); return; }
    if (ble_hs_id_infer_auto(0, &s_own_addr_type) != 0) { ESP_LOGE(TAG, "addr type"); return; }
    s_synced = true;
    ESP_LOGI(TAG, "BLE host synced");
    start_scan();
}

static void host_task(void *param)
{
    nimble_port_run();                 // returns only on nimble_port_stop()
    nimble_port_freertos_deinit();
}

void camera_ble_start(void)
{
    s_want = true;
    if (!s_inited && phone_link_ble_up()) {
        // phone_link.c already owns the NimBLE host (it runs from boot): just reuse it.
        s_inited = true;
        if (ble_hs_id_infer_auto(0, &s_own_addr_type) == 0) { s_synced = true; start_scan(); }
        return;
    }
    if (!s_inited) {
        esp_err_t e = nimble_port_init();
        if (e != ESP_OK) { ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(e)); s_want = false; return; }
        ble_hs_cfg.reset_cb = on_reset;
        ble_hs_cfg.sync_cb = on_sync;
        ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
        ble_att_set_preferred_mtu(247);
        ble_svc_gap_device_name_set("EspWatch");
        nimble_port_freertos_init(host_task);
        s_inited = true;
        return;                        // on_sync() will start the scan
    }
    start_scan();
}

void camera_ble_stop(void)
{
    s_want = false;
    if (!s_inited) return;
    ble_gap_disc_cancel();
    drop_link();
    s_state = B_OFF;
}

#else  // ---------------------------- NimBLE not enabled in sdkconfig ----------------------------

static const char *TAG = "CAM_BLE";
bool        camera_ble_available(void) { return false; }
void        camera_ble_start(void) { ESP_LOGW(TAG, "BLE requested but NimBLE is not enabled (see CAMERA_FIX_README.md)"); }
void        camera_ble_stop(void) {}
const char *camera_ble_state(void) { return "not built"; }

#endif
