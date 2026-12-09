// File: Smartwatch_OS/main/ancs_client.h
//
// iPhone notifications on the watch through ANCS (Apple Notification Center Service).
// The watch stays the BLE peripheral that phone_link.c already runs; once the iPhone has bonded with it, the watch
// acts as ANCS *client* on that same connection: it subscribes to the iPhone's Notification Source / Data Source,
// asks for app id, title, message and date of every new notification, resolves the app's display name and keeps
// a short history. Notifications of muted apps are dropped. Needs Bluetooth switched on (Settings).
#ifndef ANCS_CLIENT_H
#define ANCS_CLIENT_H

#include <stdbool.h>
#include <stdint.h>
#include "ancs_proto.h"

#define ANCS_MAX_NOTIFS 24      // history kept in RAM (newest first in the UI)
#define ANCS_MAX_APPS   32      // apps remembered (with their mute flag) in NVS

typedef struct {
    uint32_t    uid;                         // ANCS notification uid
    char        appid[ANCS_APPID_LEN];       // e.g. "com.apple.MobileSMS"
    char        app[ANCS_APPNAME_LEN];       // e.g. "Messages"
    char        title[ANCS_TITLE_LEN];
    char        body[ANCS_BODY_LEN];
    ancs_date_t date;                        // iPhone time of the notification (watch time if iOS sent none)
    uint8_t     flags;                       // ANCS_FLAG_*
    uint8_t     category;
} ancs_notif_t;

typedef struct {
    char appid[ANCS_APPID_LEN];
    char name[ANCS_APPNAME_LEN];
    bool muted;
} ancs_app_t;

struct ble_gap_event;

void ancs_init(void);                                   // once, from phone_link_start()
void ancs_on_gap_event(struct ble_gap_event *ev);       // forward every GAP event of the phone connection (host task)

const char *ancs_status(void);                          // short text: "No phone" / "Pairing" / "Linked" / "Allow ANCS"
bool        ancs_linked(void);

// History (thread safe; the getters copy). Index 0 = newest.
uint32_t ancs_generation(void);                         // changes whenever history or app list changes
int      ancs_notif_count(void);
bool     ancs_notif_get(int idx, ancs_notif_t *out);
bool     ancs_notif_find(uint32_t uid, ancs_notif_t *out);
void     ancs_notif_delete(uint32_t uid);               // removes it on the watch only
void     ancs_notif_clear(void);

// Apps seen so far + mute switch (saved in NVS)
int      ancs_app_count(void);
bool     ancs_app_get(int idx, ancs_app_t *out);
bool     ancs_app_is_muted(const char *appid);
void     ancs_app_set_muted(const char *appid, bool muted);   // muting also removes that app's history

#endif // ANCS_CLIENT_H
