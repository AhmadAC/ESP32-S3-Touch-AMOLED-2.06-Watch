// File: Smartwatch_OS/main/ancs_proto.h
//
// Apple Notification Center Service (ANCS) wire protocol: pure C, no NimBLE / FreeRTOS / LVGL,
// so it can be unit-tested on a PC. ancs_client.c does the Bluetooth part on top of this.
#ifndef ANCS_PROTO_H
#define ANCS_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// UUIDs, little-endian byte order as NimBLE's BLE_UUID128_INIT() wants them (a bare list of 16 bytes: no braces,
// so it works both in BLE_UUID128_INIT(...) and in  static const uint8_t x[16] = { ANCS_UUID_SVC_LE };).
#define ANCS_UUID_SVC_LE 0xd0,0x00,0x2d,0x12,0x1e,0x4b,0x0f,0xa4,0x99,0x4e,0xce,0xb5,0x31,0xf4,0x05,0x79
#define ANCS_UUID_NS_LE  0xbd,0x1d,0xa2,0x99,0xe6,0x25,0x58,0x8c,0xd9,0x42,0x01,0x63,0x0d,0x12,0xbf,0x9f
#define ANCS_UUID_CP_LE  0xd9,0xd9,0xaa,0xfd,0xbd,0x9b,0x21,0x98,0xa8,0x49,0xe1,0x45,0xf3,0xd8,0xd1,0x69
#define ANCS_UUID_DS_LE  0xfb,0x7b,0x7c,0xce,0x6a,0xb3,0x44,0xbe,0xb5,0x4b,0xd6,0x24,0xe9,0xc6,0xea,0x22

// Notification Source: EventID
#define ANCS_EVT_ADDED     0
#define ANCS_EVT_MODIFIED  1
#define ANCS_EVT_REMOVED   2
// Notification Source: EventFlags
#define ANCS_FLAG_SILENT       0x01
#define ANCS_FLAG_IMPORTANT    0x02
#define ANCS_FLAG_PREEXISTING  0x04
#define ANCS_FLAG_POS_ACTION   0x08
#define ANCS_FLAG_NEG_ACTION   0x10

// Field sizes (bytes incl. terminating 0) of the sanitised strings kept on the watch.
#define ANCS_APPID_LEN  64
#define ANCS_APPNAME_LEN 24
#define ANCS_TITLE_LEN  96      // bytes: UTF-8, a Chinese character takes 3
#define ANCS_BODY_LEN   400

// Maximum bytes we ask iOS for. Keep (title + body + app id + overhead) < ANCS_DS_BUF_LEN.
#define ANCS_REQ_TITLE_MAX 120
#define ANCS_REQ_BODY_MAX  380
#define ANCS_DS_BUF_LEN    1024

typedef struct {
    uint8_t  event;       // ANCS_EVT_*
    uint8_t  flags;       // ANCS_FLAG_*
    uint8_t  category;
    uint8_t  cat_count;
    uint32_t uid;
} ancs_ns_event_t;

typedef struct {
    bool     valid;       // false: iOS sent no (or an unparsable) date
    uint16_t year;
    uint8_t  month, day, hour, min;
} ancs_date_t;

typedef struct {
    uint32_t    uid;
    char        appid[ANCS_APPID_LEN];
    char        title[ANCS_TITLE_LEN];
    char        body[ANCS_BODY_LEN];
    ancs_date_t date;
} ancs_attrs_t;

typedef enum { ANCS_DS_NEED_MORE = 0, ANCS_DS_DONE = 1, ANCS_DS_ERROR = -1 } ancs_ds_result_t;

// Notification Source packet (exactly 8 bytes) -> event. false if malformed.
bool ancs_proto_parse_ns(const uint8_t *d, size_t n, ancs_ns_event_t *ev);

// Control Point requests. Return the number of bytes written (0 if `cap` is too small).
size_t ancs_proto_build_get_notif(uint8_t *out, size_t cap, uint32_t uid);     // AppId, Title, Message, Date
size_t ancs_proto_build_get_app(uint8_t *out, size_t cap, const char *appid);  // display name

// Data Source reassembly: call after every appended chunk with everything received so far.
ancs_ds_result_t ancs_proto_parse_notif_attrs(const uint8_t *buf, size_t len, ancs_attrs_t *out);
ancs_ds_result_t ancs_proto_parse_app_attrs(const uint8_t *buf, size_t len,
                                            char *appid, size_t appid_cap, char *name, size_t name_cap);

// Which non-ASCII characters can the display font draw? Without a filter only ASCII is kept. ancs_client.c installs
// cjk_font_has() (Chinese font). Characters the filter accepts stay UTF-8; the others are replaced as below.
void ancs_proto_set_glyph_filter(bool (*has_glyph)(uint32_t codepoint));

// Cleans notification text for the display. Keeps ASCII and every character the glyph filter accepts (as UTF-8);
// typographic quotes/dashes the font lacks are mapped to ASCII, other unsupported characters become one '?'
// (emoji and invisible characters are dropped), control characters become spaces, runs of whitespace collapse,
// a UTF-8 sequence cut off at the end (iOS truncates by bytes) is dropped. Always 0-terminated, never writes past cap
// and never splits a character.
void ancs_proto_sanitize(char *dst, size_t cap, const char *src, size_t srclen);

// "yyyyMMdd'T'HHmmSS" (iPhone local time) -> date.
bool ancs_proto_parse_date(const char *s, size_t n, ancs_date_t *d);
// "14:05" if the date is today (today_y/m/d = the watch's local date), else "Dec 9 14:05". "" if !d->valid.
void ancs_proto_format_time(const ancs_date_t *d, int today_y, int today_m, int today_d, char *out, size_t cap);

// "com.apple.MobileSMS" -> "Messages"; unknown ids -> last meaningful component, capitalised ("Slack").
void ancs_proto_default_app_name(const char *appid, char *out, size_t cap);

#endif // ANCS_PROTO_H
