// File: Smartwatch_OS/main/ancs_proto.c
//
// ANCS wire format helpers. See ancs_proto.h. No dependencies on ESP-IDF.
#include "ancs_proto.h"
#include <stdio.h>
#include <string.h>

// ---- Notification Source ---------------------------------------------------------------------
bool ancs_proto_parse_ns(const uint8_t *d, size_t n, ancs_ns_event_t *ev) {
    if (!d || !ev || n != 8) return false;
    if (d[0] > ANCS_EVT_REMOVED) return false;
    ev->event     = d[0];
    ev->flags     = d[1];
    ev->category  = d[2];
    ev->cat_count = d[3];
    ev->uid       = (uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
    return true;
}

// ---- Control Point ---------------------------------------------------------------------------
size_t ancs_proto_build_get_notif(uint8_t *out, size_t cap, uint32_t uid) {
    // CommandID 0 | UID(4) | AppIdentifier(0) | Title(1)+maxlen(2) | Message(3)+maxlen(2) | Date(5)
    const size_t need = 1 + 4 + 1 + 3 + 3 + 1;
    if (!out || cap < need) return 0;
    size_t i = 0;
    out[i++] = 0x00;
    out[i++] = (uint8_t)(uid);
    out[i++] = (uint8_t)(uid >> 8);
    out[i++] = (uint8_t)(uid >> 16);
    out[i++] = (uint8_t)(uid >> 24);
    out[i++] = 0;                                              // AppIdentifier
    out[i++] = 1; out[i++] = ANCS_REQ_TITLE_MAX & 0xFF; out[i++] = ANCS_REQ_TITLE_MAX >> 8;   // Title
    out[i++] = 3; out[i++] = ANCS_REQ_BODY_MAX & 0xFF;  out[i++] = ANCS_REQ_BODY_MAX >> 8;    // Message
    out[i++] = 5;                                              // Date
    return i;
}

size_t ancs_proto_build_get_app(uint8_t *out, size_t cap, const char *appid) {
    // CommandID 1 | AppIdentifier (0-terminated) | attribute 0 (DisplayName)
    if (!out || !appid) return 0;
    size_t l = strlen(appid);
    if (l == 0 || cap < 1 + l + 1 + 1) return 0;
    out[0] = 0x01;
    memcpy(out + 1, appid, l + 1);
    out[1 + l + 1] = 0;
    return 1 + l + 1 + 1;
}

// ---- Data Source -----------------------------------------------------------------------------
// One attribute: id(1) len(2 LE) data(len). Returns 1 if complete, 0 if more bytes are needed, -1 on garbage.
static int read_attr(const uint8_t *buf, size_t len, size_t *pos, uint8_t *id, const uint8_t **data, size_t *dlen) {
    size_t p = *pos;
    if (len < p + 3) return 0;
    size_t l = (size_t)buf[p + 1] | ((size_t)buf[p + 2] << 8);
    if (l > ANCS_DS_BUF_LEN) return -1;
    if (len < p + 3 + l) return 0;
    *id = buf[p];
    *data = buf + p + 3;
    *dlen = l;
    *pos = p + 3 + l;
    return 1;
}

ancs_ds_result_t ancs_proto_parse_notif_attrs(const uint8_t *buf, size_t len, ancs_attrs_t *out) {
    if (!buf || !out) return ANCS_DS_ERROR;
    if (len < 5) return ANCS_DS_NEED_MORE;
    if (buf[0] != 0x00) return ANCS_DS_ERROR;
    memset(out, 0, sizeof(*out));
    out->uid = (uint32_t)buf[1] | ((uint32_t)buf[2] << 8) | ((uint32_t)buf[3] << 16) | ((uint32_t)buf[4] << 24);
    size_t pos = 5;
    int seen = 0;
    while (seen < 4) {
        uint8_t id; const uint8_t *d; size_t dl;
        int r = read_attr(buf, len, &pos, &id, &d, &dl);
        if (r == 0) return ANCS_DS_NEED_MORE;
        if (r < 0) return ANCS_DS_ERROR;
        switch (id) {
        case 0: ancs_proto_sanitize(out->appid, sizeof(out->appid), (const char *)d, dl); seen++; break;
        case 1: ancs_proto_sanitize(out->title, sizeof(out->title), (const char *)d, dl); seen++; break;
        case 3: ancs_proto_sanitize(out->body,  sizeof(out->body),  (const char *)d, dl); seen++; break;
        case 5: out->date.valid = ancs_proto_parse_date((const char *)d, dl, &out->date); seen++; break;
        default: break;                                     // an attribute we did not ask for: skip
        }
    }
    // Note: the app id (mute key) goes through sanitize() too. Bundle ids are plain ASCII, so it only gets the
    // length cap; the same function is used everywhere, so the key is always identical.
    return ANCS_DS_DONE;
}

ancs_ds_result_t ancs_proto_parse_app_attrs(const uint8_t *buf, size_t len,
                                            char *appid, size_t appid_cap, char *name, size_t name_cap) {
    if (!buf || !appid || !name || appid_cap == 0 || name_cap == 0) return ANCS_DS_ERROR;
    if (len < 2) return ANCS_DS_NEED_MORE;
    if (buf[0] != 0x01) return ANCS_DS_ERROR;
    size_t i = 1;
    while (i < len && buf[i] != 0) i++;                     // 0-terminated app identifier
    if (i >= len) return ANCS_DS_NEED_MORE;
    ancs_proto_sanitize(appid, appid_cap, (const char *)buf + 1, i - 1);
    size_t pos = i + 1;
    uint8_t id; const uint8_t *d; size_t dl;
    int r = read_attr(buf, len, &pos, &id, &d, &dl);
    if (r == 0) return ANCS_DS_NEED_MORE;
    if (r < 0) return ANCS_DS_ERROR;
    ancs_proto_sanitize(name, name_cap, (const char *)d, dl);
    return ANCS_DS_DONE;
}

// ---- text ------------------------------------------------------------------------------------
static bool (*s_has_glyph)(uint32_t) = NULL;

void ancs_proto_set_glyph_filter(bool (*has_glyph)(uint32_t cp)) { s_has_glyph = has_glyph; }

static void put(char *dst, size_t cap, size_t *o, const char *s) {
    size_t l = strlen(s);
    if (*o + l + 1 > cap) return;                           // never write half of a replacement
    memcpy(dst + *o, s, l);
    *o += l;
}

// Appends one code point as UTF-8 (only if it fits completely).
static void put_cp(char *dst, size_t cap, size_t *o, uint32_t cp) {
    char b[5];
    int n;
    if (cp < 0x80)        { b[0] = (char)cp; n = 1; }
    else if (cp < 0x800)  { b[0] = (char)(0xC0 | (cp >> 6)); b[1] = (char)(0x80 | (cp & 0x3F)); n = 2; }
    else                  { b[0] = (char)(0xE0 | (cp >> 12)); b[1] = (char)(0x80 | ((cp >> 6) & 0x3F)); b[2] = (char)(0x80 | (cp & 0x3F)); n = 3; }
    b[n] = 0;
    put(dst, cap, o, b);
}

void ancs_proto_sanitize(char *dst, size_t cap, const char *src, size_t srclen) {
    if (!dst || cap == 0) return;
    size_t o = 0;
    bool last_space = true;                                  // drops leading blanks
    for (size_t i = 0; i < srclen && src[i] && o + 1 < cap;) {
        uint8_t c = (uint8_t)src[i];
        uint32_t cp; int n;
        if (c < 0x80)              { cp = c; n = 1; }
        else if ((c & 0xE0) == 0xC0) { cp = c & 0x1F; n = 2; }
        else if ((c & 0xF0) == 0xE0) { cp = c & 0x0F; n = 3; }
        else if ((c & 0xF8) == 0xF0) { cp = c & 0x07; n = 4; }
        else                       { cp = 0xFFFD; n = 1; }   // stray continuation byte
        if (n > 1) {
            if (i + (size_t)n > srclen) break;                // sequence cut off by the length limit: drop it
            else for (int k = 1; k < n; k++) {
                uint8_t cc = (uint8_t)src[i + (size_t)k];
                if ((cc & 0xC0) != 0x80) { cp = 0xFFFD; n = k; break; }
                cp = (cp << 6) | (cc & 0x3F);
            }
        }
        i += (size_t)n;

        if (cp < 0x20 || cp == 0x7F || cp == 0xA0 || cp == 0x2028 || cp == 0x2029 || cp == 0x3000 ||
            (cp >= 0x2000 && cp <= 0x200A)) {                // control / unusual spaces -> one space
            if (!last_space) { dst[o++] = ' '; last_space = true; }
            continue;
        }
        if (cp == ' ') {
            if (!last_space) { dst[o++] = ' '; last_space = true; }
            continue;
        }
        last_space = false;
        if (cp < 0x80) { dst[o++] = (char)cp; continue; }
        if (cp <= 0xFFFF && s_has_glyph && s_has_glyph(cp)) {
            size_t before = o;
            put_cp(dst, cap, &o, cp);
            if (o == before) break;                           // no room for the whole character: stop here
            continue;
        }
        switch (cp) {
        case 0x2018: case 0x2019: case 0x201A: case 0x2032: put(dst, cap, &o, "'"); break;
        case 0x201C: case 0x201D: case 0x201E: case 0x2033: put(dst, cap, &o, "\""); break;
        case 0x2010: case 0x2011: case 0x2012: case 0x2013: case 0x2014: case 0x2015: case 0x2212: put(dst, cap, &o, "-"); break;
        case 0x2026: put(dst, cap, &o, "..."); break;
        case 0x2022: case 0x00B7: put(dst, cap, &o, "*"); break;
        case 0x00A9: put(dst, cap, &o, "(c)"); break;
        case 0x200B: case 0x200C: case 0x200D: case 0x200E: case 0x200F: case 0xFEFF:
        case 0xFE0E: case 0xFE0F: last_space = (o == 0) ? true : (dst[o - 1] == ' '); break;   // invisible: drop
        default:
            if (cp >= 0x1F000 || (cp >= 0x2600 && cp <= 0x27BF) || (cp >= 0x2B00 && cp <= 0x2BFF)) {
                last_space = (o == 0) ? true : (dst[o - 1] == ' ');   // emoji / pictographs: drop
            } else {
                put(dst, cap, &o, "?");
            }
            break;
        }
    }
    while (o > 0 && dst[o - 1] == ' ') o--;                  // trailing blanks
    dst[o] = '\0';
}

// ---- date ------------------------------------------------------------------------------------
static bool digits(const char *s, int n, int *v) {
    int x = 0;
    for (int i = 0; i < n; i++) {
        if (s[i] < '0' || s[i] > '9') return false;
        x = x * 10 + (s[i] - '0');
    }
    *v = x;
    return true;
}

bool ancs_proto_parse_date(const char *s, size_t n, ancs_date_t *d) {
    if (!s || !d) return false;
    memset(d, 0, sizeof(*d));
    if (n < 15 || s[8] != 'T') return false;
    int y, mo, da, h, mi;
    if (!digits(s, 4, &y) || !digits(s + 4, 2, &mo) || !digits(s + 6, 2, &da) ||
        !digits(s + 9, 2, &h) || !digits(s + 11, 2, &mi)) return false;
    if (mo < 1 || mo > 12 || da < 1 || da > 31 || h > 23 || mi > 59) return false;
    d->valid = true;
    d->year = (uint16_t)y; d->month = (uint8_t)mo; d->day = (uint8_t)da; d->hour = (uint8_t)h; d->min = (uint8_t)mi;
    return true;
}

void ancs_proto_format_time(const ancs_date_t *d, int ty, int tm, int td, char *out, size_t cap) {
    static const char *const MON[12] = { "Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec" };
    if (!out || cap == 0) return;
    out[0] = '\0';
    if (!d || !d->valid) return;
    if (d->year == ty && d->month == tm && d->day == td)
        snprintf(out, cap, "%02u:%02u", d->hour, d->min);
    else
        snprintf(out, cap, "%s %u %02u:%02u", MON[(d->month - 1) % 12], d->day, d->hour, d->min);
}

// ---- app names -------------------------------------------------------------------------------
static const struct { const char *id; const char *name; } WELL_KNOWN[] = {
    { "com.apple.MobileSMS",       "Messages"  },
    { "com.apple.mobilephone",     "Phone"     },
    { "com.apple.facetime",        "FaceTime"  },
    { "com.apple.mobilemail",      "Mail"      },
    { "com.apple.mobilecal",       "Calendar"  },
    { "com.apple.reminders",       "Reminders" },
    { "com.apple.Passbook",        "Wallet"    },
    { "com.apple.Maps",            "Maps"      },
    { "com.apple.Health",          "Health"    },
    { "com.apple.shortcuts",       "Shortcuts" },
    { "com.apple.findmy",          "Find My"   },
    { "com.apple.news",            "News"      },
    { "net.whatsapp.WhatsApp",     "WhatsApp"  },
    { "com.tencent.xin",           "WeChat"    },
    { "ph.telegra.Telegraph",      "Telegram"  },
    { "org.whispersystems.signal", "Signal"    },
    { "com.burbn.instagram",       "Instagram" },
    { "com.google.Gmail",          "Gmail"     },
    { "com.tinyspeck.chatlyio",    "Slack"     },
    { "com.hammerandchisel.discord","Discord"  },
    { "com.facebook.Messenger",    "Messenger" },
};

void ancs_proto_default_app_name(const char *appid, char *out, size_t cap) {
    if (!out || cap == 0) return;
    out[0] = '\0';
    if (!appid || !appid[0]) { snprintf(out, cap, "App"); return; }
    for (size_t i = 0; i < sizeof(WELL_KNOWN) / sizeof(WELL_KNOWN[0]); i++) {
        if (strcmp(appid, WELL_KNOWN[i].id) == 0) { snprintf(out, cap, "%s", WELL_KNOWN[i].name); return; }
    }
    const char *last = appid;                               // last non-empty dot-separated component
    for (const char *p = appid; *p; p++) if (*p == '.' && p[1]) last = p + 1;
    size_t o = 0;
    for (const char *p = last; *p && *p != '.' && o + 1 < cap; p++) out[o++] = *p;
    out[o] = '\0';
    if (o > 0 && out[0] >= 'a' && out[0] <= 'z') out[0] = (char)(out[0] - 'a' + 'A');
    if (o == 0) snprintf(out, cap, "App");
}
