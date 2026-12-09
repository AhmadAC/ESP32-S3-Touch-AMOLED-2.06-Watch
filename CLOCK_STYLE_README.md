# Clock style: firmware side

Copy and replace these files (they are your current files with the clock-style code added). The phone app part (`EspWatchLink/`) you already have.

The phone app part (`EspWatchLink/`) you already have. This adds the watch side.

- `Smartwatch_OS/main/ui_app.c/.h`: `ui_reload_clock_style()` reads `/sdcard/CLOCK.JSN`, loads an optional TTF with LVGL TinyTTF
  into PSRAM and restyles the hour/minute labels. Called at boot after the watch face; boot task stack 4096 -> 8192.
- `Smartwatch_OS/main/phone_link.c`: command `{"cmd":"clock_reload"}` (BLE and HTTP `/api/cmd`); over BLE it replies `OK:`/`ERR:` with a message.
- `Smartwatch_OS/sdkconfig.defaults` and `.github/workflows/check.yml`: `CONFIG_LV_USE_TINY_TTF=y`.

**Delete `Smartwatch_OS/sdkconfig` once (or `idf.py fullclean`)** so the new option is read.

## SD card formats
`/sdcard/CLOCK.JSN`:
`{"v":1,"font":"builtin"|"FONTS/NAME.TTF","size":160,"hc":"0096FF","mc":"FFFFFF","hx":0,"hy":-110,"mx":0,"my":110}`
(hx/hy/mx/my = offset of each label's centre from the screen centre; no file = original look.)
Fonts live in `/sdcard/FONTS/`: plain TrueType `.ttf`, max 3 MB (not OpenType/CFF).

## Not compiled on the watch
No ESP-IDF toolchain was available: the new C block passed `gcc -fsyntax-only` against stub headers only.
