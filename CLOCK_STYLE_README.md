# Clock style + brightness: firmware side

Copy these files over your project (same paths). Only changed or new files are in this package.

## What changed
**Digit outline (stroke)** - `Smartwatch_OS/main/ui_app.c`
- `/sdcard/CLOCK.JSN` now understands `"sw"` (outline width in px, 0-12, missing = none) and `"sc"` (outline colour, `RRGGBB`).
- LVGL has no text-outline style, so each digit label gets a bitmap behind it: the label is rendered with `lv_snapshot_take()`,
  its alpha is grown by `sw` px (exact circular dilation, 1 px soft edge) and filled with `sc`. It is rebuilt only when the time or
  the style changes, so swiping between tiles stays smooth. The label gets `sw` px of symmetric padding so the digits do not move.
- Needs `CONFIG_LV_USE_SNAPSHOT=y` (added to `sdkconfig.defaults` and `.github/workflows/check.yml`).
  Delete `Smartwatch_OS/sdkconfig` once (or `idf.py fullclean`) so it is read.
- Memory: about `w*h*4` bytes of PSRAM per digit pair while the outline is on (~120 KB at 160 px, ~600 KB at 320 px).

**Brightness** - new `display_brightness.c/.h`, plus `phone_link.c`, `hardware_button.c`, `main.c`, `main/CMakeLists.txt`
- `{"cmd":"brightness","value":0-255}` (what the app sends) or `{"cmd":"brightness","percent":5-100}`; works over BLE and HTTP.
- Clamped to 5-100 %, saved in NVS ~1.5 s after the last change, re-applied on every screen-on (the BSP's
  `bsp_display_backlight_on()` resets the panel to 100 %, so the three call sites now use `brightness_backlight_on/off()`).
- The status JSON now includes `"br"` (percent); the app uses it to show the real level.
- Uses `bsp_display_brightness_set(int percent)` from the Waveshare BSP through a weak reference: if your BSP version lacks it, the
  firmware still links and the app gets "Brightness not supported by this firmware build".

## Not compiled on the watch
No ESP-IDF toolchain was available. The outline code was compiled and tested natively against stub LVGL headers (output matches a
brute-force reference at stroke widths 1-12, no ASan/UBSan findings); the brightness module passed `gcc -fsyntax-only` against stubs.
The LVGL calls (`lv_snapshot_take`, `lv_image_*`) and `bsp_display_brightness_set` could not be checked against the real headers.
