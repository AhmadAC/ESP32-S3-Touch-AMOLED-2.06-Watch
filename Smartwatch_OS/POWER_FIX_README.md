
## Round 3: AMOLED panel sleep (needs the BSP patch)

The BSP (v2.0.1) only ever sends 0x51 (brightness) to the SH8601 panel, so "screen off" left the controller awake.
New: `brightness_panel_sleep()` (display_brightness.c/.h) sends DISPOFF+SLPIN when the screen goes dark and SLPOUT+DISPON
before any drawing when it comes back (`screen_set_on(true)` wakes it before `ui_full_repaint()`).

It uses `bsp_display_sleep()`, which the stock BSP lacks. Copy `bsp_patch/esp32_s3_touch_amoled_2_06/*` over
`managed_components/waveshare__esp32_s3_touch_amoled_2_06/` (a component update overwrites it; re-apply). Without it
the firmware still links and runs and simply does nothing new (weak symbol). To disable: `PANEL_SLEEP_ENABLE 0`.
Hand test: screen off 30 s, press button -> image must appear; repeat with the charger plugged/unplugged; log shows
"panel sleep-in / sleep-out". Not built or flashed. Touch and ES7210 are untouched (ES7210 is only powered while recording).
