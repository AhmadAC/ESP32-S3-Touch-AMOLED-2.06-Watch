# Power button, brightness screen, charging display

Copy over your project (same paths). Changed: `ui_app.c/.h`, `hardware_button.c/.h`, `display_brightness.c/.h`.

Power button (screen on)
- 1 click on the clock or home (launcher) screen -> screen off. On any other screen it still goes back one level.
- 2 clicks -> screen off (unchanged).
- 3 clicks -> black screen with a brightness slider and left/right arrows (+-1 %, hold to repeat). Any touch restarts a 2 s timer;
  when it runs out (or you click the power button) the watch goes back to screen off.

Screen off on a charger
- With USB/charger power attached, "screen off" shows a dimmed (25 %, `CHARGE_SCREEN_BRIGHTNESS` in hardware_button.c) charge arc:
  green >= 50 %, orange 20-49 %, red < 20 %, percentage and a charge symbol in the middle. Touch is disabled; any button wakes the watch.
- Plugging in while the screen is off shows it within ~1 s; unplugging turns the panel fully dark again.
- Low-power mode is not entered while the charging display is shown (LVGL has to keep running to update the arc).

Not compiled on the watch (no ESP-IDF toolchain here); the click-counting logic was tested natively.
