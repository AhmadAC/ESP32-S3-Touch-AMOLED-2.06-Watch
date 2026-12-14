# Battery fixes, round 2 (cumulative: includes everything from watch_battery_fix.zip)

Only changed files are in this zip, all in Smartwatch_OS/main. NOT built or flashed with ESP-IDF.

## Changed files
* low_power.c/.h      - suspend the esp_lvgl_port task in low-power mode (it looped ~1000x/s after lvgl_port_stop()).
* phone_link.c        - hotspot idle timer no longer calls pl_touch() every 30 s (that kept phone_link_busy() true 13% of the time,
                        CPU back to 240 MHz, light sleep off).
* verbose_log.c       - no 15 s status dump in low-power mode.
* battery.c           - percentage filter/pacing by elapsed time; gauge capped 10 points above the voltage curve on battery.
* hardware_button.c   - NEW: screen-off poll 40 ms -> 250 ms. BOOT button wakes the chip by GPIO level interrupt (armed only
                        while released and in low power), power key is latched by the PMU and polled every cycle. With USB
                        power attached it stays at 40 ms so the serial console keeps working.
* file_explorer.c     - NEW: ES8311 codec goes to power-down after audio_out_release() (before, it stayed powered after the
                        first beep/alarm/song until reboot). audio_out_open() re-initialises it as before.
* battery_test.c      - CSV adds wakeups_per_s, lvgl_cpu_pct, lvgl_suspended and NEW real_sleeps_per_s.

## How to read the next test
light_sleep_pct comes from the PM "SLEEP" mode row and was ~65% in your first test while light_sleep_counts was 0, i.e. the chip
never really slept. Trust these columns instead (screen off, low_power=1):
* wakeups_per_s     far below 1000 (target < 60)
* real_sleeps_per_s clearly > 0 (first test: 0)
* lvgl_suspended    1;  lvgl_cpu_pct ~0 (its counter is not wall-clock at 40/80 MHz, so only a clear drop vs 3.3% means something)

## Things to test by hand
* Screen off, tap BOOT briefly: screen must wake (clock face). Power key: wakes too.
* Play a sound, then check it still plays the second time (codec re-init).
* USB plugged in, screen off: serial REPL still responds.

## Still open
Hardware rails left on while "off": AMOLED only dimmed (not sleep-in), touch IC, audio ADC. Needs the Waveshare BSP source.
If the drain is still ~30%/hour after this, measure current with the battery unplugged on a USB power meter and tell me the cell's mAh.
