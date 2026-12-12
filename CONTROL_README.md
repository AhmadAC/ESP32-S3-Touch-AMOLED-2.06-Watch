# Watch control, beeping-screen switch, Bluetooth battery saving

Copy the files over the project (same paths, `Smartwatch_OS/main/...`). No sdkconfig change and no new source file, so `CMakeLists.txt` stays as it is.
Changed: `phone_link.c/.h`, `ui_app.c/.h`, `apps_hub.c`, `beeper.c/.h`, `hardware_button.c`.

## New phone commands (Bluetooth `...1002` write or HTTP `POST /api/cmd`)
| JSON | Does |
|---|---|
| `{"cmd":"screen","on":true\|false}` | display on / off (same as the POWER button) |
| `{"cmd":"app","name":"camera"}` | open a screen / app; wakes the display first. Names: `home clock settings camera files recorder hand car servo notify dog` |
| `{"cmd":"home"}` / `{"cmd":"back"}` | close the open app and go to the launcher / one level back (like one POWER click) |
| `{"cmd":"volume","value":0-100}` / `{"cmd":"mute","on":bool}` | speaker volume / mute |
| `{"cmd":"screen_timeout","seconds":15\|30\|60\|300\|0}` | screen-off time-out (0 = never) |
| `{"cmd":"power_save","on":bool}` | Power saving (same switch as Settings) |
| `{"cmd":"wifi_power","on":bool}` | Wi-Fi radio on / off (credentials are still `{"cmd":"wifi",...}`) |
| `{"cmd":"beep_screen","on":bool}` | show / skip the red "Beeping..." screen during Find my watch (default on) |
| `{"cmd":"ble_eco","on":bool}` | Bluetooth battery saver (default on) |
| `{"cmd":"reboot"}` | restart the watch |

Screen, app, volume and Wi-Fi commands are queued to a small task (`pl_ctl`) so they never run on the NimBLE host or HTTP task.
Status (`GET /api/status`, BLE read) has new fields `scr app vol mute ps to wen bo eco`. Over Bluetooth the watch also pushes
`CTL:{...}` on the data channel ~200 ms after anything changes (screen, app, beep, ...), so the app stays in sync when you use the watch by hand.
BLE *notifications* of the status stay compact (iOS only gives ~180 bytes); the new fields travel in the `CTL:` line and in reads.

## Beeping screen switch
`beeper.c`: with the switch off the beeper plays the sound but does not wake the screen or draw the red overlay. A dark watch stays dark
(and keeps its low-power state: `hardware_button.c` now counts a running beep as "not idle" so the CPU is not throttled while the speaker plays).
POWER / BOOT press, phone Stop or the time-out still stop it.

## Bluetooth battery saver (phone_link.c, on by default, switch in the app)
* **Connected, idle:** the watch asks the iPhone for a 200-230 ms connection interval with slave latency 2 (Apple's limits are respected) instead of
  the 30-50 ms iOS often picks. Back to 30-45 ms for 10 s after any command / file write / app subscribe, 5 s after an iPhone notification (ANCS),
  and 20 s after connecting (pairing + ANCS discovery are many small round trips). One-shot timer only: nothing wakes the CPU while idle.
* **Not connected:** advertises 100-200 ms for 30 s after boot / disconnect / screen-on, then ~1 s (1022-1285 ms). A bonded iPhone still reconnects,
  it just takes about a second longer.
* Switch it off in the app (Watch control) if the link ever feels sluggish: it then stays at the fast interval and advertises fast, as before.
* iOS may ignore a connection-parameter request; the watch logs `BLE connection: slow interval requested` (tag `PHONE_LINK`).

## Not verified on hardware
No ESP-IDF toolchain or watch here. `phone_link.c` was syntax-checked in both build modes (with and without NimBLE peripheral role) against stub headers;
`ui_app.c`, `beeper.c`, `apps_hub.c` and `hardware_button.c` changes were reviewed by hand only. Expect to fix small build errors.
Things to watch on the first run: apps opening from the phone while another app is closing (switching app to app happens in one LVGL pass),
and the serial log tags `PHONE_LINK` and `BEEPER`. Bluetooth itself cannot be switched off from the app (the link would drop and could not be switched on again).
