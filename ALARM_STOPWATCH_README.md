# Alarm, stopwatch and BOOT-button update (firmware)

New files (copy into Smartwatch_OS/main/): alarms.c/.h, app_alarm.c, app_stopwatch.c
Changed: CMakeLists.txt (adds the 3 .c files), main.c, apps_hub.h, launcher_icons.c (Stopwatch + Alarm tiles, 6th row),
phone_link.c/.h, ui_app.c/.h, hardware_button.c. This zip also contains the earlier Watch-control changes (beeper, etc.).

Phone commands: tk_get, alarm_set{id?,h,m,d,e,l}, alarm_del{id}, alarm_en{id,on}, alarm_test, alarm_stop, alarm_snooze, sw{op:start|stop|toggle|reset|lap|lap_clear}; app names "alarm"/"stopwatch". HTTP: GET /api/timekeep.
Days mask: bit0 Sunday ... bit6 Saturday, 0 = once. Max 10 alarms, ASCII labels, snooze 5 min, rings 60 s (BOOT or POWER stops it).

BOOT button (USB not connected only): screen off -> wakes and shows the clock; on the launcher home -> single click opens the clock. On the clock face BOOT does nothing (no volume change, no mute on long press). With USB, behaviour is unchanged.

NOT built or tested on hardware (no ESP-IDF here); only syntax-checked against stub headers.

Fix: the Bluetooth battery saver (slow connection) now only applies while the watch's Power saving switch is ON. With Power saving OFF the link stays fast, which fixes the Find my watch beep failing ("Peer failed to respond to ATT value indication"). Saver latency reduced from 2 to 1.
