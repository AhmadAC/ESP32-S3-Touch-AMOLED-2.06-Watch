# Servo app / ESP32-S3-Zero ESP-NOW link fix (watch side)

Changed files (copy over the same paths, then `idf.py build`; no sdkconfig change needed):

* `Smartwatch_OS/main/app_servo.c`
* `Smartwatch_OS/main/robot_link.c`
* `Smartwatch_OS/main/robot_link.h`
* `NEW_APPS_README.md` (Servo section)

## What was wrong / what changed

1. **DISCOVER was not always a broadcast.** With `servo_mac=` in robot.cfg the discovery went unicast to that MAC, and the
   Zero receiver is a SoftAP that answers from base MAC + 1 (not the MAC esptool prints), so it was never found. DISCOVER is
   now always broadcast; `servo_mac=` may be the base or the SoftAP MAC; a non-matching receiver is shown, not silently skipped.
2. **Linking on the wrong channel.** The Zero SoftAP sits on channel 1 but is audible on 2-4; the old search could link there
   and then lose most unicast frames. The watch now follows the channel the receiver reports in STATUS.
3. **Search too slow / unlucky.** Old: 450 ms per channel over 13 channels with a DISCOVER every 150 ms. New order: robot.cfg
   channel, 1, 6, 11 (700 ms each), then the rest (250 ms), DISCOVER every 100 ms and immediately after every hop.
4. **Default pin GPIO 10 was refused** by the Zero firmware (a DC motor channel owns it). The pin is now AUTO: the watch asks
   for nothing and drives the pin the receiver reports (GPIO 4). EDIT -> pick a pin -> DONE still works.
5. **"Linked but nothing moves" is detected.** `robot_link` counts unicast frames the receiver did not ACK; after 8 in a row
   CMD/MOTOR go out as broadcast (the Zero firmware accepts both) and the screen says `(broadcast: no ACK)`.
6. **Radio hardening:** 20 MHz bandwidth while ESP-NOW is open (restored on close), a permanent broadcast peer, automatic
   re-add of a lost peer, MAC/channel logged on open.
7. **Diagnostics:** while searching the screen shows `Sent n  heard m`. `heard 0` = nothing answers on any channel.

## Not changed (receiver)

The Zero receiver (`espnow_servo.c`) ignores packet type 4 (MOTOR), so the watch's MOTOR screen sends but nothing moves yet.
