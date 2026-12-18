# Arm app (watch) + gyro INVERT

## What changed
* `Smartwatch_OS/main/app_hand.c` - the old "Hand" app (5 finger sliders) is replaced by a full **Robot Arm + Scissor Lift**
  remote that mirrors the web control centre. Launcher tile is still called "Hand".
  Pages: ARM (claw/arm/shoulder), LIFT (scissor 0-100 %), GYRO, ACT (programmable actions 1-8, auto-idle), TRIM
  (offset trim of all 4 motors + claw/scissor end-stop range, save to flash). HOME / IDLE / STOP are always visible.
* **Automatic ESP-NOW connection**: just open the app. It broadcasts DISCOVER, hops through the Wi-Fi channels and links to
  the first arm that answers; if the link drops it searches again. `hand_mac=` in robot.cfg is optional.
* `Smartwatch_OS/main/robot_link.h` - new `arm_packet_t` (text commands over ESP-NOW; same commands as the BLE web app).
* `robot_receivers/hand_receiver/hand_receiver.ino` - receiver for the arm (replaces the finger-hand sketch). If you run your own
  arm firmware, add only the ESP-NOW hook: on a `'W','A'` CMD frame call your existing command handler with the text and send
  its reply lines back as REPLY frames (see the header comment of the sketch).
* `app_car.c`, `app_servo.c` - **INVERT** toggle button next to GYRO (flips the gyro direction, remembered in NVS).
  The Arm app has the same INVERT on its GYRO page plus a per-axis ON / INV.

Copy the files over the same paths and run `idf.py build`. No sdkconfig change is needed.
