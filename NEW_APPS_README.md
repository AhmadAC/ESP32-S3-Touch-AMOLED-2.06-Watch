# New watch apps: Recorder, Robot Hand, Car, Servo

Four new icons on the home screen (scroll the grid down): **Recorder**, **Hand**, **Car**, **Servo**.
Power button / Back button closes the open app.

## Recorder
* Tap the red button to record, tap again to stop. Dual microphones (ES7210) mixed to 16 kHz 16-bit mono WAV.
* Saved to `/sdcard/Recordings/REC_YYYYMMDD_HHMMSS.wav` (about 1.9 MB per minute: a 1 GB card holds ~8 hours).
  Play the files in the Files app. The WAV header is refreshed every 5 s, so a power loss costs at most a few seconds.
* Back stops and saves. Recording continues if the screen turns off. It refuses to start while music is playing.
* Microphone gain: `REC_MIC_GAIN_DB` in `app_recorder.c` (30 dB default).

## Car
* Layout like your screenshot: FORWARD / LEFT / STOP / RIGHT / BACKWARD, a speed slider and **LIGHTS ON/OFF**.
* `MODE: HOLD` (default): the car moves only while you hold a button. `MODE: LATCH`: FORWARD/BACKWARD keep going,
  LEFT/RIGHT steer (tap again to centre), STOP stops.
* The state is sent 20 times a second. The receiver sketch stops the motors if packets stop for 0.5 s.
* The touch screen is single-touch, so in HOLD mode you cannot press FORWARD and LEFT together (use LATCH for arcs).
* **GYRO: ON** drives the car with the watch's QMI8658 IMU. Hold the watch still for about a second (calibration);
  the pose you hold when it ends becomes the neutral "stopped" pose. Then tilt the watch forward / back (pitch) to
  drive forward / backward, and roll the wrist to steer. The farther you tilt, the faster (up to the SPEED slider).
  * **ZERO** re-centres the neutral pose at any time.
  * Tap the readout line next to SPEED to steer by **YAW** (turning the watch flat) instead of roll. Yaw is
    gyro-integrated and drifts slowly: press ZERO to re-centre.
  * STOP, Back, switching GYRO off, or an IMU read failure stop the car at once. The touch direction buttons are
    ignored while GYRO is on (STOP still works and also switches GYRO off).
  * If an axis feels backwards, set `pitch_sign=-1` / `roll_sign=-1` / `yaw_sign=-1` in `robot.cfg`.
  * Tuning (dead zone 10 deg, full speed at 40 deg pitch / 45 deg steer) is at the top of `app_car.c`.

## Robot Hand
* 5 touch sliders (thumb..pinky, 0 = open, 100 = closed) and presets OPEN / FIST / POINT / PEACE.
* **IMU: ON** turns on the QMI8658. Hold the watch still for about a second (gyro calibration), put your wrist in the
  neutral pose and press **ZERO**. Tilt (roll, pitch) and turn (yaw) are then sent as wrist angles (-90..90 deg).
  Yaw comes from the gyro only, so it drifts slowly: press ZERO to re-centre.
* If an axis moves the wrong way, set `roll_sign=-1` / `pitch_sign=-1` / `yaw_sign=-1` in `robot.cfg`.

## Servo
* Connects by itself: the app broadcasts a DISCOVER packet and hops through Wi-Fi channels (`channel=` in `robot.cfg`
  first, then 1, 6, 11, then the rest) until the servo receiver (`ESP32_Servotest` or `ESP32_Zero_ServoDC`) answers.
  Header shows `SEARCH CH n` then `LINKED CH n`. If the link drops for 2.5 s it searches again.
  Once linked the watch moves to the channel the receiver reports (the Zero receiver is a SoftAP on channel 1, which is
  also audible on channels 2-4; a link made there drops most frames).
* While searching, the bottom line shows `Sent n  heard m`: `heard 0` = no receiver is answering on any channel (power,
  distance, receiver firmware); `heard` counting up but never LINKED = the answering receiver is not your `servo_mac=`.
  If the receiver answers but never ACKs the watch's frames, CMD / MOTOR are sent as broadcast and the info line says
  `(broadcast: no ACK)`. The serial log has `ROBOT_LINK` and `APP_SERVO` lines for every step.
* Horizontal slider 0..180 and five preset buttons: **0 / 45 / 90 / 135 / 180**.
* The servo does not move until you touch the slider or a preset, so connecting never makes it jump
  (the slider follows the angle the receiver reports until then).
* **GPIO** shows **AUTO** (default): the watch does not ask for a pin and uses the one the receiver already drives
  (GPIO 4 on the ESP32-S3-Zero; the old default GPIO 10 was refused there because a DC motor channel owns it).
  **EDIT** opens the GPIO menu: **< BACK** / **NEXT >** step the pin (AUTO is the first entry), **DONE** sends it to the
  servo receiver (remembered on the watch), **CANCEL** discards. Pins 19, 20 and 22-32 are skipped.
  The receiver refuses the joystick/button pins; the watch then shows "refused" and which pin is still driven.
* Optional `servo_mac=AA:BB:CC:DD:EE:FF` in `robot.cfg` talks to one specific receiver; leave it out to auto-discover.
  Discovery is always a broadcast, and the base MAC that esptool prints and the SoftAP MAC (base + 1) both match.
* Same ESP-NOW rules as Hand / Car: leaves your router while open, no encryption, do not open the Camera tile too.

## Dog
Home screen icon **Dog** (scroll down, last row, right; the icon is `cobot.svg`). Controls the robot dog directly over ESP-NOW, no router.
* **One scrolling screen** (swipe up / down): MOTION (STOP, Stand, Sit, Crawl, Leap, Stretch Dn / Bk, Step Fwd / Bwd), TRICKS (waves, Relax), SOUND (Bark, Test Beep, Vol - / +), OBSTACLE SENSOR, SPEED AND GYRO (speed slider, GYRO on / off, ZERO; tap the readout line to steer by roll or yaw).
* **Obstacle sensor**: ENABLED / DISABLED switches the dog's sensor. The live distance is shown with the threshold slider (5..100 cm). While armed, a reading below the threshold trips: the TRIPPED ACTION (Sit / Stop / Walk Back / None) and TRIPPED AUDIO (Test Tone / Dog Bark / Mute) run once; two readings at or above it clear: CLEARED ACTION (Stand Up / Walk Fwd / None) and CLEARED AUDIO run once. Tap a setting to step to the next choice. The watch does this logic (like the web app); settings are kept in flash. The dog's own built-in halt keeps the threshold stored in the dog.
* **BOOT button, one click** jumps to the next section (the volume is not changed while the Dog app is open).
* **Link**: automatic. The header shows `SEARCH CH n`, then `LINKED CH n` and the distance from the dog's ultrasonic sensor.
  The watch tries channels 6 (the dog's own access point), 1, 11, then the rest. If the dog joins your router the channel
  changes and the watch finds it again by itself. Optional `dog_mac=` in `/sdcard/robot.cfg`; normally leave it out.
* **Dog firmware** (`11-3ESPSEEEDRobotNewN8R8`, ROBOT profile): new `dog_espnow.cpp` receives the packets; new drive gait
  (`servo_animation_drive`) lets LEFT / RIGHT turn (the old firmware had no turning gait). If LEFT turns the dog right,
  set `DOG_TURN_INVERT 1` at the top of `dog_espnow.cpp`. The dog stops by itself if packets stop for 0.6 s.
* Same ESP-NOW rules as Car / Hand / Servo: the watch leaves your router while the app is open, no encryption, do not open the Camera tile too.
* NOT compiled on hardware: check the turn direction and the turning gait first.

## ESP-NOW settings (optional file `/sdcard/robot.cfg`)
```
channel=1                    # Wi-Fi channel, 1..13. The receivers must use the same one.
car_mac=AA:BB:CC:DD:EE:FF    # receiver MAC. Leave out = broadcast to every receiver on the channel.
hand_mac=AA:BB:CC:DD:EE:FF
servo_mac=AA:BB:CC:DD:EE:FF  # leave out = auto-discover (Servo app)
dog_mac=AA:BB:CC:DD:EE:FF    # leave out = auto-discover (Dog app)
speed=70                     # starting car speed 20..100
turn_throttle=0              # % of speed kept while LEFT/RIGHT is held (0 = pivot turn)
roll_sign=1
pitch_sign=1
yaw_sign=1
```
Without the file: channel 1, broadcast. There is no encryption or pairing, so anyone on the channel with the same
packet format can drive the car. Use `car_mac=` / `hand_mac=` at least.

Receiver sketches (Arduino ESP32) are in `robot_receivers/`. Edit the pins. Their packet structs match `robot_link.h`.

## While the Hand / Car app is open
* The watch leaves your router (ESP-NOW needs a fixed channel) and goes back automatically when you close the app.
  Bluetooth to the phone keeps working. The phone's Wi-Fi link to the watch does not until you close the app.
* The screen stays on, and the radio runs at full power: expect noticeably higher battery use while driving.
* The hotspot mode must be off.
* Do not open the Camera tile at the same time (it also uses ESP-NOW).

## Also changed (affects existing features)
* `audio_out_close()` / end of WAV playback now stop the I2S clocks (they kept toggling after playback ended: wasted battery).
  New `audio_out_release()` frees the I2S port for the recorder.
* The home screen grid scrolls vertically (8 icons).
* Low-power gating also checks `apps_busy()` (recording / driving).

## NOT compiled or tested on hardware: what to check first
* **Build**: new dependency `espressif/esp_codec_dev` (the board package already uses it). If `es7210_adc.h` or an
  `audio_codec_i2c_cfg_t` field is not found, your esp_codec_dev version differs: the ES7210 init is the only
  version-sensitive code (`mic_open()` in `app_recorder.c`).
* **Recorder silent / noisy**: ES7210 I2C address (`ES7210_CODEC_DEFAULT_ADDR`, 0x40 on the Waveshare board) and gain.
* **IMU**: found at I2C 0x6B or 0x6A. Axis directions depend on how the sensor sits in the watch: flip with `*_sign`.
* After pulling these files delete `Smartwatch_OS/sdkconfig` once so new defaults apply, then rebuild.

### Servo icon and the DC motor screen

* The Servo tile now shows the SG90 artwork (`tools/servo_icon.svg`, rendered to `main/servo_icon.c` by `tools/gen_servo_icon.py`)
  on a dark tile.
* **MOTOR** button (next to EDIT) opens a second screen for a DC motor on the same receiver: **REV / STOP / FWD**, a speed
  slider 0-100 %, speed buttons **- / 25 / 50 / 75 / 100 / +** (- and + change 5 %). **SERVO** goes back.
* The watch sends a MOTOR packet (`type 4`, `angle` = speed, `flags` 1 = forward / 2 = reverse / 0 = stop) every 100 ms while
  the screen is open. The motor is stopped when you press SERVO, close the app, or the link drops (and it never restarts by itself
  after a reconnect). Buttons do nothing until the receiver is linked.
* The receiver needs the small addition in `robot_receivers/servo_motor_patch.cpp` (two PWM pins for an H-bridge, a 600 ms fail-safe,
  a 120 ms dead time when reversing). Without it the motor screen works on the watch but nothing moves.

### Servo / Car did not auto-connect (fix in `robot_link.c`)

While a robot app is open the radio is now protected: Wi-Fi gets priority over Bluetooth (the iPhone notification link keeps
BLE busy), the radio acquire is retried up to 3 times, and a 1 s guard puts back power-save mode / channel / Wi-Fi mode if
another module changes them. Check the log for `ROBOT_LINK` lines (`radio acquire failed`, `power save was switched on`,
`radio left channel`): they show which of these was the cause on your watch.
