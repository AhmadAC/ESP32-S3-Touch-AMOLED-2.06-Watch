# Camera feed fix

Drop-in overlay for `EspWatch/ESP32-S3-Touch-AMOLED-2.06/Smartwatch_OS/` (same relative paths).

## Apply
1. Copy the files over your project (they keep CRLF line endings).
2. **Delete `Smartwatch_OS/sdkconfig`** (and `build/`) - `sdkconfig.defaults` is only read
   when no `sdkconfig` exists; the new BLE options need it. Then `idf.py set-target esp32s3 && idf.py build flash monitor`.
3. Camera app -> the **Mode** button cycles ALL -> Wi-Fi raw -> ESP-NOW -> BLE. The grey text
   under the picture shows live counters per transport.

## Camera firmware (XIAO ESP32S3 Sense)
`camera_firmware/` replaces `platformio.ini` and `src/main.cpp` of ESP32S3-Seeed-Wifi-Raw-Cam.
Raw Wi-Fi works with your old firmware unchanged; the new one adds ESP-NOW video, BLE video,
a 24 Mbps injection rate, TX retries and re-pairing with a new watch. The watch announces its
transport choice with `pyCAM_XP_<mask>` over ESP-NOW. Build with PlatformIO (NimBLE-Arduino is
pulled in automatically; the 8 MB partition table is required).

## What was wrong
1. `main.c` (July rewrite) started a *second* Wi-Fi/ESP-NOW stack, never called `init_wifi()`,
   blocked forever waiting for `ROBOT_PAIR_REQ`, registered its own promiscuous callback that
   fights `camera_recv.c`, and wrote frames into the launcher icon / buffers the UI never reads.
2. `wifi_app.c` auto-reconnects to your saved router on every disconnect, which moves the radio
   off channel 1 right after the camera calls `esp_wifi_disconnect()`.
3. The reassembler had no frame boundary: one lost chunk and every later frame with the same
   chunk count was discarded forever. Frame length was also taken from whichever chunk arrived last.
4. Discovery was sent once (never retried); strict `frame_control == 0x0008` dropped retried frames.
5. Memory safety: decode wrote past the canvas for images taller than 240 px; the UI decoded
   while the radio task overwrote the same buffer; 3x128 KB allocations ran inside the Wi-Fi callback.

## Debugging
Serial log prints every 5 s: `raw seen=… pkts=… | now … | ble …`.
* `raw seen` rising but `ours` = 0 -> radio hears traffic but not your camera's format
  (the log also hexdumps one unknown frame/second). Check channel 1 and the formats in CAMERA_PROTOCOL.md.
* `raw seen` = 0 -> nothing on channel 1 at all.
* Rejected-chunk warnings mention the expected chunk size -> edit `CAM_LEGACY_CHUNK`/`CAM_ROBOT_CHUNK`.
* Wrong colours / noise -> flip `CAM_SWAP_BYTES` in `camera_recv.h`.
* BLE shows `not built` -> sdkconfig still lacks NimBLE (step 2).

## Verified vs. not verified
Host-tested (gcc + ASan/UBSan, `host_tests/`): reassembler (loss, duplicates, reordering, 5000-frame
lossy run byte-exact) and the whole receive path (all three raw formats, QoS headers, ESP-NOW v2,
handshakes, decode scaling/clipping) against mocked ESP-IDF headers.
**Not** done: a real ESP-IDF build, running on the watch, and the NimBLE code (compiled only in its
"BLE off" form). BLE and ESP-NOW video also need a camera that sends the formats in CAMERA_PROTOCOL.md.
