# Phone link for EspWatch

Adds a Bluetooth LE GATT service and an HTTP API so the EspWatch Link phone app can control the watch.
Files are in the same paths as the repo: copy over it (or `git apply phone-link.patch`).

New: `main/phone_link.c`, `main/phone_link.h`
Changed: `main/wifi_app.c/.h` (link info, time, credentials helpers), `main/camera_ble.c` (reuses the NimBLE host started at boot),
`main/main.c` (calls `phone_link_start()`), `main/CMakeLists.txt` (adds file + `json`), `sdkconfig.defaults` (peripheral role, 2 connections, bonding).

After copying, delete `Smartwatch_OS/sdkconfig` once (or `idf.py fullclean`) so the new defaults are read.

## Protocol
BLE service `7d1c1000-3a0e-4f5b-9c11-5e57a7c4c0de`, advertised as `EspWatch`
* `...1001` read (encrypted) + notify: status JSON `{"bat":87,"chg":false,"mode":"sta","ssid":"Home","ip":"192.168.1.20","key":"..."}`
* `...1002` write (encrypted): `{"cmd":"time","epoch":..,"tz":..}`, `{"cmd":"wifi","ssid":"..","pass":"..","identity":""}`, `{"cmd":"ap"}`

HTTP on port 8080 (your Wi-Fi, or the hotspot at 192.168.4.1): `GET /api/status`, `POST /api/cmd`, header `X-Link-Key`.
The key is created on first boot and is only handed out through the encrypted BLE read, so the first pairing must be over Bluetooth.

## Not yet verified
Written without an ESP-IDF toolchain here, so it has not been compiled or run on the watch. Expect to fix small build errors.
BLE now starts at boot and uses internal RAM; the repo notes display DMA is sensitive to that, so watch for display glitches.
