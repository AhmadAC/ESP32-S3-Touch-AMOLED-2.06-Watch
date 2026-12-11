# USB drive mode (SD card as a flash drive)

Copy over your project (same paths). New: `main/usb_drive.c/.h`.
Changed: `main/sd_card.c/.h`, `main/hardware_button.c/.h`, `main/CMakeLists.txt`, `main/idf_component.yml`,
`sdkconfig.defaults`, `.github/workflows/check.yml`.

Use
- Plug the watch into the computer, stay on the clock / home screen, click BOOT once -> the SD card appears as a drive.
- Eject it on the PC, then click BOOT again (or tap the screen) -> the watch has /sdcard back.
- Pulling the cable while the drive is on gives the card back to the watch automatically.
- Refused (reason shown on screen) while music, video, picture viewer, camera recording, a running app or a phone
  transfer is using the card.
- The BOOT shortcut replaces "volume up" on the clock / home screen only while USB power is attached.
  Set `USB_DRIVE_BOOT_CLICK 0` (usb_drive.h) to remove the shortcut.

Speed
- Card: SDMMC 1-bit @ 40 MHz (the board only wires D0, so 4-bit is not possible) = ~5 MB/s raw.
- USB: the S3 is Full Speed only (12 Mbit/s) = ~1 MB/s real. USB is the limit, not the card.
- `CONFIG_TINYUSB_MSC_BUFSIZE=4096` moves 8 sectors per SD command (default 512 = 1). 8192 is possible.

Notes
- Not compiled here (no ESP-IDF toolchain in this sandbox): the first CI run is the real test. esp_tinyusb is pinned
  to ~1.7.0 because 2.x has a different MSC API.
- After the first use the USB device stays enumerated until the next reset (it shows "no medium", Windows hides empty
  drives by default). Reset the watch before re-flashing over USB, or hold BOOT while resetting to enter download mode.
- Always eject on the PC before giving the card back; the PC caches writes.

## Update: USB drive mode now runs after a restart (fixes ESP_ERR_NO_MEM)

Symptom: `tinyusb_msc_storage_init_sdmmc ... Failed to allocate memory for storage handle` / `ESP_ERR_NO_MEM`.
Cause: esp_tinyusb allocates its storage handle (it contains the 4096-byte MSC buffer) from DMA-capable internal RAM,
and later the TinyUSB task needs a 4 KB stack. The running watch (Wi-Fi + BLE + LVGL + SD + audio) has about 13 KB of
internal RAM left and no free DMA block bigger than ~2.3 KB.
Fix: a BOOT click now restarts the watch into a minimal USB drive mode (display + SD card + USB only), so the heap is
unfragmented. BOOT click / tap / pulling the cable restarts back into the normal watch.
Changed files: `main/usb_drive.c`, `main/usb_drive.h`, `main/main.c`. `sd_card.c` is unchanged.
The serial console (same USB port) is gone while the drive is on; the status is shown on the screen.
