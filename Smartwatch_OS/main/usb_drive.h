// File: Smartwatch_OS/main/usb_drive.h
//
// USB drive mode: the watch's SD card shows up as a USB flash drive on the computer (Windows / Linux / macOS).
//
//   * Plug the watch into the computer, stay on the clock / home screen, click BOOT once
//       -> the watch RESTARTS into a minimal "USB drive mode" (no Wi-Fi, no BLE, no apps, no music), mounts the SD
//          card and hands it to the PC. Restarting is what makes this reliable: the USB mass-storage stack needs
//          about 10 KB of contiguous internal RAM, which a running watch (Wi-Fi + BLE + LVGL + SD + audio) no
//          longer has ("tinyusb_msc_storage_init_sdmmc ... Failed to allocate memory", ESP_ERR_NO_MEM).
//   * Click BOOT again, tap the screen, or pull the cable -> the watch restarts back into the normal firmware.
//   * Refused (with an on-screen reason) while something is using the card: music, video, picture viewer,
//     camera recording, recorder, phone transfer.
//   * The serial console (same USB port) disappears while the drive is shown: the status is on the screen instead.
//
// ALWAYS eject / "safely remove" the drive on the PC first (Linux: eject or `sync`), then click BOOT. The PC caches
// writes; taking the card away before they are flushed can corrupt files. Windows' default "quick removal"
// policy writes through, so it is normally safe there.
#ifndef USB_DRIVE_H
#define USB_DRIVE_H

#include <stdbool.h>

// 1 = a single BOOT click on the clock / home screen while USB power is attached starts the drive
//     (this takes the place of the volume-up click on those two screens, only while a cable is plugged in).
// 0 = no BOOT shortcut; call usb_drive_request_toggle() from wherever you like (e.g. a settings button).
#ifndef USB_DRIVE_BOOT_CLICK
#define USB_DRIVE_BOOT_CLICK 1
#endif

void usb_drive_init(void);            // nothing to start (the toggle task is created per click, see usb_drive.c)
bool usb_drive_active(void);          // true while the PC owns the SD card (only in USB drive mode)
void usb_drive_request_toggle(void);  // returns at once; the work happens in a short-lived task

// Called first thing in app_main() (after nvs_flash_init()): true when the previous run asked for USB drive mode.
bool usb_drive_boot_requested(void);
// Runs the whole USB drive mode (display, SD card, USB, wait for exit) and finishes with esp_restart().
// Never returns. Only call it when usb_drive_boot_requested() returned true.
void usb_drive_boot_mode_run(void);

#endif // USB_DRIVE_H
