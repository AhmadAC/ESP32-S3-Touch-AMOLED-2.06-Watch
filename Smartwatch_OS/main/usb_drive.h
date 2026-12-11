// File: Smartwatch_OS/main/usb_drive.h
//
// USB drive mode: the watch's SD card shows up as a USB flash drive on the computer (Windows / Linux / macOS).
//
//   * Plug the watch into the computer, stay on the clock / home screen, click BOOT once
//       -> the watch lets go of the SD card (nothing on the watch can touch it), the PC gets the card.
//   * Click BOOT again (or tap the screen) -> the PC loses the card, the watch mounts it on /sdcard again.
//   * Unplugging the cable while the drive is on gives the card back to the watch by itself.
//   * While the drive is on, the screen stays on and low-power mode is blocked (USB needs the full clock).
//   * Refused (with an on-screen reason) while something is using the card: music, video, picture viewer,
//     camera recording, recorder, phone transfer.
//
// ALWAYS eject / "safely remove" the drive on the PC first (Linux: eject or `sync`), then click BOOT. The PC caches
// writes; taking the card away before they are flushed can corrupt files. Windows' default "quick removal"
// policy writes through, so it is normally safe there.
#ifndef USB_DRIVE_H
#define USB_DRIVE_H

#include <stdbool.h>

// 1 = a single BOOT click on the clock / home screen while USB power is attached toggles the drive
//     (this takes the place of the volume-up click on those two screens, only while a cable is plugged in).
// 0 = no BOOT shortcut; call usb_drive_request_toggle() from wherever you like (e.g. a settings button).
#ifndef USB_DRIVE_BOOT_CLICK
#define USB_DRIVE_BOOT_CLICK 1
#endif

void usb_drive_init(void);            // starts the worker task (call once, from init_hardware_button())
bool usb_drive_active(void);          // true while the PC owns the SD card
void usb_drive_request_toggle(void);  // returns at once; the work happens in the worker task

#endif // USB_DRIVE_H
