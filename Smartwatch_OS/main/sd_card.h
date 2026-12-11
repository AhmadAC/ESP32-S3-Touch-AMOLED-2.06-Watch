// File: Smartwatch_OS/main/sd_card.h
#ifndef SD_CARD_H
#define SD_CARD_H

#include <stdbool.h>

#define SD_MOUNT_POINT "/sdcard"

// Mounts the TF card on /sdcard. Tries SPI mode first (MOSI 1, MISO 3, SCK 2,
// CS 17), then falls back to the SDMMC 1-bit mode that Waveshare's own examples
// use on the same pins (CMD 1, CLK 2, D0 3). Returns true if the card is mounted
// (also when it already was).
// While the card is handed to a USB host (sd_card_usb_active()) both functions below report "not mounted".
bool sd_card_mount(void);
bool sd_card_is_mounted(void);

// --- USB mass-storage hand-over (used by usb_drive.c; nothing else should call these) ---------------------------
// acquire: unmount the card from the watch (/sdcard disappears) and expose it to the USB host. false = failed, the
//          card is still mounted on the watch.
// release: stop exposing it and mount it on /sdcard again. false = remount failed (no card / unreadable FAT).
// The caller must make sure that no file on /sdcard is open.
bool sd_card_usb_acquire(void);
bool sd_card_usb_release(void);
bool sd_card_usb_active(void);

#endif // SD_CARD_H
