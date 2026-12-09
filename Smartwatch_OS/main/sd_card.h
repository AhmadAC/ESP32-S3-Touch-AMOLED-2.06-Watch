// File: Smartwatch_OS/main/sd_card.h
#ifndef SD_CARD_H
#define SD_CARD_H

#include <stdbool.h>

#define SD_MOUNT_POINT "/sdcard"

// Mounts the TF card on /sdcard. Tries SPI mode first (MOSI 1, MISO 3, SCK 2,
// CS 17), then falls back to the SDMMC 1-bit mode that Waveshare's own examples
// use on the same pins (CMD 1, CLK 2, D0 3). Returns true if the card is mounted
// (also when it already was).
bool sd_card_mount(void);
bool sd_card_is_mounted(void);

#endif // SD_CARD_H
