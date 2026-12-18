// File: Smartwatch_OS/main/volume.h
//
// Single source of truth for the speaker volume. The level is shared by the
// touch slider (Settings), the BOOT button and the audio code (file_explorer.c),
// and is saved to NVS so it survives reboots.
#ifndef VOLUME_H
#define VOLUME_H

#include <stdbool.h>
#include <stdint.h>

#define VOLUME_DEFAULT_PCT   70     // first boot
#define VOLUME_STEP_PCT      10     // one BOOT-button click

// ES8311 DAC volume register (0x32) range used for 1..100 %. 0.5 dB per step,
// 0xBF = 0 dB. 100 % = 0xE0 (+16 dB), 1 % = 0x60 (-47.5 dB), 0 % / mute = 0x00.
// Lower VOLUME_DAC_REG_MAX if loud files distort on your speaker.
#define VOLUME_DAC_REG_MIN   0x60
#define VOLUME_DAC_REG_MAX   0xE0

void    volume_init(void);                 // load from NVS (call once at boot)
int     volume_get(void);                  // 0..100 (level kept while muted)
bool    volume_is_muted(void);
void    volume_set(int pct);               // clamps, un-mutes, applies to the codec
int     volume_step(int delta_pct);        // returns the new level
bool    volume_toggle_mute(void);          // returns true if now muted
uint8_t volume_dac_reg(void);              // value for ES8311 register 0x32
void    volume_tick(uint32_t now_ms);      // call regularly: debounced NVS save
void    volume_flush(void);                // write a pending (not yet saved) level to NVS now: before shutdown / restart

// Implemented in file_explorer.c: pushes the current level/mute to the codec
// (no-op until the codec has been initialised by the first playback).
void    audio_apply_volume(void);

#endif // VOLUME_H
