// File: Smartwatch_OS/main/file_explorer.h
#ifndef FILE_EXPLORER_H
#define FILE_EXPLORER_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "lvgl.h"

void init_es8311_codec(uint32_t sample_rate, uint16_t bits_per_sample);
void init_i2s_audio(uint32_t sample_rate, uint16_t num_channels, uint16_t bits_per_sample);
bool mount_sd_card(void);
void play_wav_file(const char *filepath);
void start_file_explorer(void);
void close_file_explorer(void);
void stop_file_explorer_media(void);
bool file_explorer_media_active(void);   // WAV or video currently playing
bool file_explorer_back(void);           // closes viewer / goes to parent folder; false at the root
void audio_hw_init(void);                // attach the ES8311 control interface once at boot

// Shared speaker output (used by the MP3 player). One stream at a time.
bool audio_out_open(uint32_t sample_rate, uint16_t channels, uint16_t bits);   // codec + I2S + amplifier on
int  audio_out_write(const void *data, size_t bytes);                          // blocking; <0 on error
void audio_out_close(void);                                                    // amplifier off + I2S clocks stopped
void audio_out_release(void);                                                  // free the I2S port (recorder needs it)                                                    // amplifier off
void audio_boost(bool on);               // beeper: speaker at full volume and un-muted until switched off again
void audio_stop_wav(void);               // stops WAV / test tone playback and waits until it has ended

#endif // FILE_EXPLORER_H
