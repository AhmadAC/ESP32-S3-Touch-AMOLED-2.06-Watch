// File: Smartwatch_OS/main/mp3_player.h
//
// MP3 player (Helix decoder -> ES8311 speaker). Tapping an .mp3 in the file explorer opens
// a player screen: play/pause, previous/next track in the same folder, seek bar, volume.
// Playback stops when the player is closed (X button / POWER button / leaving the app).
// UI functions must be called with the LVGL lock held.
#ifndef MP3_PLAYER_H
#define MP3_PLAYER_H

#include <stdbool.h>
#include "lvgl.h"

void mp3_player_open(lv_obj_t *parent, const char *path);
void mp3_player_close(void);          // closes the screen and stops the music
bool mp3_player_is_open(void);
bool mp3_player_is_playing(void);     // a track is actually being played right now (not paused / finished)
bool mp3_player_playlist_done(void);  // the last track of the playlist has ended and nothing was started since
void mp3_player_stop_audio(void);     // stops decoding (blocks briefly until the task has ended)

#endif // MP3_PLAYER_H
