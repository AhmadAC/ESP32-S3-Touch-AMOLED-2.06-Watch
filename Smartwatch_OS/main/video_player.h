// File: Smartwatch_OS/main/video_player.h
//
// MJPEG video player (no audio). Tapping a .mjpeg / .mjpg / .mjp file in the file explorer opens it.
//   * the file is a plain stream of baseline JPEG frames (what the phone app "Send video" produces)
//   * frame rate: read from a JPEG comment ("EWVID fps=10 ...") in the first frame, else 12 fps
//   * frames of 205x251 or smaller are shown doubled (2x) to fill the 410x502 screen, bigger ones 1:1
//     (pictures bigger than the screen are decoded at 1/2, 1/4 or 1/8 size)
//   * if the watch cannot keep up, frames are skipped so the video still plays at the right speed
//   * tap = show / hide the controls (close, play/pause, loop); BOOT button = play / pause;
//     X button or POWER button closes it
// UI functions must be called with the LVGL lock held (i.e. from LVGL events).
#ifndef VIDEO_PLAYER_H
#define VIDEO_PLAYER_H

#include <stdbool.h>
#include "lvgl.h"

void video_player_open(lv_obj_t *parent, const char *path);
void video_player_close(void);
bool video_player_is_open(void);
bool video_player_is_playing(void);      // frames are being decoded right now (open and not paused): keeps the screen on
void video_player_boot_click(void);      // BOOT button while the player is open: pause / resume (any task)

#endif // VIDEO_PLAYER_H
