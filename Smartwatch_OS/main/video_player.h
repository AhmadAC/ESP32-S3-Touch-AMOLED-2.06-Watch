// File: Smartwatch_OS/main/video_player.h
//
// Video player (no audio). Tapping a .mjpeg / .mjpg / .mjp or a .bin / .rgb565 file in the file explorer opens it.
//   * .bin / .rgb565 = raw RGB565 frames one after another, no header, each pixel high byte first (what the
//     exporter page writes). Size and fps are taken from the file name, e.g. matrix_410x502_12fps.bin
//     (default 410x502 at 12 fps). No decoding: the frame goes from the SD card to the screen buffer.
//     Frames of 205x251 or smaller are shown doubled, like MJPEG ones.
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
bool video_player_supports(const char *path);   // true for the file types above (by extension): file explorer + browser icon
bool video_player_is_open(void);
bool video_player_is_playing(void);      // frames are being decoded right now (open and not paused): keeps the screen on
void video_player_boot_click(void);      // BOOT button while the player is open: pause / resume (any task)

#endif // VIDEO_PLAYER_H
