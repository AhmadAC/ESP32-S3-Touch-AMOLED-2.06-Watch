// File: Smartwatch_OS/main/beeper.h
//
// "Find my watch" beeper. The phone app sends {"cmd":"beep","seconds":30} over Bluetooth or the HTTP API
// (phone_link.c) and the watch plays a loud 3-beep alarm through the speaker, at full volume even if the watch is
// muted or set quiet. It wakes the screen and shows a "tap to stop" overlay. Stops on:
//   * {"cmd":"beep_stop"} from the phone app        * a tap on the screen
//   * any press of the POWER or BOOT button          * the time-out (default 30 s, max 120 s)
// Music / WAV playback is stopped first; the volume setting is restored afterwards.
#ifndef BEEPER_H
#define BEEPER_H

#include <stdbool.h>
#include <stdint.h>

bool beeper_start(uint32_t seconds);   // returns at once (plays in its own task). false: speaker busy (e.g. recording)
void beeper_stop(void);                // idempotent, returns at once
bool beeper_active(void);

// "Beeping screen" switch (phone app / Settings, saved in NVS, default OFF). On: the beeper wakes the watch and shows the red
// "Beeping..." screen. Off: the sound plays but the screen is left alone (a dark watch stays dark = less battery);
// the beep still stops on a phone "Stop", any POWER / BOOT press or the time-out.
bool beeper_overlay_enabled(void);
void beeper_overlay_set(bool on);

#endif
