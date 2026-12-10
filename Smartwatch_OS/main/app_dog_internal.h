// File: Smartwatch_OS/main/app_dog_internal.h
//
// Private contract between app_dog.c (radio, drive screen) and app_dog_gestures.c (gesture screen).
#ifndef APP_DOG_INTERNAL_H
#define APP_DOG_INTERNAL_H

#include <stdint.h>
#include "lvgl.h"

// app_dog.c: queue a gesture (DOG_G_*, see robot_link.h). It is sent to the dog in the next control packets.
// Call it from the LVGL thread (button callbacks).
void app_dog_send_gesture(uint8_t id);

// app_dog_gestures.c: builds the scrollable gesture screen below the header of `root`.
// The returned container starts hidden-neutral (visible); app_dog.c shows / hides it.
lv_obj_t *app_dog_gestures_create(lv_obj_t *root);

#endif // APP_DOG_INTERNAL_H
