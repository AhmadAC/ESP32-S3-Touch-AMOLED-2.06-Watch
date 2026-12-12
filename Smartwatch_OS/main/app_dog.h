// File: Smartwatch_OS/main/app_dog.h
//
// "Dog" app: remote control of the robot dog over ESP-NOW (see app_dog.c).
// The launcher opens it through apps_open_dog() (apps_hub.h). These two functions are for hardware_button.c.
#ifndef APP_DOG_H
#define APP_DOG_H

#include <stdbool.h>

// True while the Dog app is on screen. hardware_button.c uses it to give the BOOT button to the app.
bool app_dog_is_open(void);

// BOOT button, single click: jump to the next section of the scrolling screen (wraps to the top).
// Safe to call from any task: it only sets a flag that the app's LVGL timer picks up within ~60 ms.
void app_dog_boot_click(void);

#endif // APP_DOG_H
