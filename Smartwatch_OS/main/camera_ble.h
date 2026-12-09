// File: Smartwatch_OS/main/camera_ble.h
// BLE (NimBLE, watch = central) transport for the camera stream.
#ifndef CAMERA_BLE_H
#define CAMERA_BLE_H

#include <stdbool.h>

// The camera is the BLE peripheral. The watch connects to the first device that
// either advertises the service UUID below or whose name starts with the prefix.
#define CAM_BLE_NAME_PREFIX "pyCAM"

// Service 7d1c0001-3a0e-4f5b-9c11-5e57a7c4c0de, notify characteristic ...0002...
// (written most-significant byte first here, reversed inside camera_ble.c)
#define CAM_BLE_SVC_UUID_STR  "7d1c0001-3a0e-4f5b-9c11-5e57a7c4c0de"
#define CAM_BLE_CHR_UUID_STR  "7d1c0002-3a0e-4f5b-9c11-5e57a7c4c0de"

bool        camera_ble_available(void);   // false when NimBLE is not in sdkconfig
void        camera_ble_start(void);       // idempotent; starts scanning/connecting
void        camera_ble_stop(void);        // idempotent; stops scanning, disconnects
const char *camera_ble_state(void);       // "off", "scanning", "connecting", "streaming"

#endif
