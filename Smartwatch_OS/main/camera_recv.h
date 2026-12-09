// File: Smartwatch_OS/main/camera_recv.h
#ifndef CAMERA_RECV_H
#define CAMERA_RECV_H

#include <stdbool.h>
#include <stdint.h>
#include "rom/tjpgd.h"

#define CAM_WIDTH       320
#define CAM_HEIGHT      240
#define CAM_DISP_WIDTH  410
#define CAM_DISP_HEIGHT 502

// Wi-Fi channel the camera and the watch meet on (raw Wi-Fi + ESP-NOW).
#define CAM_WIFI_CHANNEL 1

// If the picture has swapped red/blue or looks like noise, flip this (0/1).
#define CAM_SWAP_BYTES 0

// Transports that can carry the video. Any combination works; the first one
// that delivers a complete frame wins every time, so "ALL" is safe.
typedef enum {
    CAM_XPORT_WIFI_RAW = 1 << 0,   // 802.11 data frames caught in promiscuous mode
    CAM_XPORT_ESPNOW   = 1 << 1,   // ESP-NOW packets
    CAM_XPORT_BLE      = 1 << 2,   // BLE GATT notifications (watch = central)
    CAM_XPORT_ALL      = 0x07
} cam_transport_t;

// ---- public API used by the UI ------------------------------------------------
void start_camera_stream(void);          // non-blocking
void stop_camera_stream(void);           // non-blocking, cheap no-op if not started
void save_photo_to_sd(void);
bool is_camera_connected(void);          // a frame arrived within the last 3 s

// Decode the newest frame (if any) into canvas_buffer (CAM_DISP_WIDTH x CAM_DISP_HEIGHT).
// Call with the display lock held. Returns true when the canvas must be redrawn.
bool camera_render_frame(void);

// Display vertical flip (toggled by swiping top-to-bottom on the camera screen).
void camera_toggle_vflip(void);
bool camera_get_vflip(void);

// MJPEG stream recording to /sdcard/ESPcam/*.mjpeg (toggled by double-clicking BOOT).
bool camera_start_recording(void);
void camera_stop_recording(void);
bool camera_toggle_recording(void);
bool camera_is_recording(void);

void        camera_set_transports(uint8_t mask);   // applies live, even while streaming
uint8_t     camera_get_transports(void);
uint8_t     camera_cycle_transports(void);         // ALL -> RAW -> ESP-NOW -> BLE -> ALL
const char *camera_transports_name(uint8_t mask);
const char *camera_diag_text(void);                // multi-line status for serial / diagnostics

// ---- legacy globals (kept so older code keeps compiling) ----------------------
extern uint8_t *canvas_buffer;
extern volatile bool new_frame_ready;
extern uint8_t *latest_frame_buffer;
extern uint32_t latest_frame_len;

typedef struct {
    const uint8_t *data;
    uint32_t len;
    uint32_t offset;
    uint16_t *out_buf;
    uint32_t out_width;
    uint32_t out_height;
    uint32_t x_off;
    uint32_t y_off;
} jpeg_decode_t;

unsigned int jpg_input_func(JDEC *jd, uint8_t *buf, unsigned int num);
unsigned int jpg_output_func(JDEC *jd, void *bitmap, JRECT *rect);

// ---- internal: used by camera_ble.c -----------------------------------------
// Feed one "CV" v2 packet (see CAMERA_PROTOCOL.md) received over `xport`.
void camera_rx_v2_packet(cam_transport_t xport, const uint8_t *data, uint16_t len);

#endif // CAMERA_RECV_H