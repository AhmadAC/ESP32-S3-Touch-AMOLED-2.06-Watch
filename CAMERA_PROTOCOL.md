# Camera wire formats (watch = receiver)

One JPEG frame is split into chunks. The watch accepts three formats; the first
two exist already, the third ("CV v2") is new and is what ESP-NOW and BLE use.

All integers are little-endian. Frames must be baseline JPEG, <= 96 KB, ideally
<= 320x240 (larger is scaled down automatically).

## 1. Legacy "CAM" (raw Wi-Fi only)  - unchanged
802.11 data frame, channel 1, addr1 = watch MAC or ff:ff:ff:ff:ff:ff, 24-byte header, then:

    'C' 'A' 'M' | idx u16 | total u16 | len u16 | payload[len]      chunk = 1300 bytes

No frame counter: chunk 0 starts a new frame, chunks must arrive in order.

## 2. "Robot" 0xCAFEBABE (raw Wi-Fi only)  - unchanged
    magic u32 = 0xCAFEBABE | frame_id u16 | idx u16 | total u16 | len u16 | payload[len]   chunk = 1000 bytes

## 3. "CV" v2 (ESP-NOW, BLE notifications, and also accepted over raw Wi-Fi)
    'C' 'V' | ver u8 = 2 | flags u8 (0) | frame_id u16 | idx u16 | total u16 | chunk_size u16 | payload

* `chunk_size` = payload size of every chunk except the last (the last may be shorter).
* ESP-NOW: payload <= 238 bytes (250 - 12). BLE: payload <= ATT_MTU - 3 - 12 (MTU 247 -> 232).
* Chunks may arrive out of order or duplicated; a frame with a missing chunk is dropped.

## Handshakes (ESP-NOW, channel 1)
| Who | Sends | Watch does |
|-----|-------|-----------|
| watch (broadcast, every ~1 s until frames flow) | `pyCAR_DISCOVER` and `CV_HELLO` alternately | - |
| camera (legacy) | `pyCAM_ACK` | replies `pyCAM_STR_1` (and `pyCAM_STR_0` on stop) |
| camera (robot) | 22-byte `{char msg[16]="ROBOT_PAIR_REQ"; u8 mac[6]}` | replies `WATCH_PAIR_ACK` + its MAC |
| camera (v2) | may stream immediately, or start when it hears `CV_HELLO` | - |

## BLE
Camera = peripheral. The watch connects to the first device that advertises
service `7d1c0001-3a0e-4f5b-9c11-5e57a7c4c0de` **or** whose name starts with `pyCAM`.
Video characteristic `7d1c0002-3a0e-4f5b-9c11-5e57a7c4c0de` (NOTIFY). Start sending
when the watch enables notifications (writes the CCCD). One v2 packet per notification.
UUIDs/name prefix can be changed in `camera_ble.h`.
