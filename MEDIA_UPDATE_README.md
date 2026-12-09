# MP3 player + zoomable image viewer

Drop-in overlay for the repo (same relative paths). Copy over your project, commit, push.
No sdkconfig / partition / workflow changes are needed.

## What you get (File Explorer app)
**MP3** - tap an `.mp3`: player screen with play/pause, previous/next track (same folder),
seek bar, elapsed/total time, volume -/+ (BOOT button still works). Plays on to the next track.
Stereo is mixed to mono because the ES8311 is a mono DAC. Closing the player (X, POWER button,
leaving the app) stops the music. The screen may time out while music plays; audio keeps going.

**Images** - tap a `.jpg` / `.jpeg` / `.png`:
- opens fitted: whole picture, aspect ratio kept, inside the 410x502 screen
- double-tap -> 3x zoom around the tapped point, drag with one finger to pan
- double-tap again -> back to the fitted view
- X button (top right) or POWER button closes it. (A single tap no longer closes it,
  otherwise a double-tap would be impossible.)

## Notes / limits
- Big photos are fine: JPEG is decoded straight from the SD card at 1/1, 1/2, 1/4 or 1/8 size
  to fit RAM, and EXIF rotation is applied. PNG is decoded row by row and averaged down.
  The more you zoom a *huge* picture the less detail there is (it is a downscaled copy).
- Baseline JPEG only (progressive JPEG shows "Progressive JPEG not supported").
  Interlaced (Adam7) PNG is not supported. PNG transparency is shown over black.
- JPEG colours: the ROM tjpgd decoder outputs RGB888 (JD_FORMAT 0); `main/jpeg_px.h` converts
  it to LVGL RGB565 based on the JD_FORMAT in the header (used by the viewer and the camera).
  The boot log prints `ROM tjpgd JD_FORMAT=...`. If photos ever show red/blue swapped, set
  IMG_JPEG_SWAP_BYTES to 1 in img_jpeg.c.
- New dependency: `chmorgan/esp-libhelix-mp3` (added to main/idf_component.yml, fetched by CI).
- If the build ever says the app does not fit, raise `factory` in partitions.csv from 3M to 5M.
