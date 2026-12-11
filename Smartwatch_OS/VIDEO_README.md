# MJPEG video player (no audio)

**Watch:** File Explorer -> tap a `.mjpeg` / `.mjpg` / `.mjp` file (the phone app puts them in `/Videos`).
* Tap the screen: show / hide the controls (close, play/pause, loop on/off, progress bar). The controls hide by themselves.
* BOOT button: play / pause. POWER button or the X: close. The screen stays on while a video plays; when paused it can time out.
* Plays at the speed stored in the file (JPEG comment `EWVID fps=NN`, default 12). If the watch decodes slower than that,
  frames are skipped so the video still runs at the right speed instead of in slow motion.
* Frames up to 205x251 are shown doubled to fill the screen (fast), 410x502 frames 1:1. Larger pictures are decoded at 1/2..1/8 size.
* Baseline JPEG only (progressive JPEG is refused). No audio decoding at all.
* Expect roughly 8-12 fps at 410x502 and clearly more at 205x251 (ROM tjpgd on the S3); this was NOT measured on hardware.
  If a clip looks choppy, send it again with "Fast 205 x 251" or fewer fps.

**Code:** new `main/video_player.c/.h`. Changed: `file_explorer.c` (opens the player; the old crude MJPEG viewer is no longer used),
`file_browser.c` (video icon), `hardware_button.c/.h` (BOOT = play/pause), `main/CMakeLists.txt`.

**Files:** MJPEG here is simply JPEG frames one after another. The frame splitter skips header segments by length, so a
comment or thumbnail containing FF D9 cannot cut a frame in half.

**Tested on a PC** (`video_player.c` built with a fake tjpgd): frame splitting with junk, a fake thumbnail and tiny read chunks,
fps comment, 2x doubling geometry, skipping when the decoder is slow, oversize pictures, looping. Not built with ESP-IDF here.

## Raw RGB565 videos (.bin / .rgb565)

**Watch:** File Explorer -> tap a `.bin` (or `.rgb565`) file. Same controls as the MJPEG player (tap = controls, BOOT = play / pause,
POWER or X = close, loop on/off, progress bar).

* **File format:** frame after frame of `width * height * 2` bytes, no header, each pixel as RGB565 with the **high byte first**.
  This is exactly what "Raw RGB565 Stream (.bin)" in the matrix exporter page writes. If you make files some other way
  and they are little-endian, set `RAW_BIG_ENDIAN` to 0 at the top of `video_player.c`.
* **Size and fps come from the file name**, because the file has no header: `matrix_410x502_12fps.bin` = 410x502 at 12 fps.
  A name without them is played as 410x502 at 12 fps. Keep the exporter's name when you copy the file to the card.
  If the size in the name is wrong the picture is skewed or garbled; if the file is smaller than one frame the player says so.
* **No decoder:** a frame is read from the card into the display buffer, its bytes are swapped, and LVGL shows it. Frames of
  205x251 or smaller are shown doubled (pixel replication), 410x502 frames 1:1. Frames bigger than the screen are refused.
* **Speed is limited by the SD card, not the CPU.** One 410x502 frame is 411,280 bytes, so 12 fps needs about 4.9 MB/s.
  The card is mounted in SPI mode at 20 MHz (`sd_card.c`), which is usually well below that, so a full-size clip will play at the
  right speed but show only some of the frames (skipped with `fseek`, so skipping is free). A 205x251 clip at 12 fps needs 1.2 MB/s.
* Files above 2 GB play only their first 2 GB (FAT32 `fseek` limit in this build).

**Code:** `video_player.c/.h` (`raw_task`, `video_player_supports()`), `file_explorer.c` and `file_browser.c` (use
`video_player_supports()` instead of their own extension lists). `CMakeLists.txt` is unchanged.

## Speed notes (what limits playback, how to see it)

The player prints one line every ~2 s on the serial console, e.g.
`raw: 11.8 fps shown (target 12), 0 skipped | per frame: read 31 ms, convert 9 ms, display wait 4 ms` (MJPEG says `decode`).
If "fps shown" is below the target, look at which number is biggest:

* **read** (raw only): the SD card. `sd_card.c` now tries SDMMC 1-bit at 40 MHz first and only then SPI at 20 MHz
  (`SD_PREFER_SDMMC`, `SD_SDMMC_FREQ_KHZ`, `SD_SPI_FREQ_KHZ`). The boot log line `Trying SDMMC 1-bit mode at ...` / the card info show which one won.
* **convert / decode**: CPU. `sdkconfig.defaults` now sets 240 MHz and -O2 (ESP-IDF defaults are 160 MHz and -Og).
  After changing it, delete `Smartwatch_OS/sdkconfig` (or `idf.py fullclean`) once, otherwise the old values stay.
* **display wait**: LVGL / the panel. Smaller frames (doubled on the watch) help here too.

Rule of thumb for raw files: bytes per second = width x height x 2 x fps. 410x502 @ 12 fps is ~4.9 MB/s, 205x251 @ 12 fps is ~1.2 MB/s.
Raw reads now go through a 16 KB internal DMA buffer (`RAW_BOUNCE`) and are converted into the display buffer in the same pass.
