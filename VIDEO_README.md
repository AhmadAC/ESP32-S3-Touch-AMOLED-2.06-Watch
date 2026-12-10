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
