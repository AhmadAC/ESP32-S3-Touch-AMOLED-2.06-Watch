# iPhone notifications (ANCS) for EspWatch

The watch now shows iPhone notifications: app name, title, message and time. Each app can be muted.
S3NTRY could not be found (no repository or release turned up in searches), so ANCS is built straight into this
firmware on the NimBLE stack that `phone_link.c` already runs. The watch talks to the iPhone directly over
Bluetooth; the EspWatch Link phone app is not involved.

## Apply
1. Copy the files in this zip over the project, same relative paths (`Smartwatch_OS/...`).
2. **Delete `Smartwatch_OS/sdkconfig`** (or `idf.py fullclean`) once so the new `sdkconfig.defaults` entries are read.
3. `idf.py build flash`.

New: `main/ancs_proto.c/.h` (protocol), `main/ancs_client.c/.h` (BLE client, history, mute list),
`main/app_notify.c/.h` (banner + Notify app).
Changed: `main/phone_link.c` (advertises the ANCS solicitation UUID, forwards GAP events, starts ANCS),
`main/launcher_icons.c` (Notify icon, row 5), `main/apps_hub.h`, `main/CMakeLists.txt`, `sdkconfig.defaults`.

## Pairing the iPhone
1. Watch: Settings -> **Bluetooth: ON** (it is off by default).
2. iPhone: Settings -> Bluetooth -> **EspWatch** -> Connect/Pair (accept the pairing request).
3. Tap the **(i)** next to EspWatch and switch on **Show Notifications** (iOS may ask when the watch first connects).
4. The Notify app header shows `Linked` when ANCS is running. If it says `Allow ANCS`, step 3 is missing; the
   watch retries every 8 s, so switching it on is enough.
If you paired earlier with another firmware build, "Forget This Device" on the iPhone first.

## Using it
* A new notification wakes the screen and shows a banner for 8 s: tap it for the full text, **Mute app**, or **Close**.
  Silent notifications (Focus/Do Not Disturb) are stored but do not wake the screen.
* **Notify** app (launcher, bottom row): history of the last 24, newest first -> tap for details (Mute/Unmute app,
  Delete). **Apps** lists every app seen with an on/off switch. The mute list is kept in NVS across reboots.
* Dismissing a notification on the iPhone removes it from the watch. The backlog iOS replays on connect is ignored.
* Emoji are dropped. Characters the watch font lacks (e.g. traditional-only Chinese such as 張) show as `?`. See the Chinese font section below.

## Not verified
Written without an ESP-IDF toolchain or a watch at hand. The protocol layer (`ancs_proto.c`) was unit-tested on a PC
(byte-by-byte reassembly, UTF-8 handling, dates); the NimBLE/LVGL code was only syntax-checked against stub headers.
Expect to fix small build errors. Things to watch on the first run: the serial log tag `ANCS`, display glitches
(BLE uses internal RAM), and LVGL names if your LVGL is newer than 9.1.

---

# Brightness presets and "find my watch" beeper

* **Watch:** the brightness screen (POWER button, 3 quick clicks) now has **5% / 50% / 70% / 100%** buttons under the
  slider and arrows. 5% is the lowest the firmware allows.
* **Phone link commands** (Bluetooth or HTTP, same as the other commands):
  * `{"cmd":"brightness","percent":50}` - already existed; the presets just use it.
  * `{"cmd":"beep","seconds":30}` - loud 3-beep alarm (default 30 s, max 120 s). Plays at full speaker volume even if the
    watch is muted, wakes the screen and shows "Tap or press a button to stop". Your volume/mute setting is restored.
  * `{"cmd":"beep_stop"}` - silence it. A tap on the screen or any POWER/BOOT press also stops it.
  * The status JSON now also contains `"beep":true|false`.
* If the Recorder app has the speaker, the beep is refused (`Speaker busy`).
* New: `main/beeper.c/.h`. Changed: `file_explorer.c/.h` (full-volume override), `phone_link.c`, `hardware_button.c`,
  `ui_app.c`, `main/CMakeLists.txt`.
* `WEBAPP_SNIPPET.html` is a paste-in block (brightness slider + 4 preset buttons + Beep/Stop) for your web app. Your
  HTML file was not included, so I could not edit it directly: attach it and I will merge it in.

---

# Chinese font, beep toggle, charging-screen switch

* **Chinese notifications:** the Notify app and banner now use `cjk_font_14` / `cjk_font_20` (Noto Sans CJK SC, SIL OFL 1.1),
  falling back to Montserrat so `LV_SYMBOL_*` icons still work. Coverage: ASCII, Latin-1, general and CJK punctuation,
  kana, fullwidth forms and all of GB2312 (about 7,600 simplified-Chinese characters). Traditional-only characters show `?`.
  ANCS text limits were raised (title 96 / body 400 bytes) and truncation only cuts at whole characters.
* **Flash cost about 2 MB:** `partitions.csv` factory app grew 3M -> 5M. **You must flash the new partition table**
  (full flash / `idf.py erase-flash flash`) and do a clean build (`idf.py fullclean build`). The generated
  `cjk_font_*.c` files are large (about 12 MB of source) and slow the first compile.
* Regenerate or change the character set with `python3 tools/gen_cjk_font.py` (needs Pillow, fontTools, Noto Sans CJK).
* **Charging screen switch:** `{"cmd":"charge_screen","on":true|false}`, saved in NVS (`chg_scr`), status field `"chg_scr"`.
  Off = the watch stays dark on the charger instead of showing the charge arc.
* The beeper now pushes a status update when it starts and stops so the phone's switch stays in sync.
* Changed/new: `cjk_font*.c/.h`, `ancs_proto.c/.h`, `ancs_client.c`, `app_notify.c`, `beeper.c`, `hardware_button.c/.h`,
  `phone_link.c/.h`, `main/CMakeLists.txt`, `partitions.csv`, `tools/gen_cjk_font.py`.
* Not compiled with ESP-IDF here (no toolchain): `hardware_button.c`, `phone_link.c` edits were only reviewed.
