# Time sync over USB + Settings > Flash

Copy over your project (same paths).
New: `Smartwatch_OS/main/usb_console.c/.h`, `Smartwatch_OS/tools/watch_timesync.py`.
Changed: `Smartwatch_OS/main/hardware_button.c/.h`, `Smartwatch_OS/main/ui_app.c`, `Smartwatch_OS/main/CMakeLists.txt`.
No `sdkconfig` change needed.

## 1. The watch gets the computer's time automatically

While the watch has USB power it answers a tiny text REPL on its USB port (the same port that prints the log).
The PC tool sends the computer's current time and UTC offset; the watch sets the system clock, saves the time zone
(same path as the phone app: `wifi_app_set_time`) and writes the PCF85063 hardware RTC, so it survives power-off.

On the computer (once): `pip install pyserial`

    python Smartwatch_OS/tools/watch_timesync.py                      sync once
    python Smartwatch_OS/tools/watch_timesync.py --install-autostart  sync automatically from now on

`--install-autostart` starts a hidden background watcher at login (Windows: Startup folder, macOS: LaunchAgent,
Linux: systemd user service). Every time the watch is plugged in it is synced within a couple of seconds, and again every
30 min while it stays connected (`--every`). Remove it with `--uninstall-autostart`. Log: `~/watch_timesync.log`.

### Without the tool: type it yourself (REPL)
Open the watch's COM port in any serial terminal (PuTTY / Arduino serial monitor / `idf.py monitor`, any baud rate, line
ending = Enter) or run `watch_timesync.py --repl`:

    help
    ping
    time
    settime 1781000000 480      <- epoch seconds (UTC) and UTC offset in minutes, EAST positive (Perth = 480)
    settime 1781000000          <- epoch only, keeps the saved time zone
    echo on|off
    bootloader                  <- same as Settings > Flash
    reboot

Replies start with `@watch OK ...` / `@watch ERR ...`.

Notes
- The zone is stored as a fixed offset (as the phone app does). If your region changes with daylight saving, the next
  sync (plug-in or the 30 min refresh) corrects it.
- The REPL only listens while USB power is attached, and is polled from the existing button task: no new task, no RAM.
- It is not available in "USB drive mode" (that is a separate minimal firmware) or while the watch is in the bootloader.
- The tool keeps DTR/RTS low when opening the port, because on the S3's built-in USB they are the reset/boot lines.

## 2. Settings > Flash

A new **Flash** button is the last button on the Settings screen (the buttons are a little smaller so all 7 fit).
Tap it: the watch shows "Flash mode", dims the panel, and restarts straight into the ROM serial bootloader. The same COM
port then speaks the esptool protocol, so flash as usual (esptool / web flasher). No PWR 5 s + BOOT needed.
After flashing, the flasher's normal reset starts the new firmware. If the watch stays in download mode, hold PWR 5 s
and switch it on again.
`watch_timesync.py --flash` (or `bootloader` in the REPL) does the same from the computer.

## Not verified on hardware
There is no ESP-IDF toolchain in the sandbox where this was written, so the firmware part has not been built or run on
the watch; the first CI build is the real compile test. What was tested: the REPL parser/commands compiled natively with
stubbed ESP-IDF headers (settime sign convention, range checks, errors, bootloader command), and `watch_timesync.py` end to
end against that compiled code over a pseudo-terminal. The register write for the bootloader and the `usb_serial_jtag_ll_*`
calls were checked against the ESP-IDF v5.4 sources.
