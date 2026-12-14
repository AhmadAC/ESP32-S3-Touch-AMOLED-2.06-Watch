// File: Smartwatch_OS/main/usb_console.h
//
// USB serial REPL + "Flash" (bootloader) helper.
//
// REPL
//   While the watch has USB power (cable / charger) it listens on its USB Serial/JTAG port, the same USB port that
//   already carries the log output. Open that port with any serial terminal (115200 8N1 - the speed is ignored) and
//   type a command + Enter, or let tools/watch_timesync.py do it automatically:
//
//       help                         list the commands
//       ping                         -> "@watch OK ping pong"
//       time                         show the watch's epoch, local time and UTC offset
//       settime <epoch> [<off_min>]  set the clock. <epoch> = seconds since 1970 (UTC), <off_min> = UTC offset of the
//                                    local time zone in minutes, EAST positive (Perth = 480, Sydney = 600/660,
//                                    London = 0/60, New York = -300/-240). Without <off_min> the saved zone is kept.
//                                    Sets the system clock, saves the zone and writes the PCF85063 hardware RTC.
//       echo on|off                  echo typed characters back (default on, the sync tool switches it off)
//       bootloader                   same as Settings > Flash: restart into the ROM download mode
//       reboot                       restart the watch
//
//   Every reply line starts with "@watch " ("@watch OK ..." / "@watch ERR ...") so a program can pick it out of the
//   normal log output.
//
//   The port is polled from the button task (usb_console_poll()), straight on the USB Serial/JTAG FIFO registers:
//   no extra task, no driver, no RAM. Nothing is read while the watch runs on battery.
//
// Flash
//   usb_console_request_bootloader() puts the chip into the ROM serial bootloader ("download mode") by software,
//   exactly what holding PWR for 5 s, then BOOT + reset does by hand. It is called by the Flash button at the bottom
//   of Settings and by the REPL command "bootloader". The watch then shows up on the computer as the ESP32-S3
//   download device (the same COM port as before), ready for esptool / the web flasher.
#ifndef USB_CONSOLE_H
#define USB_CONSOLE_H

#include <stdint.h>

// Call every pass of the button task (10 ms / 40 ms). Cheap: one PMU read per second, one register read per call.
void usb_console_poll(uint32_t now_ms);

// Returns at once. A short-lived task shows "Flash mode" on the screen and restarts into the bootloader.
void usb_console_request_bootloader(void);

#endif // USB_CONSOLE_H
