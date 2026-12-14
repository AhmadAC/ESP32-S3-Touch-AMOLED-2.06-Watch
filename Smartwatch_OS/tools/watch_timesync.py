#!/usr/bin/env python3
"""
watch_timesync.py - set the ESP32-S3 watch's clock from this computer over USB.

The watch answers a small text REPL on its USB port while it has USB power (see main/usb_console.h).
This tool finds the watch, sends the computer's current time + UTC offset, and checks the answer.

  python watch_timesync.py                 sync once and exit (0 = done, 1 = no watch / no answer)
  python watch_timesync.py --watch         keep running: sync every time the watch is plugged in
                                           (and again every --every minutes while it stays connected)
  python watch_timesync.py --install-autostart     start "--watch" automatically when you log in
  python watch_timesync.py --uninstall-autostart
  python watch_timesync.py --flash         ask the watch to restart into the bootloader (same as Settings > Flash)
  python watch_timesync.py --repl          type commands to the watch yourself (help, time, settime, ...)
  python watch_timesync.py --list          show the serial ports that look like the watch
  python watch_timesync.py --port COM7     use a specific port instead of auto-detecting

Needs Python 3.7+ and pyserial:   pip install pyserial
Linux: your user must be allowed to open serial ports (group "dialout" / "uucp").
"""
import argparse
import datetime
import os
import platform
import subprocess
import sys
import threading
import time
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    sys.stderr.write("pyserial is missing. Install it with:   pip install pyserial\n")
    sys.exit(2)

# The ESP32-S3 built-in USB Serial/JTAG port (also what the ROM bootloader uses).
ESP_VID = 0x303A
ESP_PID = 0x1001
PREFIX = "@watch "

_log_file = None


def log(msg):
    line = "%s  %s" % (datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), msg)
    if sys.stdout is not None:           # pythonw.exe has no console
        try:
            print(line, flush=True)
        except Exception:
            pass
    if _log_file:
        try:
            with open(_log_file, "a", encoding="utf-8") as f:
                f.write(line + "\n")
        except Exception:
            pass


# ----------------------------------------------------------------------------------------------------------------
# Talking to the watch
# ----------------------------------------------------------------------------------------------------------------
def find_ports():
    return sorted(p.device for p in list_ports.comports() if p.vid == ESP_VID and p.pid == ESP_PID)


def open_port(dev):
    # DTR/RTS must stay low: on the S3's USB Serial/JTAG port they are the reset / boot lines.
    s = serial.Serial()
    s.port = dev
    s.baudrate = 115200
    s.timeout = 0.2
    s.write_timeout = 1.0
    s.dtr = False
    s.rts = False
    s.open()
    return s


def command(ser, line, expect, timeout=1.5):
    """Send one line, return the text after '@watch ' of the matching reply, or None if there was none."""
    try:
        ser.reset_input_buffer()
    except Exception:
        pass
    ser.write(("\n" + line + "\n").encode("ascii"))
    ser.flush()
    end = time.time() + timeout
    while time.time() < end:
        raw = ser.readline()
        if not raw:
            continue
        text = raw.decode("utf-8", "replace").strip()
        i = text.find(PREFIX)
        if i < 0:
            continue
        body = text[i + len(PREFIX):]
        if body.startswith("OK " + expect) or body.startswith("ERR"):
            return body
    return None


def utc_offset_minutes():
    """UTC offset of this computer's local time right now (DST included), minutes EAST of UTC."""
    off = time.localtime().tm_gmtoff
    return int(round(off / 60.0))


def sync_port(dev, attempts=6):
    """Set the watch clock through `dev`. Returns the watch's confirmation text, or None."""
    try:
        ser = open_port(dev)
    except (serial.SerialException, OSError) as e:
        log("cannot open %s: %s" % (dev, e))
        return None
    try:
        # Make sure it is the watch firmware (and not the ROM bootloader / another ESP32-S3 project).
        for _ in range(attempts):
            if command(ser, "echo off", "echo", timeout=0.8):
                break
        else:
            log("%s: no answer from the watch firmware (is the watch on and plugged in? is it in bootloader mode?)" % dev)
            return None
        # Send right after a second boundary so the watch is within a few tens of ms.
        time.sleep(1.0 - (time.time() % 1.0))
        epoch = int(time.time())
        off = utc_offset_minutes()
        reply = command(ser, "settime %d %d" % (epoch, off), "settime", timeout=1.5)
        if reply is None or reply.startswith("ERR"):
            log("%s: settime failed: %s" % (dev, reply))
            return None
        return reply
    finally:
        try:
            ser.close()
        except Exception:
            pass


def flash_port(dev):
    ser = open_port(dev)
    try:
        for _ in range(4):
            r = command(ser, "bootloader", "bootloader", timeout=1.0)
            if r:
                return r
        return None
    finally:
        try:
            ser.close()
        except Exception:
            pass


def repl(dev):
    ser = open_port(dev)
    stop = threading.Event()

    def reader():
        while not stop.is_set():
            try:
                data = ser.read(256)
            except Exception:
                break
            if data:
                sys.stdout.write(data.decode("utf-8", "replace").replace("\r", ""))
                sys.stdout.flush()

    t = threading.Thread(target=reader, daemon=True)
    t.start()
    ser.write(b"\necho off\n")       # your terminal already shows what you type
    print("Connected to %s. Type 'help' for the commands, Ctrl+C or 'exit' to quit." % dev)
    try:
        while True:
            line = input()
            if line.strip().lower() in ("exit", "quit"):
                break
            ser.write((line + "\n").encode("ascii", "ignore"))
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop.set()
        try:
            ser.write(b"\necho on\n")
        except Exception:
            pass
        time.sleep(0.2)
        ser.close()


# ----------------------------------------------------------------------------------------------------------------
# Daemon mode
# ----------------------------------------------------------------------------------------------------------------
def watch_loop(every_min, poll_s=2.0):
    log("watching for the watch (USB %04X:%04X); Ctrl+C to stop" % (ESP_VID, ESP_PID))
    last_ok = {}        # port -> time of the last good sync
    next_try = {}       # port -> earliest time for the next attempt
    while True:
        ports = find_ports()
        for gone in [p for p in last_ok if p not in ports]:
            log("%s disconnected" % gone)
            del last_ok[gone]
        for gone in [p for p in next_try if p not in ports]:
            del next_try[gone]
        now = time.time()
        for dev in ports:
            due = dev not in last_ok or (every_min > 0 and now - last_ok[dev] >= every_min * 60)
            if not due or now < next_try.get(dev, 0):
                continue
            log("found %s, syncing the time..." % dev)
            reply = sync_port(dev)
            if reply:
                log("%s: %s" % (dev, reply))
                last_ok[dev] = time.time()
                next_try.pop(dev, None)
            else:
                # Not answering yet (still booting, bootloader mode, ...): try again in a little while.
                next_try[dev] = time.time() + 10
        time.sleep(poll_s)


# ----------------------------------------------------------------------------------------------------------------
# Autostart at login
# ----------------------------------------------------------------------------------------------------------------
def _script_cmd():
    script = str(Path(__file__).resolve())
    logf = str(Path.home() / "watch_timesync.log")
    return script, logf


def install_autostart():
    script, logf = _script_cmd()
    system = platform.system()
    if system == "Windows":
        startup = Path(os.environ["APPDATA"]) / "Microsoft/Windows/Start Menu/Programs/Startup"
        py = Path(sys.executable)
        pyw = py.with_name("pythonw.exe")
        exe = str(pyw if pyw.exists() else py)
        vbs = startup / "WatchTimeSync.vbs"
        cmdline = '"%s" "%s" --watch --log "%s"' % (exe, script, logf)
        vbs.write_text('CreateObject("Wscript.Shell").Run "%s", 0, False\n' % cmdline.replace('"', '""'), encoding="ascii")
        print("Installed:", vbs)
        print("It starts hidden the next time you log in. To start it now: double-click that file.")
    elif system == "Darwin":
        plist = Path.home() / "Library/LaunchAgents/com.espwatch.timesync.plist"
        plist.parent.mkdir(parents=True, exist_ok=True)
        plist.write_text(
            '<?xml version="1.0" encoding="UTF-8"?>\n'
            '<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">\n'
            '<plist version="1.0"><dict>\n'
            '<key>Label</key><string>com.espwatch.timesync</string>\n'
            '<key>ProgramArguments</key><array><string>%s</string><string>%s</string><string>--watch</string>'
            '<string>--log</string><string>%s</string></array>\n'
            '<key>RunAtLoad</key><true/><key>KeepAlive</key><true/>\n'
            '</dict></plist>\n' % (sys.executable, script, logf))
        subprocess.call(["launchctl", "unload", str(plist)], stderr=subprocess.DEVNULL)
        subprocess.call(["launchctl", "load", str(plist)])
        print("Installed:", plist, "(running now and at every login)")
    else:
        unit = Path.home() / ".config/systemd/user/watch-timesync.service"
        unit.parent.mkdir(parents=True, exist_ok=True)
        unit.write_text(
            "[Unit]\nDescription=Set the ESP32-S3 watch clock over USB\n\n"
            "[Service]\nExecStart=%s %s --watch\nRestart=always\nRestartSec=5\n\n"
            "[Install]\nWantedBy=default.target\n" % (sys.executable, script))
        subprocess.call(["systemctl", "--user", "daemon-reload"])
        subprocess.call(["systemctl", "--user", "enable", "--now", "watch-timesync.service"])
        print("Installed:", unit, "(running now and at every login; log: journalctl --user -u watch-timesync)")
        print("If it cannot open the port, add yourself to the serial group:  sudo usermod -aG dialout $USER  (then log in again)")


def uninstall_autostart():
    system = platform.system()
    if system == "Windows":
        p = Path(os.environ["APPDATA"]) / "Microsoft/Windows/Start Menu/Programs/Startup/WatchTimeSync.vbs"
        if p.exists():
            p.unlink()
            print("Removed", p, "(a copy that is running right now keeps running until you log out)")
        else:
            print("Nothing to remove.")
    elif system == "Darwin":
        p = Path.home() / "Library/LaunchAgents/com.espwatch.timesync.plist"
        subprocess.call(["launchctl", "unload", str(p)], stderr=subprocess.DEVNULL)
        if p.exists():
            p.unlink()
        print("Removed", p)
    else:
        subprocess.call(["systemctl", "--user", "disable", "--now", "watch-timesync.service"])
        p = Path.home() / ".config/systemd/user/watch-timesync.service"
        if p.exists():
            p.unlink()
        print("Removed", p)


# ----------------------------------------------------------------------------------------------------------------
def pick_port(args):
    if args.port:
        return args.port
    ports = find_ports()
    if not ports:
        return None
    if len(ports) > 1:
        log("several candidates %s, using %s (choose another with --port)" % (ports, ports[0]))
    return ports[0]


def main():
    global _log_file
    ap = argparse.ArgumentParser(description="Set the ESP32-S3 watch clock from this computer over USB.")
    ap.add_argument("--port", help="serial port (default: auto-detect the ESP32-S3 USB Serial/JTAG port)")
    ap.add_argument("--watch", action="store_true", help="keep running and sync whenever the watch is plugged in")
    ap.add_argument("--every", type=int, default=30, metavar="MIN",
                    help="with --watch: also re-sync every MIN minutes while connected (0 = only on plug-in, default 30)")
    ap.add_argument("--log", metavar="FILE", help="also write the messages to this file")
    ap.add_argument("--flash", action="store_true", help="restart the watch into the bootloader (like Settings > Flash)")
    ap.add_argument("--repl", action="store_true", help="interactive prompt to the watch")
    ap.add_argument("--list", action="store_true", help="list candidate serial ports and exit")
    ap.add_argument("--install-autostart", action="store_true", help="run --watch automatically at login")
    ap.add_argument("--uninstall-autostart", action="store_true", help="remove the automatic start")
    args = ap.parse_args()
    _log_file = args.log

    if args.install_autostart:
        install_autostart()
        return 0
    if args.uninstall_autostart:
        uninstall_autostart()
        return 0
    if args.list:
        for p in list_ports.comports():
            mark = "  <- looks like the watch" if (p.vid == ESP_VID and p.pid == ESP_PID) else ""
            print("%s  %s  VID:PID=%s:%s%s" % (p.device, p.description,
                  "%04X" % p.vid if p.vid else "----", "%04X" % p.pid if p.pid else "----", mark))
        return 0
    if args.watch:
        try:
            watch_loop(args.every)
        except KeyboardInterrupt:
            pass
        return 0

    dev = pick_port(args)
    if not dev:
        log("no watch found. Plug it in with a data cable (and keep it on; it must have USB power). Try --list.")
        return 1
    if args.repl:
        repl(dev)
        return 0
    if args.flash:
        r = flash_port(dev)
        if r:
            log("%s: %s. The watch is now in download mode on the same port - flash it with esptool / your flasher." % (dev, r))
            return 0
        log("%s: no answer (is the new firmware on the watch?)" % dev)
        return 1
    reply = sync_port(dev)
    if reply:
        log("%s: %s" % (dev, reply))
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
