# Battery percentage

The icon (top right), the charging arc and the phone status now show the same number, and it no longer jumps when you plug in,
unplug, or wait a few seconds after boot.

**What was wrong**
* The charging arc and the phone status printed the raw fuel-gauge value. The icon used the voltage curve instead whenever the gauge
  and the voltage were 25 points apart. On this watch the gauge disagrees with the voltage by far more than that (for example 46 %
  against 75-92 %), so the screens showed different numbers.
* While charging, the cell voltage reads about 0.1 V high. The old correction was a fixed 0.05 V applied when the charger state bit
  said "charging", so the number moved a few points whenever that bit changed and by a lot when the cable was pulled.
* The first three readings after boot came every second and the rest every 5 s, and each reading could choose a different source.

**What it does now** (all in `battery.c`)
* One shared value, `battery_percent_shown()`; `battery_poll()` fills `percent` from the same state.
* The voltage is corrected for the charger BEFORE it is smoothed (0.08 V in the constant-current phase, 0.02 V in trickle / pre-charge), so
  plugging or unplugging does not step the estimate.
* The fuel gauge is only used after it matched the voltage estimate within 8 points three polls in a row; it is dropped again if it is
  more than 20 points off. An uncalibrated gauge is therefore ignored (the log line says `ignored`).
* The shown number moves one point at a time (every 10 s, every 3 s while it is more than 15 points off, every 90 s in the constant-voltage
  phase). Charging never lowers it. On battery it goes down; it goes up only to repair an under-read (1 point per 60 s for 3-9 points,
  1 per 10 s from 10 points), so a load sag cannot make it wobble or leave it too low for long. When the charger reports "done" it shows 100.
* The poll runs every 2 s.

**Changed:** `battery.c/.h`, `ui_app.c` (charging arc reads the shared value, 2 s poll), `phone_link.c` (status uses the shared value).

**Calibrating the gauge (optional):** if you want the AXP2101 gauge to become trustworthy, charge to full on the charger and let the watch
run down once; watch the serial log: `gauge: NN% (trusted)` appears once it follows the voltage.

Tested on a PC with a simulated PMU (plug, unplug, boot, load sag, constant-voltage creep, gauge off by 30 points); not built with ESP-IDF here.
