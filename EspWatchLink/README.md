# EspWatch Link (phone app)

`EspWatchLink.html` is **generated**. Edit the files in `src/` and rebuild:

```
node scripts/build.mjs                         # no dependencies; writes EspWatchLink.html (single file, what the launcher loads)
python3 -m http.server 8000 --directory src    # or run the modules directly at http://localhost:8000
```

## Layout (`src/js`)
| File | Responsibility |
|---|---|
| `main.js` | entry point, wires everything |
| `config.js` `util.js` `store.js` `events.js` `state.js` `ui.js` | constants, helpers, settings storage, pub/sub, shared state `S`, log/toast/sheets |
| `bridge.js` | BLE backends (Capacitor direct, launcher bridge, Web Bluetooth) |
| `http.js` `ble-data.js` `transport.js` | HTTP + XHR, BLE data-channel parser, `send` / `command` / `xferHost` |
| `render.js` `status.js` `connection.js` | main screen, status merge, connect / reconnect logic |
| `features/transfer.js` | upload / download / list / mkdir over Wi-Fi or BLE (shared by all features) |
| `features/watchface.js` `sdcard.js` `wifi.js` `device.js` | one file per sheet |
| `features/clockstyle.js` | Clock style editor (font, color, size, position, drag to move) |
| `clock/model.js` `fonts.js` `preview.js` | clock config + `CLOCK.JSN` format, preview fonts, canvas layout |

Build rules (the build fails with a message if broken): named imports/exports only, no import cycles,
one `export const` per name, no `export let`; every import is checked against the target's exports.

## Clock style
Apply = upload font to `/sdcard/FONTS/` (only if not already there) -> write `/sdcard/CLOCK.JSN` -> send `{"cmd":"clock_reload"}`.
Needs the firmware changes in `../CLOCK_STYLE_README.md`.
