# SmartDash Dev Notes

## Board

- JC3636W518C / ESP32-S3R8, 1.8" round 360x360 IPS, ST77916 QSPI, CST816S touch
- Vendor docs/examples: `JC3636W518EN/` (gitignored, local reference)
- Pinout source: `JC3636W518EN/2-Program Example/Demo_Arduino_V1.0/ST77916_LVGL_DEMO/pincfg.h`

## Vehicle

- Honda Dunk AF78, 4-pin Honda diagnostic connector
- Adapter: Honda 4 pin -> OBD2 for ELM327
- Redline: 8000 RPM; tachometer full scale: 12000 RPM

## Key constraints

- ESP32-S3 has **no Bluetooth Classic** - ELM327 must be BLE compatible
- Display is QSPI ST77916 360x360, not SPI GC9A01
- `Serial.printf` over USB CDC can block ~800 ms, so runtime logs are disabled
  unless `-DSMARTDASH_SERIAL_DEBUG=1` is added to `build_flags`
- BLE scan/connect/AT state machine runs on core 0; UI + web run on core 1
- The NimBLE radio has a single owner: `elm_set_paused(true)` releases the ELM client and
  the shared scan object so `lib/ancs` can use them, and ANCS issues its first BLE call
  only after `elm_is_paused()`. `useOwnScan()` in `src/elm_ble.cpp` restores the ELM scan
  callbacks before every scan start, because `NimBLEDevice::getScan()` is device-wide
- `src/perf.cpp` writes `PERF` lines every `PERF_REPORT_MS` (5 s): average/max for
  `ui` (with setup/input/draw sub-lanes), `elm`, `web`, `serial`, the cost of the
  report itself (`log`), and the maximum interval between `loop()` entries (`period`).
  LittleFS writes are included in `period`, not in UI duration; sampling itself is
  just `micros()` + a spinlock. `src/storage.cpp` keeps `/elm.log` open between
  writes, because open/close per line cost tens of milliseconds

## Current status

- [x] PlatformIO build/upload confirmed on board
- [x] Touch/controller and backlight behavior confirmed
- [x] Minimal dashboard UI implemented in `src/ui.cpp`
- [x] BLE scan/connect + AT init implemented in `src/elm_ble.cpp` and `src/elm327.cpp`
- [x] OBD polling: screen-dependent profiles — Dash requests fast PIDs as often as
  possible plus `0105`/`ATRV` alternating once per second (each parameter every 2 s);
  Drag requests only RPM and speed; Diag adds a Mode 03 DTC query every 5 s while
  the screen is open; automatic fallback to separate `010C`/`010D` if
  multi-PID is unsupported (the adapter answers `7F 01 12` to `010C0D`)
- [x] Display update: incremental RPM arc and dirty-rectangle sprite pushes instead of full-frame flush
- [x] One-shot startup sweep, no endless demo
- [x] Navigation: from Dash swipe up opens ELM Monitor, swipe down opens About (former read-only Settings); swipe down on ELM and swipe up on About go back; from Nav swipe up opens Phone Monitor, swipe down is ignored; swipe left cycles Dash -> Drag -> Diag -> Nav -> Dash forward, swipe right cycles it backward; vertical swipes ignored on Drag/Diag/Nav; BOOT always moves one step forward
- [x] ELM Monitor shows scan results while searching/connecting, and connected adapter
  info (name, address, address type, protocol, RSSI, uptime) once AT init is done;
  opening the screen does not start a scan, `Scan` button does
- [x] NVS storage for last connected ELM MAC, address type, name and drag results
- [x] Persistent ELM connection log in LittleFS (`log`, `log all`, `clear` over USB)
- [x] Drag screen: idle wait, speed-based launch, 10 km/h splits, per-target best; every
  raw sample is saved to its own CSV in `/drag/` (last 20 runs)
- [x] Diag screen: already supported values (RPM, speed, coolant, voltage) plus stored
  DTC status/list from Service 03; `elm_set_diag_mode()` is a flag-only API, DTC is
  fetched in `elmTask` under `foundMux` and read by UI via `elm_get_dtc()`
- [x] Wi-Fi AP with a shared page style: root with SETTINGS / DRAG LOG / ELM LOG buttons,
  mobile-friendly config form at `/settings` (POST + PRG redirect), drag page at `/drag`
  with VIEW / DOWNLOAD / DELETE buttons in one row per run, a chart+table viewer at
  `/drag-view?n=...`, CSV download (`/drag-csv?n=...&dl=1`), single-run deletion
  (`/drag-delete?n=...&name=...`), and log page at `/log` with text endpoint
  `/elm-log`. Catch-all DNS + probing redirects form a captive portal that opens the root
  page on connect
- [x] WEB button on the About screen starts/stops AP, DNS and HTTP; `web_set_enabled()`
  saves `cfg_web_enabled` and restores it on boot (default off, radio down when off).
  The radio switch itself takes hundreds of ms, so it runs in a short-lived task
  pinned to core 0; `web_loop()` picks up the result and writes `webRunning`,
  the CSRF token and NVS from the UI task, then redraws About via
  `ui_web_state_changed()`. While it runs, the button shows STARTING/STOPPING and
  `web_loop()` does not call `handleClient()`
- [x] Values persisted in NVS: RPM max/redline, coolant/voltage thresholds, boot animation
  toggle, model name (defaults in `config.h`, inventory in `docs/SETTINGS.md`).
  On-device About shows device info and the WEB button only; web saves call
  `ui_settings_changed()` to force a full redraw
- [ ] Remaining settings (units, zone colors, Drag/ELM parameters)
- [ ] Navigation mode, stage P3 (nav log) — see `docs/NAV_DEV.md`. Stages P0/P2
  (transport + passive Nav screen with the Phone Monitor modal) plus P3:
  every collected notification is written to its own `/nav.log` (NAVS on the
  Notification Source event, NAVD with the assembled texts; rotation at
  512 KB, its own mutex so ancsTask writes never wait for an `/elm.log`
  upload), exposed over USB (`nav notelog [all]`, `nav noteclear`) and the web
  (`/nav` page, `/nav-log` text endpoint, CSRF-protected clear). `nav note
  app=... title=... msg=...` injects a fake notification through the same
  pipeline (script: `tools/sim_nav.py`). Verified live with an iPhone on
  2026-12-02: after pairing, full texts (app/title/msg, Cyrillic + emoji)
  arrive and render on the Nav screen — see the NAV_DEV notes about the
  pairing window and buffer sizing before touching this code
- NimBLE trap found on hardware: `NimBLEDevice::createServer()` breaks advertising
  when its `start()` lands on an active GAP procedure — `NimBLEAdvertising::start()` ->
  `NimBLEServer::start()` -> `resetGATT()` -> `ble_svc_gap_init()`, while
  `ble_gatts_reset()` returns `EBUSY` during a scan/advertising/connection, so the stack
  hits `assert failed: ble_svc_gap_init` and reboots. ANCS therefore creates the server
  in `ancs_init()` but starts it itself (`ensureServer()`) only when no scan, advertising
  or connection is active; afterwards `NimBLEAdvertising::start()` sees `m_gattsStarted`
  and skips `resetGATT()`. The server is needed for
  `NimBLEServer::getClient(connHandle)`: over the incoming iPhone link the device stays
  a peripheral while acting as the ANCS GATT client. Incoming connections are also
  watched with `NimBLEDevice::setCustomGapHandler` (`ble_gap_conn_find()` gives the peer
  address; the connect event carries only `conn_handle`)
- [x] Test with a real ELM327: connection, AT init and data reception confirmed
- [x] `010C0D` multi-PID support used with automatic legacy fallback

## PlatformIO

- Env: `jc3636w518c` in `platformio.ini`
- Build: `~/.platformio/penv/bin/pio run`
- Upload: `~/.platformio/penv/bin/pio run -t upload`
- Port is auto-detected (Linux: `/dev/ttyACM0`)
- `pio device monitor` requires an interactive stdin; use a normal terminal
  monitor if output is piped/redirected

## Libraries

- LovyanGFX 1.3.0 (display + touch) — resolved from `^1.2.7`
- NimBLE-Arduino 2.5.2 (BLE ELM327; 2.x avoids the core 3.x crash of NimBLE 1.4.3)
  — resolved from `^2.1.0`
- WiFi + WebServer (built-in)
- Preferences (built-in)

ArduinoJson was dropped from `lib_deps` on 2026-11-30: no source file included it.
Re-add it together with the first code that actually parses or emits JSON.

## UI snapshot

- Outer RPM arc: continuous fill, radii 160..176, 150°..390°, zones 8k/10k;
  active rpm uses 70% of the zone color, the inactive part 10% (see `RPM_*_BRIGHTNESS`);
  scale ends are square;
  the hot end carries a red radial strip 2 px outside and 9 px inside the arc (to RPM scale outer edge)
  (`RPM_MARKER_*`), moved incrementally with the fill and clipped to the scale
  angles (also drawn at 0 rpm)
- Inner scale: ticks every 1000 rpm, labels every 2000 rpm, radii 138..150
- Speed: 0..99 seven-segment digits; 0..9 uses one centered digit
- Bottom: coolant color thresholds <60 / 60..90 / >90, voltage <11 / 11..12 / 12..15 / >15
  (defaults; editable in the web form at `/settings`)

- ELM status: three blinking dots while searching, `ELM OK` when connected
- ELM Monitor screen: scan list before connection; connected-adapter details after
  `ELM CONNECTED` (refreshed every 600 ms, so uptime ticks)
- Drag screen: fixed `DRAG MOD` title, status line between title and timer, line
  `speed - ss.cc` (live during the run, reached speed on finish), 10 rows
  (`km/h | time | split`). The run ends at the selected limit or on an RPM drop;
  a double tap (two taps within 400 ms) resets the run: the unfinished CSV is
  removed and the automaton goes back to waiting for idle. Other taps are ignored.
  In race mode
  `elm_obd.cpp` polls only RPM and speed: `010C0D` when the adapter supports it,
  otherwise alternating `010C`/`010D` (some clones answer `7F 01 12` to the
  combined request). A sample is published in the split mode only after `010D`
  and only when both values are fresh, so the CSV never carries a new speed with
  a stale RPM. Samples carry `t_ms` = midpoint of the request/response interval
  (`t_tx_ms`/`t_rx_ms` are its bounds) and `DashData` snapshots
  are copied under a mutex so the UI never renders a half-updated sample.

## Wiring notes

- Power: Type-C (DC/DC 12 V -> 5 V on the bike)
- BT to ELM327 over BLE, auto-connect to last saved MAC
- Wi-Fi AP `SmartDash-<id>` / `smartdash` (http://192.168.4.1) serves the root page with
  SETTINGS / DRAG LOG / ELM LOG buttons, the config form at `/settings`, the drag page at
  `/drag` (VIEW opens `/drag-view?n=...` with speed/rpm chart and sample table,
  DOWNLOAD uses `/drag-csv?n=...&dl=1`, DELETE removes one run) and the log page at `/log`
  (VIEW/DOWNLOAD at `/elm-log`, the latter with `?dl=1`); `DNSServer` in catch-all mode plus
  redirects for `/generate_204`,
  `/hotspot-detect.html`, `/connecttest.txt` and `onNotFound` make a captive portal, so a
  phone opens the root page right after joining the AP. The AP is off by default and is
  toggled by the WEB button on the About screen (`cfg_web_enabled`).
  Defaults are in `config.h`, saved values in `cfg_*` NVS keys.
- UI: navigation gestures and the WEB toggle; config fields are edited from a phone
