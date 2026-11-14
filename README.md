# Drone Relay (dji-relay)

Android app (Kotlin) that bridges a PC to a DJI Mavic Mini through the DJI Mobile SDK v4.18 on a Galaxy Fold 7.
The phone runs perception + pilot + safety layers, and (since 0.4.0) also accepts velocity commands directly from a
PC over the Tailscale network.

## Build & install

```bash
cd ~/projects/dji-relay
./build.sh :app:assembleDebug          # wrapped gradle with a memory cap; takes a few minutes
cp app/build/outputs/apk/debug/app-debug.apk apks/DroneRelay-<version>.apk
```

Build from THIS checkout, not a `.worktrees/` copy: the ONNX models (`app/src/main/assets/models/`, fetched by
`tools/fetch_models.sh`) are gitignored, so a fresh worktree builds an APK with no vision models (~25 MB smaller).
APKs live in `apks/` (gitignored). Install via a Messenger file link, or `adb install -r apks/DroneRelay-<version>.apk`.
Unit tests: `./build.sh :app:testDebugUnitTest` (JVM only, no device needed).

**Merge rule:** a card's `wt/*` branch is not "done" until it is merged into master and an APK is built from master.
0.9.0 (2026-11-12) merged eight finished-but-stranded branches at once (UI1 Fly HUD, NAV1 map/route/offline maps,
NAV1-R emulator guard, S9b FC-simulator bench, auto-record state machine, preview lifecycle guard, @Volatile reset fix).

## What's in 0.13.0 (2026-11-13) - built for Ryan's Galaxy Z Fold 7 + Mavic Mini remote

- **Controller-safe screen.** The remote grips the phone along its top edge, so every control is in one bottom dock
  (Map | Engage, Take off, Land, Return | STOP | Follow, Track, Look, Record | Settings). The top strip is information
  only. `HudZones` + `HudRenderTest` fail the build if a touch target enters the blocked zone.
- **Tactical HUD** over the live camera (`TacticalHud.kt`): speed / altitude tapes, heading tape with target and home
  carets, target brackets + data block (state, range, closure, bearing, elevation, ID match %), trail, 2 s prediction,
  SEARCH cue, north-up top view. Settings > HUD turns it off.
- **Real person re-identification** (`ReIdNet`, `TargetIdentity`): OSNet x1.0 on the phone, a gallery of looks, known
  bystanders as negatives, three matching looks in a row before a re-lock. See `tools/reid_onnx/README.md`.
- **Fold 7:** folding / unfolding no longer restarts the app (the drone link, recording and app control survive); the
  camera picture keeps 16:9 on both screens and boxes, taps and HUD share its rectangle (`AspectFit`); phone-heat and
  phone-battery alerts, vision eases off when the phone reports heat.
- **Efficiency:** one video listener (was 6-7), no per-frame allocations, depth on its own thread and only when needed,
  CPU-vs-XNNPACK pick at load, `[perf]` line every 15 s in the lab log.
- **Bench use:** Settings > FC simulator (props-off bench) > Start, THEN Engage. Engage is refused on the real aircraft
  without the FC simulator, and the FC simulator cannot start in flight.

## What's in 0.9.0

- **Full-screen DJI Fly-style HUD** (default). The old scrolling screen is still in Settings -> legacy layout.
- **Map page** (HUD map button): drone, home, geofence, route, trail; route editor with drag/undo/save/load,
  pre-flight checklist, hold-to-fly, pause/skip; offline map areas (MBTiles).
- **Props-off FC simulator** (S9b): Settings -> long-press **Aircraft** opens the dev bench dialog; status shows `FC-SIM ON`.
- **Auto-record** per flight with a link-loss watchdog; the Record button and auto-record no longer fight.
- **Diagnostics:** each crash is reported once (not on every launch), native crash dumps are readable, the startup
  log dump no longer re-sends its own earlier dumps.

## PC control link (port 8721)

A WebSocket server on `0.0.0.0:8721` accepts ONE active client (a second connection replaces the first).
Over Tailscale the phone's address is stable, e.g. `ws://100.94.230.62:8721` (check `tailscale ip` on the phone).

### PC -> phone (text frames, one JSON object each)

```json
{"type":"vel","vn":0.0,"ve":0.0,"vd":0.0,"yaw_rate":0.0}
{"type":"engage"}
{"type":"release"}
{"type":"takeoff"}
{"type":"land"}
{"type":"rth"}
{"type":"cancel_rth"}
```

`vel` is a world-frame velocity (AirSim NED): **vn** = m/s north, **ve** = m/s east, **vd** = m/s DOWN
(positive = descending), **yaw_rate** = deg/s clockwise.

### Phone -> PC (only these two types)

```json
{"type":"telemetry","ts":1731234567890,"mode":"GPS Sport","vs_enabled":true,
 "lat":41.5,"lon":-81.6,"alt":12.3,"vx":0.1,"vy":0.0,"vz":-0.05,
 "roll":0.4,"pitch":-0.2,"yaw":178.0,"batt":92,"gps_level":3,"vision_pos":false}
{"type":"state","connected":true,"reason":"engaged"}
```

Telemetry is pushed at >= 10 Hz (the phone re-pushes the freshest snapshot at 20 Hz while engaged, so the rate
never dips even if the FC callbacks are slower). `vx/vy/vz` are the NED velocity components, `vs_enabled` mirrors
virtual-stick engagement by the PC. `vision_pos` is currently always `false` (TODO: wire DJI vision state).

`gps_level` scale: **0** = fewer than 4 satellites (no reliable fix), **1** = 4-6, **2** = 7-9, **3** = 10 or more.

### Limits and failsafes (single source: `PcContract.kt`)

| constant        | value          | meaning |
|-----------------|----------------|---------|
| VN_MAX / VE_MAX | 1.0 m/s        | horizontal speed clamp per axis |
| VD_MAX          | 0.5 m/s        | vertical speed clamp (down positive) |
| YAW_MAX         | 30 deg/s       | yaw rate clamp |
| RESEND_HZ       | 20 Hz          | how often the phone re-sends the last command to the FC (DJI needs a continuous virtual-stick stream) |
| WATCHDOG_MS     | 1000 ms        | no PC message for 1 s while engaged -> release virtual stick (hover; RC takes back over) |
| LAND_AFTER_MS   | 10000 ms       | still no PC message 10 s after that release -> auto-land |
| LOW_BATT_PCT    | 30 %           | while engaged: release + land at or below this battery level |

Any inbound message — even malformed JSON — counts as "PC alive" for the watchdog. A `state` message is emitted
on every connection/state change (`reason` carries the human-readable explanation, e.g. `replaced`,
`pc disconnected`, `watchdog: no PC message for 1000 ms -> released`, `auto-land after 10 s without PC`).

The PC path uses the virtual stick in the **GROUND** coordinate system with velocity modes: per DJI's Flight
Controller guide table row `Ground | Velocity`, positive Roll = north, positive Pitch = east, positive throttle =
up (hence `throttle = -vd`), yaw = deg/s clockwise. The phone-side Pilot keeps using the BODY frame; each path
sets the correct coordinate system before sending. Phone ENGAGE is refused while the PC has control and vice versa.
Phone-side STOP (button, either volume key, app backgrounded, RC stick movement > 0.25) also releases PC control.

### PROPS-OFF bench protocol (do this before any flight)

1. Phone connected to the RC, aircraft powered on, **props OFF**.
2. Tap **Aircraft** in the app; wait for telemetry on the screen.
3. From the PC: `websocat ws://<phone-tailscale-ip>:8721` — expect a `{"type":"state",...,"reason":"connected"}`
   and a telemetry stream of >= 10 Hz. Send `{"type":"engage"}` — expect `vs_enabled:true` in the telemetry frames.
4. Send `{"type":"takeoff"}` — with props off the motors must NOT spin; the command should still ack
   (`takeoff failed: <error>` is also an acceptable, logged ack — record what it says). Send a few
   `vel` commands and watch the phone screen `v(N,E,D)` and the app log line
   `vel vn=.. ve=.. vd=.. yaw=.. -> roll/.. pitch/.. yaw/.. throttle/..` to verify the axis mapping bench-side.
5. Kill websocat — expect a release state within 1 s (`pc disconnected` + `auto-land in 10 s ...`). If airborne,
   the auto-land must fire ~10 s later. Reconnect within the 10 s and the countdown cancels.
6. RC-override test — record which physical RC action interrupts virtual stick:

   | RC action             | interrupts virtual stick? | observed |
   |-----------------------|---------------------------|----------|
   | stick move (any)      | ? (pending bench)         |          |
   | pause / RTH button    | ? (pending bench)         |          |

   Result pending bench with Ryan.
