# Drone Relay 0.13.17-field (NS-N0 FIELD BUILD)

Branch `ns-n0-realflight` (worktree `.worktrees/realflight`), local only. Not merged, not pushed, not installed.
Base: master 0.13.16 (TRK-1) + `wt/rec1` (REC-1 frame recorder, merged because the 0.13.16 build on the phone had "Rec frames").

## What it does
The installed build refuses every virtual-stick command unless DJI's FC simulator runs (props off). This build adds a
second, much stricter way to open that gate: **REAL FLIGHT armed**. Design rule: the app never takes off and never lands the
real aircraft. Ryan takes off by remote, climbs to about 5 m, arms REAL FLIGHT, presses Engage, runs Hold or a waypoint
route, and lands by remote.

## Arm (all must be true, or arming is refused and the reasons are listed)
| Condition | Value |
|---|---|
| FC simulator | NOT running |
| Aircraft link / telemetry | up, telemetry fresher than 1 s |
| GPS satellites | >= 10 |
| Home point | recorded |
| Battery | >= 40 % (unknown = refuse) |
| Aircraft | flying, altitude >= 2 m (and <= 10 m) |
| GPS position | valid (not NaN / 0,0) |
Two steps: Settings -> "REAL FLIGHT: off (tap to arm)" -> confirm dialog ("PROPS ARE ON ... ARM - I'm at the sticks").
The gate is DISARMED on every app start and never persisted. The arm point becomes the centre of the 25 m circle.
Arming forces **Rec frames ON** and starts recording (restarts a recording that had frames off so frames begin).

## Auto-disarm (sticky; a fresh two-step arm is needed afterwards). Checked at 20 Hz on every command and every 500 ms on a UI timer
| Trigger | Threshold |
|---|---|
| STOP (screen, volume keys, notification) | any |
| Remote stick moved | > 25 % deflection (existing takeover) |
| Link loss | link down or telemetry older than 1 s |
| Battery | < 25 % (or unknown) |
| GPS satellites | < 8 |
| Leaves the circle | > 25 m from the arm point |
| Altitude | < 2 m or > 10 m (or NaN) |
| FC simulator started | any |
| GPS position lost / aircraft not flying | any |
| Armed but never took control | 60 s |
| App leaves the screen | immediate release (no background flight on a real aircraft) |
| Any exception inside the gate | disarm (fail closed) |
On disarm: virtual stick released (aircraft hovers on its own GPS hold, remote has it), red banner shows the reason for 20 s,
haptic buzz, reason written to the log and the flight file (`real-flight` events).

## Caps (applied to every real command inside DjiLink, whatever the route asks)
Horizontal 1.0 m/s, vertical 0.5 m/s, yaw 20 deg/s. NaN/inf command = zero. (Existing SafetyLayer limits still apply first.)

## Other restrictions while armed
- Only **Hold** and **Route** modes (Follow / Scan / Policy are refused).
- A route is refused unless every waypoint is within 22 m of the arm point and 3-9 m up, and none is a LANDING point.
- Route end = control released: the aircraft hovers, Ryan flies it down by remote. No app landing.
- Safety-layer "RTH" (battery) releases control instead of the app commanding return-to-home; use the remote's RTH.
- The PC link can NOT fly the real aircraft (ground-frame control still needs the FC simulator).
- Take-off from the app stays locked to the FC simulator (unchanged).
- Starting the FC simulator is refused while armed.

## HUD
Big red banner **REAL FLIGHT ARMED - PROPS ON** (top centre, display only, not touchable so the controller-safe zones are untouched).
Status line gains "REAL FLIGHT ARMED". Settings button text shows the state.

## Files changed
`RealFlightGate.kt` (new, pure Kotlin), `DjiLink.kt` (gate hook in enableControl/sendVel, caps, PC-link lock), `Pilot.kt`
(STOP disarms, mode/plan/RTH/landing rules), `MainActivity.kt` (arm flow, banner, timer, onPause release, forced Rec frames),
`HudLayout.kt` (banner + button), `app/build.gradle` (versionName 0.13.17-field), `RealFlightGateTest.kt` (new).

## Tests
See the result block at the bottom of this file (filled in after the build).

## Known limits / risks (read before flying)
1. The gate trusts DJI telemetry (altitude, sats, battery). A stale-but-flowing telemetry value cannot be detected.
2. `Pilot` and `DjiLink` need the Android SDK and are not instantiable on the JVM: their glue (Pilot.stop disarm, route-end
   release, mode refusal, plan refusal, onPause release) is covered by code review and the props-off checklist, not by unit tests.
3. DJI virtual stick: while it is on, the Mavic Mini may ignore the remote's sticks until the app releases it. The app
   releases on > 25 % stick deflection (bench-verified 11-16), but that detection depends on the remote's stick callback.
   **The remote's flight-mode switch / RTH button and powering the remote are the real backstops. Keep a thumb on them.**
4. Waypoint arrival is GPS-accurate to a few metres; stay >= 10 m from people, trees, buildings.
5. The phone ran warm (thermal 2) on the bench: shade it.
6. TRK-1 (follow tracker) ships in this build too; it is not used in route/hold.

## Props-off first checklist (do this BEFORE any propeller goes on, on the ground, remote on)
1. Install 0.13.17-field; open it; connect the Aircraft; confirm "v0.13.17-field" in the top bar and 6/6 components.
2. Settings -> REAL FLIGHT: must read "off". Tap it: the dialog must list blockers ("aircraft not flying", "altitude below 2 m"...). Cancel. (Proves it cannot arm on the ground.)
3. Start the FC simulator (props off), Engage, run a short route, STOP: unchanged bench behaviour. Stop the simulator.
4. With the FC simulator OFF and props off: press Engage -> must say "locked - arm REAL FLIGHT". Press Take off -> "locked". Good.
5. Turn Rec frames off, then check arming later forces it ON.
## Field checklist (props on)
1. Daylight, open field, nobody within 30 m, no trees/lines. Aircraft + remote + phone charged (aircraft >= 60 %, phone cool and shaded).
2. >= 10 GPS satellites, home point recorded (the app's checklist), remote in P mode. Look at the GPS count yourself.
3. Take off by REMOTE, climb to about 5 m, hover, hands on the sticks.
4. Plan a short route on the map: 2 points, within 20 m of where you hover, 5 m up, 1 m/s. No landing point.
5. Settings -> REAL FLIGHT -> ARM. Banner must go red. Press Engage, then start the route.
6. Practice the release first: with the aircraft hovering under app control, nudge a stick: it must hand control back at once. Then re-arm.
7. Fly the route. When it ends, control is released and the aircraft hovers: land by remote.
8. Any doubt: STOP on screen, or just move a stick, or the remote's flight-mode switch. Recording uploads to ~/dji-relay-logs/flights/.

## Test + build results (2026-11-17 13:41 CT)
- Full JVM suite via `./build.sh :app:testDebugUnitTest` (the repo's memory-capped gradle wrapper): **283 tests, 0 failures, 0 errors, 0 skipped**; 64 of them are the new `RealFlightGateTest` (every arm condition incl. boundaries, every auto-disarm, stickiness, caps, plan checks, "disarmed + sim off => nothing permitted").
- APK: `~/projects/dji-relay/apks/DroneRelay-0.13.17-field.apk` (132.9 MB, versionName 0.13.17-field, versionCode 26111713 > the installed 0.13.16, so it upgrades in place; 3 ONNX models bundled; sha256 8543764b...).
- Commit `0dd290f` on branch `ns-n0-realflight` (local, not pushed, master untouched).
- Delivery (NOT done): the project's usual way is `~/projects/sable-messenger/labd/sable-notify -f <apk> "[icon:app]\n<text>"` (Messenger file link to the Fold 7); `adb install -r apks/DroneRelay-0.13.17-field.apk` is the alternative. Same package id, so it replaces 0.13.16 and keeps settings.
