# Drone Relay 0.13.18-field (NS-N0 FIELD BUILD, one-button AUTOPILOT)

Branch `ns-n0-realflight` (worktree `.worktrees/realflight`), local only. Not merged, not pushed, not installed.
Base: master 0.13.16 (TRK-1) + `wt/rec1` (REC-1 frame recorder). 0.13.17-field (Settings arm + separate Engage) was replaced
after Ryan's field test on 2026-11-17: arm/engage/hold and the stick takeover worked, but the route was refused 5x by the old
25 m / 3-9 m limits, and leaving the app to send a message disarmed everything.

## How Ryan flies it
1. Take off by REMOTE (the app never takes off or lands the real aircraft). Climb above 2 m (about 5 m is good).
2. The big blue **AUTOPILOT** button appears (lower right) whenever the real aircraft is linked and airborne and the FC simulator is off.
3. Tap it. One chooser:
   - three toggles at the top: **Cinematic / Normal / Sport** (one tap, remembered, default Normal; tapping one while flying applies at once)
   - **Hover here**
   - **Fly a saved route**: lists the plan on the map first (if it has waypoints), then every saved plan (same store as the map's Save/Open) as `name (n wp)`. One tap starts it.
   - **Cancel**
4. Choosing does everything at once: arm REAL FLIGHT (silently when nothing blocks it), take control, load the route, fly. No Settings arm, no Engage button, no preflight checkbox, no hold-to-start in this path. (The sim / FC-sim bench path is unchanged.)
5. Anything blocking a start is shown ON SCREEN in a dialog in plain words, e.g. "GPS sees 7 satellites - need 10", "Waypoint 3 is a landing point - ...", "No saved routes on this phone - draw one on the map and Save it".
6. Give control back any time: the big STOP in the dock, either volume key, the notification's STOP, or just move a stick.

## Arm conditions (checked silently at the tap; reasons shown if any fail)
FC simulator off; aircraft link up with telemetry fresher than 1 s; GPS >= 10 satellites; DJI home point recorded (valid position);
battery >= 40 % (unknown = refuse); aircraft flying and >= 2 m up; valid GPS position; PC link not in control.

## Auto-release (gate closes, virtual stick released, aircraft hovers on its own GPS hold, remote has it)
| Trigger | Threshold |
|---|---|
| STOP (dock, volume keys, notification) | any |
| Remote stick moved | > 25 % deflection |
| Link loss | link down or telemetry older than 1 s |
| Battery | < 25 % (or unknown) |
| GPS satellites | < 8 |
| Altitude floor | < 2 m (or NaN) |
| GPS position lost / aircraft not flying / FC simulator started | any |
| Armed but never took control | 60 s |
| Any exception inside the gate | fail closed |
Checked at 20 Hz on every command (DjiLink.sendVel) and every 500 ms on a UI timer. The banner shows the reason for 20 s.

**No horizontal fence and no in-flight ceiling (Ryan, 2026-11-17).** No distance-from-home or distance-from-engage check,
no distance-based release, no waypoint distance check. **DJI's own Max Distance and Max Altitude settings on the aircraft
(DJI Fly > Safety) are the backstop: set them before flying.** The app's own SafetyLayer still refuses to command a climb
above 30 m (SafetyConfig.maxAltM), and RouteLimits clamps waypoint heights to 1-30 m.

## Speed profiles (app-side; under virtual stick the Mini's own C/N/S switch does not govern app commands, so nothing is mirrored)
| Profile | Horizontal | Vertical | Yaw | Accel horiz / vert / yaw (ramps) |
|---|---|---|---|---|
| Cinematic | 1.0 m/s | 0.5 m/s | 15 deg/s | 0.4 m/s^2 / 0.3 / 20 (smooth starts and stops) |
| Normal (default) | 3.0 m/s | 1.0 m/s | 30 deg/s | 1.5 / 1.0 / 60 |
| Sport | 8.0 m/s | 2.0 m/s | 60 deg/s | 2.0 / 1.5 / 120 |
Enforced twice: the SafetyLayer config (caps + slew ramps, swapped mid-flight without a jolt) and the real-flight gate's
final clip in DjiLink. NaN/inf command = zero. The HUD shows the active profile (banner "AUTOPILOT ON - NORMAL", button "ROUTE - Normal").

**Cruise rule (one rule, every profile):** the profile sets the cruise speed. A waypoint speed only lowers it when it was set
BELOW the editor's drop-in default (0.7 m/s). Default (0.7) or higher -> the profile cap. Never refused, only clamped.
Waypoint heights: RouteLimits clamp (1-30 m), then lifted to at least 3 m so a route never trips the 2 m floor.

**Approach / arrival:** speed toward a waypoint = min(cruise, 0.3 x distance, sqrt(2 x 2 m/s^2 x (distance - reach/2))), i.e. the
aircraft brakes v^2/2a before the point (16 m at 8 m/s). Arrival radius = max(1 m, 0.25 m per m/s of cruise): Cinematic/Normal
1 m, Sport 2 m; the "close enough for GPS" radius = max(2.5 m, reach + 1.5 m). Simulated: Sport 120 m leg reaches 8 m/s and
arrives with <= 0.5 m overshoot. Without a profile (sim/bench) the legacy route behaviour is unchanged.

## Route rules on the real aircraft
- Refused only for: no waypoints, a waypoint with no valid position, or a LANDING waypoint (the app never lands the real aircraft).
- Route end: control is released, the aircraft hovers, and a notification says **"Route done - hovering, take the sticks"**. Land by remote.
- Safety-layer battery RTH releases control instead of commanding RTH (use the remote's RTH).
- Only Hover and Route on the real aircraft (Follow / Scan / Policy refused). The PC link can never fly the real aircraft. App take-off stays FC-sim-only.

## Leaving the screen (verified from the code)
The pilot loop is its own 20 Hz thread (Pilot.startLoop), telemetry arrives through the DJI SDK callback (not the Activity), and
`FlightService` (foreground service + partial wake lock, started in onPause whenever the pilot is engaged) keeps the process and
that thread alive; the real-flight checks keep running inside DjiLink.sendVel. So **leaving the app does NOT disarm**: the
autopilot keeps flying and the notification's STOP stays available. If the service cannot be started, the app switches to
HOLD (hover) WITHOUT releasing and posts "Autopilot holding - app in background". The aircraft is never left with no command
stream and no release. (Pure policy in `Autopilot.onLeaveScreen`, tested.)

## Files
New: `RealFlightGate.kt`, `Autopilot.kt`, `FlightProfile.kt`, tests `RealFlightGateTest.kt`, `AutopilotProfileTest.kt`.
Changed: `DjiLink.kt` (gate in enableControl/sendVel, profile caps, home point to the gate, PC-link lock), `Pilot.kt` (profiles,
no fence while real, STOP disarms, route-end release + notify hook, mode/landing rules), `RouteBehavior.kt` (profile cruise,
braking, scaled arrival), `Safety.kt` (config swappable mid-flight), `FlightService.kt` (info notifications),
`MainActivity.kt` (AUTOPILOT chooser, saved-route list, background policy, banner), `HudLayout.kt` (AUTOPILOT button, banner;
Settings arm removed), `app/build.gradle` (0.13.18-field).

## Test + build results (2026-11-17 ~14:20 CT)
- `./build.sh :app:testDebugUnitTest`: **308 tests, 0 failures** (RealFlightGateTest 64, AutopilotProfileTest 25, all legacy suites incl. RouteBehaviorTest unchanged and green).
- APK `~/projects/dji-relay/apks/DroneRelay-0.13.18-field.apk` (132.9 MB, versionName 0.13.18-field, versionCode 26111714 > 0.13.17-field's 26111713, 3 ONNX models, sha256 d65bd58b...).
- Delivery (NOT done): `~/projects/sable-messenger/labd/sable-notify -f <apk> "[icon:app]\n<text>"` or `adb install -r`.

## Known limits / risks
1. No app fence: a wrong or far saved route will be flown. DJI's Max Distance / Max Altitude are the only distance limits now.
2. Sport (8 m/s) has never flown on the real Mini; the approach was only checked in the JVM plant (ideal response, no wind, no
   video/telemetry delay). Wind, GPS noise and the ~0.2-0.4 s link delay can still overshoot. Try Normal first.
3. Pilot/DjiLink/MainActivity glue (one-tap start, notifications, background continuation) needs Android and is covered by code
   review, not unit tests.
4. Stick takeover depends on the remote's stick callback (bench- and field-verified 11-16/11-17). Remote flight-mode switch and RTH are the backstops.
5. The gate trusts DJI telemetry (altitude, sats, battery): stale data is caught, wrong data is not.
