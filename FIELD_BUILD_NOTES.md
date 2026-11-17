# Drone Relay 0.13.23-field (see below for earlier changes)

## What 0.13.23-field changed (on top of 0.13.22-field, which was already committed on this branch by another session)
1. **One silent notification (Ryan 11-17: one buzz per photo).** `NotifPolicy`: a single foreground-service notification, fixed id 4711,
   channel `flight_quiet` = IMPORTANCE_LOW, no sound, no vibration, no badge, only-alert-once (the old HIGH `flight` channel is deleted:
   an app cannot lower an existing channel). Posted on a STATE change only (first post, flight <-> uploading); text-only changes
   ("Uploading n files" ticking down, flight status) at most one update per 30 s; uploading -> idle ends the service, nothing posted.
   Repeat service starts (every upload kick) no longer re-post (`FlightService.running`, `fgStarted`). Audited every notify call:
   the only others are `notifyInfo` (route done / autopilot holding): one-off EVENTS on their own `flight_alerts` channel, fired by
   the pilot, never by uploads. No notification is posted per file, batch, retry, pass, "upload queue" log line or frame.
2. **Relative obstacle guard (Ryan's 14:36 flight finding).** `ObstacleInfo.front` is relative closeness (normalised per frame), so it
   zeroed forward motion in 60/123 frames and slowed in 100 while the real nearest object was 8-20 m away. Setting
   "Obstacle slow-down/stop (relative guard)": **default OFF in real autopilot (Route and Hover)**, ON/OFF toggle in the AUTOPILOT
   chooser (remembered, applies at once). OFF: no ObstacleInfo reaches `Safety.filter`, `AvoidModifier` is not applied. All other
   layers stay (speed caps, link/stick/battery/sats/floor releases). Simulator unchanged (guard on). Logged at engage:
   "obstacle guard: OFF (relative guard disabled in real flight)".
3. Tests: 345, 0 failures (new `NotifAndGuardTest` 12: <= 2 posts for 2272 uploads, 30 s spacing over 5 min, never alerting,
   guard OFF leaves forward unchanged at front = 1.0, guard ON keeps stop/slow, other layers intact).

# Drone Relay 0.13.20-field (NS-N0 FIELD BUILD, one-button AUTOPILOT, keeps working off-screen)

## What 0.13.20-field changed (phone bug 14:21: Samsung froze the app in the background mid-upload; aircraft not linked, so no service)
- `FlightService` now runs whenever ANY of these holds: upload queue non-empty (or worker busy), recording, aircraft linked, armed
  (`AppLifecycle.serviceNeeded`, tested). It stops when all are idle. The upload worker is started by / runs under it
  (`Uploads.kick` starts the service; the service kicks the worker and re-kicks a blocked queue every ~60 s while up).
- Foreground-service types: `connectedDevice` for flight, `dataSync` for uploads (manifest `connectedDevice|dataSync` +
  FOREGROUND_SERVICE_DATA_SYNC; re-declared when the state flips). targetSdk is 33, so the Android 14 type rules are not enforced
  yet, but the types are already right. Wake lock while flying, armed, recording or uploading.
- Notification: "Uploading n files" (title "Drone Relay is uploading") when only uploading; flight status otherwise (+ "uploading n files").
- One-time prompt (first launch) to exempt the app from battery optimisation (REQUEST_IGNORE_BATTERY_OPTIMIZATIONS), and a Settings row
  "Battery: unrestricted (needed for background flight/uploads)" / "Battery: RESTRICTED - tap ..." that opens the system page.
  Samsung's own "Sleeping apps / Deep sleeping apps" list is separate: Ryan should make sure Drone Relay is not on it.
- JobScheduler fallback kept. Tests: 332, 0 failures (AppLifecycleTest +3: service-needed truth table, service types, notification text).
- APK `apks/DroneRelay-0.13.20-field.apk`.

# 0.13.19-field

## What 0.13.19-field changed (on top of 0.13.18-field, described below)
1. **Altitude.** Arm at >= 1.5 m (was 2 m). Release only below **1.0 m sustained 0.5 s** (baro noise / a dip at Ryan's 2-2.8 m hover no
   longer releases; NaN altitude still releases at once). Route waypoints are only lifted when below **1.5 m** (2-3 m routes fly as drawn).
   Hover = zero velocity: the Mini holds the height it had.
2. **One persistent upload queue** (`UploadQueue` + `Uploads`, process-wide, not the Activity, not a recording) for flight logs AND frames.
   Queue state is the disk: a file is queued until the sink answered 200, recorded in a manifest (`flights/.uploaded_logs`,
   `frames/<flight>/.uploaded`). Survives app switches, new recordings (which only ADD files), process death and reboots. Logs first,
   then frames oldest flight first; the file being recorded is skipped; files added during a run go up in the same run. Retry 1 s / 4 s per
   file, then the run stops and a **JobScheduler** job (platform API, no WorkManager dependency; network constraint per the toggle,
   30 s .. 8 min backoff) resumes it, also after the app is closed. Nothing is ever deleted (`deletable()` is true only for confirmed files).
   Progress: "upload queue: n files left" at most every 10 s. Sink unchanged (`tools/logsink.py` POST /file just rewrites the same bytes,
   so re-sends are harmless; files uploaded by older builds have no manifest and are re-sent once). Today's 937 + 1,927 unsent frames
   go up on the next start.
   **Settings "Upload frames on mobile data": default ON** (Ryan OK); turn it off for Wi-Fi only. Logs always use any network.
3. **Map -> Check / hold-to-fly** on the real aircraft is gone: the Check tile reads "Autopilot" and opens the same one-tap chooser.
4. **Off-screen = keep going (Ryan's rule).** Lifecycle paths changed:
   | Path | Before | Now |
   |---|---|---|
   | App launch / aircraft linked | service only when flying + backgrounded | `FlightService.start` as soon as the aircraft link exists (persistent notification with STOP) |
   | `onPause` (app switch) | auto-recording stopped ("app backgrounded"), PC link `stopAll`, Follow/Scan/Policy -> Hold | nothing stops: same recording file, PC link keeps its own 1 s watchdog, current mode keeps flying, service started |
   | Preview surface destroyed | decoder lost its surface -> frames + vision stopped | decoder moved to an offscreen `SurfaceTexture` (`DjiLink.useOffscreenSurface`); YUV callback keeps feeding recording, vision, depth; preview surface reattaches on return |
   | `onResume` | `FlightService.end` | UI reattaches to the running pilot/recorder/links (same Activity instance): no restart, no re-arm |
   | FlightService | wake lock always, ended when nothing flies | runs while linked / flying / recording; wake lock only while flying or recording |
   | Swipe away (`onTaskRemoved`) | nothing | zero velocity + release (aircraft hovers), recording closed, uploads kicked (queue is on disk) |
   | `onDestroy` | stops everything | unchanged: a real stop (only happens on swipe-away/finish; Android does not destroy it on a plain app switch) |
   Real stops are only: STOP (screen, notification, volume keys on screen), stick takeover, the safety auto-releases, swipe-away/force stop.
   Pure decisions in `AppLifecycle` (tested).

## Tests + build (0.13.19-field)
`./build.sh :app:testDebugUnitTest`: **329 tests, 0 failures** (new: UploadQueueTest 10, AppLifecycleTest 7; RealFlightGateTest 67,
AutopilotProfileTest 26, RecorderFramesTest 3 updated). APK `apks/DroneRelay-0.13.19-field.apk` (versionCode 26111714, same as
0.13.18-field: Android accepts an equal versionCode as an update; sha256 bd98744b...).

---
# 0.13.18-field (base of this build)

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
battery >= 40 % (unknown = refuse); aircraft flying and >= 1.5 m up (0.13.19); valid GPS position; PC link not in control.

## Auto-release (gate closes, virtual stick released, aircraft hovers on its own GPS hold, remote has it)
| Trigger | Threshold |
|---|---|
| STOP (dock, volume keys, notification) | any |
| Remote stick moved | > 25 % deflection |
| Link loss | link down or telemetry older than 1 s |
| Battery | < 25 % (or unknown) |
| GPS satellites | < 8 |
| Altitude floor | < 1.0 m for 0.5 s (NaN: at once) - 0.13.19 |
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
Waypoint heights: RouteLimits clamp (1-30 m), then only waypoints below 1.5 m are lifted to 1.5 m (0.13.19).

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
