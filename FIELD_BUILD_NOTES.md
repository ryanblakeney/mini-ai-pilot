# Drone Relay 0.15.x-ms7 (shadow fuse — **NOT shipped as APK**)

Branch `ms7-scale-fuse` (worktree `.worktrees/ms7`) from `ms2-scale-capture` (0.15.0-scale). Local only, never pushed, **no APK built, versionName unchanged** — next APK only after the MS-2 flights.
Tests: `./build.sh :app:testDebugUnitTest` + `:pilot:test` — counts in the MS-7 RESULT note of the plan (all green; +14 new live-package tests).

## What it is (MS-7, shadow only)
The phone now keeps **three independent scale estimators** and cross-checks them every frame instead of trusting one pooled fit: GROUND pairs (only at gimbal **<= -15 deg** — a height scale is worthless at a shallow pitch), PARALLAX-2 pairs, and a ModelAnchor seam for a future metric-capable model (null on the phone today — the deployed DA-V2 is relative). Per source: `s_i = fit.zOf(dRef)` (metres claimed at the frame's median disparity). Fuse = median of the active `s_i`, keep sources agreeing within **15 % inclusive**, refit on the agreed sources' pooled pairs; **>= 2 active with nobody agreeing = UNSCALED** (MS-0 showed one metric claim alone can be scene-driven garbage: W1 anchor bias 0.341). Pure display + REC-1 — the grid/tracker/planner paths are unchanged and ShadowPlanner has zero diff.

## What changed
- `ScaleFuse.kt` (new): `SourceFit`, `ScaleDecision` + the new REC-1 **`k:"sf"` line** every processed frame: `{t, sg, sp, sm, s(chosen metres), chosen, agree, unscaled}` — every source's claim logged even when rejected.
- `LiveMapper.kt`: `TimedPairs` tags pairs by source ("ground"/"parallax"/"model"); new cfg `groundScaleMaxGimbalDeg = -15` (grid ground filter UNCHANGED — only the scale feed is gated); injectable `ModelAnchor` seam (claims capped 150/frame); per-frame per-source fits -> `ScaleFuse.fuse` -> pooled agreed-pairs refit -> the existing `ScaleTracker` (EMA + temporal gate) unchanged; `LiveUpdate.scaleDecision`.
- `WorldView.kt` top line: `scale: ground+parallax 21.4 m`, or on conflict `UNSCALED (gnd 21.3 m ≠ par 6.9 m)` — every claim shown, pure display.
- Tests (+14): `ScaleFuseTest` (single source, 3-source majority vs a model outlier, two disagreeing = UNSCALED, inclusive 15 % boundary, invalid fit inactive, dRef) and `LiveMapperScaleFuseTest` (gimbal 0 gates ground out of scale but pairs still count, gimbal -20 -> chosen "ground", injected fake metric anchor: truthful claim becomes the chosen source, 3x-wrong claim rejected by the majority, sf JSON shape on the wire). `LiveMapperTest` scenes moved from gimbal -10 to -20 (the old scenes assert the pooled-fit behaviour the locked gate replaces).
- Root cause found while wiring the parallax fixture: ground is nearer than a wall while `dd/dn > alt/wallDist` — a metric wall fixture must only emit points where the wall is actually what the camera sees, else the fit gets ground disparity against wall distances.
- Fold-7 timing for the fuse stage is NOT measured here — it lands with the replay phase (JVM-on-sable numbers are labelled as such) and the APK after MS-2.

# Drone Relay 0.15.0-scale ("Scale capture" recording mode)

Branch `ms2-scale-capture` (worktree `.worktrees/ms2`) from `int1-shadow` (0.14.0-field). Local only, not pushed, not installed.
APK: `~/projects/dji-relay/apks/DroneRelay-0.15.0-scale.apk` (versionName `0.15.0-scale`).
Tests: `./build.sh :app:testDebugUnitTest` = **467 tests, 0 failures** (2 env-gated skips; +10 new). `:pilot:test` = 157 tests, 0 failures.

## What it is
A recording mode that captures what the depth-label work needs: ~10 Hz frames + telemetry with ultrasonic height and per-frame pose, gimbal presets, and an on-screen capture checklist.

## What changed
- **Rec frames is now a 3-state cycle** off -> REC-1 -> SCALE -> off (prefs `recframes` + new `recscale`; label "Rec frames: off / REC-1 / SCALE"). REC-1 behaviour stays byte-identical (200 ms gate, JPEG q80, 90 ms telemetry gate).
- **SCALE mode**: frames gate 100 ms (10 Hz target) + `Jpeg90Encoder` (960x540 q90); telemetry logs EVERY incoming FC-state sample (~7.6 Hz observed, the 90 ms gate is dropped in SCALE only). The Fold 7 decode rate caps frames below 10 Hz — **the app LOGS the real rate**: at stop the frames-summary event carries `frames <Hz> Hz tele <Hz> Hz` plus one onLog line (measured, never claimed).
- **k:'f' lines are v2 (additive)**: `us` (ultrasonic m or null), `usok`, `vp` (vision-positioning), `vts` (null: MSDK 4.18 exposes NO decoder frame timestamp — VideoDataListener/YuvDataCallback carry none; the decode wall-clock in `t` stays the honest stamp). Details in docs/REC1_FORMAT.md (v2 section). `Telemetry.visionPos` is now populated from `FlightControllerState.isVisionPositioningSensorBeingUsed` (the only vision source MSDK 4.18 exposes), fail-closed like the ultrasonic.
- **Gimbal preset buttons** "Gimbal 0°" / "Gimbal -20°" in the Settings panel. HARD SAFETY RULE: gimbal ONLY — `DjiLink.setGimbalPitch` (MSDK 4.18 `Gimbal.rotate`, ABSOLUTE_ANGLE `Rotation`; there is no GimbalManager in 4.18) is the only call, fired only by these buttons; no virtual sticks / speed / altitude / flight-control anywhere near it (autopilot/guard/RealFlightGate untouched). No aircraft link -> nothing sent, buttons say "(not linked)". Each press logs `e:"gimbal-preset"`.
- **On-screen capture checklist** (`SegmentCheck.kt`, pure + tested): editable segment name, DISTANCE since segment start (dt-capped velocity integration), SPEED, TILT (gimbal pitch), big "SEGMENT GOOD ✓" light. GOOD = >= 15 m in ONE straight run at 1..4 m/s (yaw within +/-10 deg of the run mean; wobble or speed excursion resets the run, breaks are counted). First GOOD fires `e:"segment-good" i:"<name> dist=.. avg_speed=.."`.
- Invariants kept: FlightService swap-survival, single quiet notification (NotifPolicy untouched), Uploads persistent queue, all autopilot/guard tests unchanged and green.

## Props-off check (before any flight with this build)
Settings > Display: tap "Rec frames" twice -> label must read SCALE. Tap "Gimbal 0°" without a link -> log line says not linked, nothing sent. FC-sim or a bench flight: the flight jsonl must show k:'f' lines with us/usok/vp/vts and a frames-summary ending in the measured rates.

# Drone Relay 0.14.0-field (INT-1 "shadow mode": the live 3-D map on the phone)

Branch `int1-shadow` (worktree `.worktrees/int1`) from `ns-n0-realflight` (0.13.23-field). Local only, not pushed, not installed.
**SHADOW ONLY: nothing in the live-map code has a command channel to the aircraft.** The real autopilot is exactly 0.13.23 (relative obstacle guard OFF by default).

## What it is
Ryan's end goal: build the 3-D world ON THE PHONE while the drone flies (monocular depth + parallax from the drone's own motion) so a later pilot can avoid obstacles in metres.
```
camera (offscreen decoder, any screen state) -> depth ONNX (relative, <= 4 Hz, own thread)
   + parallax grey frames (10 fps) + DJI velocity/pose + ultrasonic height
   -> metric scale (affine 1/z = a*disp + b, ground pairs + PARALLAX-2 pairs, Theil-Sen, smoothed) -> depth in metres
   -> RollingGrid (live config) -> speckle-filtered occupancy -> shadow planner (PLAN-3Da) -> World view + REC-1 lines
```
Runs under `FlightService` (`LiveMap.start/stop`), so it keeps running with the app off-screen. Toggles in Settings (> "3-D map"): "Live 3-D map" (default ON while the real aircraft is airborne) and "World view" (display only, default OFF).

## What was merged (each piece's tests stay green)
- `:pilot` Gradle module (PILOT-CORE / PLAN-3Da / PLAN-3D, from `wt/plan3d`): 147 tests green + 11 new. App depends on it (`implementation project(':pilot')`).
- PARALLAX-2 (`parallax2-spike`): estimator + fusion + fixtures; OpenCV 4.10 (arm64-v8a only) for the app, openpnp OpenCV for the JVM tests. APK grows ~+25 MB.
- MAP-1 (`map1-spike`): fixtures + the real-flight replay harness; the grid (VoxelKeys, CameraRays, RollingGrid) is the one in `:pilot`.
- REC-1 (already in the branch).

## The three problems from the real-flight run (MAP1_REAL_20261117.md), in order
a) **Horizon**: `GridConfig.live()` = 40 m ray cap (was 15), window +-40 m N/E and +-30 m up/down (was +-15 / +-5). Free space is carved only to 15 m; beyond that only the END cell is marked and only every second ray is cast (cost no longer grows with range). Far, unseen space stays UNKNOWN (never "free"). Default `GridConfig()` is unchanged (all old tests).
b) **Phantom cells**: (1) ground-plane filter: hits at/below `ground - (0.4 m + 0.04 m/m * range)` are ground, not obstacles (ground height from the ultrasonic when in use, else take-off level, logged); (2) a cell becomes occupied only after **2 hits from different frames within 1 s**; (3) range-aware **speckle filter** (an occupied cell needs a neighbour within ceil(range/5 m) cells, 1..8; far returns are sparse so the radius grows). Real obstacles are not removed by these in the synthetic tests; the replay numbers are below.
c) **Camera pitch** = the live **gimbal pitch** from telemetry (was a constant). Aircraft pitch/roll and the gimbal are both logged in every `st` line so the real relation can be checked (the gimbal read exactly 0.0 for the whole of today's flight; aircraft pitch 0-4 deg is NOT applied: unverified).

## Metric scale (the part most likely to be wrong in the field)
The phone model is RELATIVE (larger = closer, unknown scale AND shift). Inverse planar depth is fitted as `1/z = a*disp + b` from pairs with known truth: (1) GROUND pairs: rays that dip >= 8.6 deg meet flat ground at `height / sin(dip)` (height = `getUltrasonicHeightInMeters` when `isUltrasonicBeingUsed`, 0.1-8 m; otherwise, flagged "takeoff", the height above take-off up to 12 m: assumes a flat yard); (2) PARALLAX-2 points (metric from the DJI velocity integrated over a 0.7 s window; run ~1 Hz on its own thread against the depth frame at the START of the window). Robust Theil-Sen fit, residual gate 35 %, EMA smoothing, a single outlier fit is not believed, a fit older than 10 s expires. **No fit = no mapping** ("UNSCALED" on the World view, nothing written to the grid).
Video-vs-telemetry lag assumed 200 ms (pose is taken at frame arrival - 200 ms); not measured on this phone yet (NS-N0 yaw-step test).

## World view (Settings > World view, display only, 2 Hz Canvas)
Top-down heading-up occupancy (10/20/40 m rings, height colours, aircraft, planned path green, safe backup orange), side strip along the heading (ahead x height, metre ticks) and the readout "nearest: 12.3 m ahead  w 0.5  h 4.0 (top +0.8 m)", speed, stop distance, planner verdict.

## Shadow planner
PLAN-3Da (`PilotPlanner` + RYAN-A* + RYAN-SAFE, speed range up to 3 m/s) runs every 500 ms on the speckle-filtered live map, goal = 25 m ahead at the current height. It logs what it WOULD command (body-frame fwd/right/down/yaw), behaviour (CRUISE/LOOK/STUCK/ARRIVE), clearance ahead in metres (corridor 0.4 m + 3 % of range), stop distance = v*0.4 + v^2/(2*2), "would brake", backup-safe. A unit test asserts none of the live classes references a flight link/pilot/command sink.

## REC-1 additions (all in the flight file, so the upload queue carries them)
`k:"g"` grid snapshot every 2 s (speckle-filtered occupied cells within 40 m as flat cell indices n,e,d at 0.25 m, nearest 3000), `k:"st"` per-stage ms (+ occupied, ground-filtered, pending, pitch/roll/gimbal/yaw, pose lag), `k:"ps"` scale (a, b, n, residual, ground/parallax pair counts, unscaled flag, ground source), `k:"pr"` parallax run (points, pairs, ms), `k:"sp"` shadow decision; telemetry lines now carry `us` (ultrasonic m or null) and `usu`.

## Replay of today's flight (flight_20261117_143609, JVM on sable, NOT the Fold 7)
Command: `LIVE_REPLAY_DIR=~/dji-relay-logs/flights/flight_20261117_143609 ./build.sh :app:testDebugUnitTest --tests '*LiveReplayTest'` (env-gated; runs the phone's quantised DA-V2 ONNX on the JVM, the grey frames through PARALLAX-2, the scale fit, the live grid and the shadow planner). 507 depth frames at ~2 Hz over the whole recording (take-off, 5 autopilot routes, landing). Full text: `~/.hermes/plans/fpv-vision/INT1_REPLAY_20261117_full_summary.txt`.
- **ms per stage, JVM on sable, median / p95 (NOT the Fold 7):** depth model 102 / 120, scale fit 0 / 0, **grid update 3 / 4**, shadow planner 9 / 12 (every 500 ms), whole pipeline without the model 13 / 16. Synthetic worst case (60 frames, mixed near/far): grid median 2 ms, max 11 ms. The 20 ms grid budget has ~5x headroom on the JVM; the phone is typically 3-5x slower on this kind of code, so it is tight but not unreasonable. Not measured on the phone.
- **Scale (the weak point):** 506/507 frames got a fit, but ALL from the "ground at take-off level" fallback: this recording has no ultrasonic data (older build) and PARALLAX-2 returned **0 points in all 306 runs** (the routes are slow, 0.7 m/s waypoint speed, hover and yaw: little lateral baseline; also the recording is 5 fps vs 10 fps on the phone). The fit's slope `a` drifted from 0.077 at take-off to 0.03-0.05 later (residual only 2-18 %): the model output of the same yard changed relative to the "flat ground at take-off height" assumption, i.e. the scale is NOT stable under this assumption. Treat all metric numbers from this replay as unverified.
- **Horizon:** the farthest occupied cell was only 14.3 m from the flight path (the old run was capped at 15 m). The code now allows 40 m, but with this scale far surfaces map nearer than they are or are not persisted: **the 40 m reach is NOT demonstrated on real data yet.** It is demonstrated on the synthetic wall at 30 m (JVM test).
- **Phantom cells: NOT solved.** Occupied cells within 5 m of the flight path: 333, of them 292 at 1-6 m above take-off (the unfiltered MAP-1 replay: 351 / 30 within 3 m). The ground band, 2-hit persistence and speckle filters did not remove them. Either they are real (tree/hedge edges at the yard border within 5 m of some routes) or they are depth-scale error; this recording cannot tell. Needs ultrasonic + a surveyed object.
- **Shadow planner:** 506 decisions; behaviours STUCK 472, CRUISE 29, LOOK 5; WOULD BRAKE 0; "no safe backup" 472; median clearance ahead 9.7 m. STUCK on 93 % of cycles means the live map around the aircraft is too occupied/unknown for PLAN-3Da's known-free rule: another symptom of the same two problems (phantoms, scale). It is shadow only, so nothing flew on it.
- **Pitch/gimbal:** the gimbal read 0.0 throughout; aircraft pitch -0.3..2.7 deg, roll small. Both are now in every `st` line.


## Props-off, carry-by-hand test checklist (do this before any flight with this build)
1. Install; open the app; connect the Aircraft. Settings > "3-D map": Live 3-D map must read ON, World view off. Battery row should say unrestricted.
2. Props OFF. Remote on, aircraft on, GPS >= 10 sats if outdoors. Settings > World view: ON. The panel appears top-left; it says "no aircraft position yet" until GPS is good, then "UNSCALED".
3. Carry the aircraft by hand outdoors in a yard, camera forward, gimbal level or slightly down, walking ~1 m/s for 30 s, holding it ~1.5-2 m up. (The depth model only runs while the aircraft reports "flying", so hold the props-off aircraft the way you flew it, or turn on the FC simulator OFF and just look at whether "flying" shows: if it never shows flying, the live map will not start: tell me.)
4. Watch: "UNSCALED" should become "scale n=..." within ~10-20 s if the ultrasonic is in use (aircraft within ~5 m of the ground) or after a few parallax runs while walking. Occupied cells should appear as you approach a fence/tree/house; "nearest: ... m ahead" should roughly match a tape measure (note the error, do not trust it yet). Ground should NOT fill with cells. Check there is no wall of phantom cells within 5 m in an open yard.
5. Switch to another app for 20 s and back: the map and recording must continue (no new file), the notification stays.
6. Walk toward a wall: "WOULD BRAKE" should show when the wall is inside v*0.4 + v^2/4 + 1 m. The aircraft is not commanded either way.
7. Stop: Settings > Record flight file; after it uploads, the lab can replay the `g`/`st`/`ps`/`sp` lines. Log lines to look for (app.log): `[live] stages ms: depth .. scale .. grid .. plan .. total ..` every 5 s (the Fold 7 numbers we do not have yet), `[live] parallax: n points -> n scale pairs`.
8. Only after this passes props-off: nothing changes for flying; the autopilot behaves exactly as 0.13.23.


---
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
