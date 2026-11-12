# NAV1 design — map page, route planner, fly-the-plan (2026-11-11)

Branch `wt/nav1-map-page` on top of UI1 (`wt/ui-dji-fly-layout`). Target version 0.8.0.
Nothing here flies the real aircraft on its own; every flight path keeps the existing safety
guarantees (STOP, volume-key STOP, remote-stick override, link-loss hover, geofence, battery RTH).

## 1. Page structure

`MainActivity` root becomes a `FrameLayout` stacking **[FlyHud, MapPage]**. No `setContentView`
swap — the video surface and link stay alive while the map page is shown on top.
- New round **Map** button in the HUD top bar (left of the gear).
- Map page has a **Video** button top-left that returns to the HUD.
- The map page carries **its own big red STOP** bottom-centre (same style and always-visible rule
  as the HUD). The volume keys keep stopping the pilot from any page (`onKeyDown` unchanged).
- `onPause` stop-on-leave unchanged: leaving the app (any page) releases the aircraft.

## 2. Map library: osmdroid (decision, and why)

- **osmdroid-android 6.1.18** (Apache-2.0, pure Android views, no API keys, works with AGP 8.2 /
  minSdk 26). MapLibre was rejected: bigger native footprint for the same tiles.
- Tiles: **OpenStreetMap standard raster tiles** only. Per tile-usage policy the app sets an
  explicit User-Agent (`DroneRelay/0.8 (personal non-commercial research app)`) and enables
  osmdroid's disk tile cache. No paid tile APIs.
- **Satellite: no.** There is no free, licence-clean global satellite source we may legally ship in
  an app; say so plainly to Ryan instead of quietly bending a provider's terms.
- **Offline for the field**: "Save area offline" downloads the visible bbox (zoom 13..16, hard cap
  900 tiles, warn near cap) into an **MBTiles** (SQLite) file in `filesDir/offline.mbtiles`;
  a toggle switches the tile source online ⇄ offline (MBTilesFileProvider). MBTiles was chosen
  over osmdroid's internal cache because the app can write it deterministically and a laptop can
  also pre-generate one for the field.

Map content: drone marker (rotated triangle, from telemetry `yaw`), home pin, geofence circle
(radius = live `pilot.fenceM`), planned route polyline with numbered waypoint markers (active leg
highlighted), and a blue track trail (last 300 telemetry fixes).

## 3. Route model (pure Kotlin, JVM-testable)

`RoutePlan.kt`:
- `Waypoint(lat, lon, heightM, speedMps, hoverSec, type)`; `type ∈ {NORMAL, HOVER, LANDING}`.
- Limits (single source of truth): height default 5 m, clamp 1..30 m (30 = `SafetyConfig.maxAltM`);
  speed clamp 0.3..1.0 m/s (matches the ±1 m/s the pilot and SafetyLayer allow); hover 0..120 s;
  max 30 waypoints; **arrival radius REACH_M = 2.5 m** + 1 m altitude band (honest: phone/aircraft
  GPS is metres-off; "reached" means within ~2–3 m, never use near people or obstacles).
- `RoutePlan.lengthM()`, `estTimeS()` shown live in the editor.
- JSON via org.json; `PlanStore(filesDir/plans)` saves/loads named plans **on the phone only**.
  The app never uploads plans, tracks, or telemetry anywhere (the only network peers are the
  laptop sim bridge and NTP-free LAN; no analytics).

## 4. Controller: plain proportional first (decision)

`RouteBehavior : Behavior` (same contract as `FollowBehavior`, runs inside the existing 20 Hz
`Pilot` loop, so `SafetyLayer` filters every command exactly as today):
- Waypoints are converted once at activation to home-relative N/E/up metres (same home point the
  SafetyLayer geofence uses, so fence math stays consistent).
- Per leg: `v_NED = dir(err) * min(kP * dist, wp.speedMps)`, kP = 0.3 m/s per m horizontally;
  vertical `vz = clamp(0.25 * (wp.up - alt), ±0.5)`. Yaw untouched (0 deg/s) — no fancy turning
  until it's needed. Converted body-frame via `Geo.nedToBody` like `PolicyBehavior`.
- On arrival → `DWELL` hover for `hoverSec` (a HOVER-type waypoint just dwells longer; the first
  hover point is an ordinary waypoint with hoverSec set) → next leg. Last waypoint: LANDING →
  behaviour reports `finishedLand` → Pilot stops the route and commands link `land()`; otherwise
  finished → hover (`Mode.HOLD`).
- `pause / resume / skip` are @Volatile flags read each tick (pause = propose ZERO, hover in place).
- The exported SAC policy can become a second steering back-end later (same interface); NOT now —
  the P controller is the safest first thing that flies a route, and TRL just failed the long-leg
  policy, so it is not flight-worthy anyway.

## 5. Pre-flight checklist (blocks activation)

`RoutePreflight.kt` (pure): returns ordered items (pass + blocking). Every check auto-computed:
at least 1 waypoint; telemetry present & fresh; GPS sats ≥ 10 (no true accuracy field exists in
telemetry — noted honestly); home point set; battery ≥ activation floor (pref, default 40 %, and
the existing in-flight RTH at 25 % still wins); every waypoint height ≤ 30 m; every waypoint
inside min(geofence, max-line-of-sight pref default 100 m) of home; ≤ 30 waypoints; plan not
already active with a stale link. Plus one **manual item that always requires a checkbox**:
"Airspace checked TODAY with B4UFLY / FAA UAS Find (Maxwell AFB Class D is nearby)". The Fly
button is disabled until every item is green and the checkbox is ticked.

## 6. Activation & runtime UI

- Button **ACTIVATE** does a two-step confirm: checklist dialog → hold-to-confirm button (1.2 s
  press) starts the plan. If not engaged, the normal engage confirm runs first (engage still
  asks before taking the sticks).
- While running: editor frozen, map shows progress, **Pause/Resume** and **Skip waypoint**
  buttons live; status line shows current leg.
- What always overrides the plan (existing code, untouched and still true): red STOP on either
  page, either volume key, remote-stick motion >0.25, telemetry loss > 1 s (hover + release),
  battery RTH from SafetyLayer, geofence/altitude/obstacle clamps.
- Low battery during a plan: SafetyLayer's RTH action wins (calls `returnHome`), as today.

## 7. Honesty notes (kept in the UI too)

- Waypoints are metres-accurate at best; reach tolerance 2.5 m; never fly routes near people,
  trees or buildings before Phase-4 depth/avoidance is wired in.
- The sim rehearsal (S8 / AirSim loopback through SimLink, which already carries lat/lon and
  body-frame velocity — no code change needed) is the required gate **before** any real flight;
  then props-off ground test; then a 2-waypoint low-height route outdoors with Ryan at the
  sticks. Every real-flight stage needs Ryan's explicit OK.

## 8. Build steps (each ends in a commit)

- A: `RoutePlan/PlanStore/RoutePreflight/RouteBehavior` + `Mode.ROUTE` Pilot wiring + JUnit.
- B: osmdroid dependency, `MapPage` view + page switching + drone/home/geofence/route/trail.
- C: plan editor (tap/drag/delete, per-waypoint editor, undo, save/load), checklist dialog,
  activate/hold-to-confirm, pause/skip UI.
- D: version 0.8.0, offline MBTiles save + toggle, full test suite + `./build.sh :app:assembleDebug`,
  Robolectric screenshots both fold sizes, this doc updated with what shipped.

Look-and-feel and any flight remain gated on Ryan's judgement.

## What shipped (0.8.0)

- **MapActions** (the map page's whole button surface): `video, stop, log, planChanged, check,
  activate, pauseToggle, skip`.
- **MapPage API**: `setPlan / setActiveLeg / setGeofenceM / setStatus / setRunning /
  showWpEditor / enterHoldToFly / exitHoldToFly / onTelemetry / resumeMap / pauseMap`
  (plus `setPausedUi` so the Pause/Resume label always mirrors the pilot's true state).
- **Pilot additions**: `startRoute`, `routePause / routeResume / routeSkip`,
  `routeIndex / routePaused / routeDwelling`, `Mode.ROUTE`. Route completion: last waypoint
  `LANDING` → the behaviour reports finished-land and the pilot commands link `land()`;
  anything else finishes into `Mode.HOLD`. **STOP behaviour unchanged** — it still wins from
  every page and every mode.
- **Prefs keys added**: `navMaxDistM` (line-of-sight gate, default 100 m, clamped 10..200) and
  `navBattMin` (activation battery floor, default 40 %). The in-flight RTH at 25 % still wins.
- **`RouteLimits` constants** are the single source of truth (heights, speeds, hover,
  max waypoints, `MIN_SATS`, `BATTERY_ACTIVATE_MIN`, `MAX_DIST_DEFAULT_M`).
- **Offline MBTiles (this step)**: "Save area" downloads the visible bbox at the current integer
  zoom (hard cap 900 tiles — over-cap areas become a deterministic strided subset and the log
  says how many were skipped) into `filesDir/offline.mbtiles`, 120 ms per tile with the policy
  User-Agent, progress every 50. "Offline: on/off" swaps the tile provider (MBTiles archive ⇄
  the online provider kept from init) and toggles `setUseDataConnection`; any swap failure logs
  and stays online. osmdroid 6.1.18 note: the library has **no** `MBTilesFileProvider` tile
  source (sample-app class); we use the supported `MBTilesFileArchive` on the provider's archive
  chain, which queries plain XYZ `tile_row` (no TMS flip) and ignores metadata.
- **Honesty, unchanged**: arrival tolerance is `REACH_M = 2.5` m — waypoints are metres-accurate
  at best; and the sim rehearsal gate stands exactly as written above: sim → props-off ground
  test → 2-waypoint low-height outdoor route with Ryan at the sticks, each stage needing
  Ryan's explicit OK.
