# K-18 HANDOFF — Stage C: Android Drone Relay v2 pipeline (branch `wt/k18`)

The K-17 V2 follower pipeline now runs inside the Android relay: Mode.POLICY drives the learned
`follow_v2_policy.onnx` on real telemetry through the deterministic V2 supervisor, the frozen stop_v
shield and a hard kill switch, all covered by 40 JVM tests (`./build.sh :app:testDebugUnitTest --tests "com.ryan.dronerelay.K18*"`).

## Acceptance evidence (measured, not asserted-by-faith)

| Test | Result |
|---|---|
| `K18ObsParityTest.onnxParityJvmVsPython` — 64 real stacked dataset_v2 rows, desktop ORT on JVM vs python ORT 1.31.1 goldens | **PASS, max_abs = 4.86e-10** (bar was 2e-3; test asserts 1e-4). Model sha verified `e6f7cc380152480e8bde367a394884a16fb3fc459cc9c4f91a72db183289835b` |
| `K18ObsParityTest.frameStackZeroPadAndOrder` — stack_frames semantics | PASS |
| `K18ObsGoldenTest` — 12 hand-computed obs31 states incl. bin wrap edges, round-half-even binning, tss cap | PASS |
| `K18OccMapTest` — polar/prox goldens at 3 headings + ray_clear at 12 bearings vs python (`follow_pilot.py` called in the generator), stop_v edge table, TTL, capacity, freeAlong keep-out | PASS |
| `K18StopShieldTest` — 1 m/s into a 2 m wall scales to stop_v(2)=0.7301; never scales up; down/yaw untouched | PASS |
| `K18ClampTest` — adversarial negative-vx policy: fwd == 0 exits the chain, always | PASS |
| `K18GimbalSlewTest` — slew ≤ 75 deg/s, band [-90,0], 3.0/3.5 hysteresis + 0.5 s dwell with python fall-through, z law clip(1.5·(z_tgt−z)) | PASS |
| `K18KillSwitchTest` — every trigger at its exact boundary (301/300 ms, 15/16 %, 0.11/0.10 stick, −1 unknown never) | PASS |
| `K18DepthCloudTest` — wall 2 m ahead @ gimbal −10 heading north lands ~2 m N and BELOW camera (expected numbers independently computed in python) | PASS |
| `K18PilotV2Test` (Robolectric, real Pilot thread) — flies 40+ ticks: finite fwd≥0 cmds, shield bites, gimbal commanded, perf line; each kill trigger tears down via `stop("kill-switch: …")` | PASS |

Regression subset (Hud/Map render, HudState, FieldGuard, DriftGuard×2, SimGate, PcLink, Core, RouteBehavior, Scan, ReplayFixture): 82/82 green. All 7 render-derived screenshot diffs were reverted (test churn, not visual change).

## Files

New main: `OccMap.kt` `StopShield.kt` `FollowV2Obs.kt`(+`FrameStack`) `FollowSupervisorV2.kt` `FollowV2Policy.kt`(+`ActionPolicy`) `KillSwitch.kt` `FollowV2Behavior.kt` `DepthCloudMapper.kt` (+`DepthCloudMath`).
Patched: `FlightLink.kt` (+`setGimbalPitch`), `DjiLink.kt` (SDK gimbal write), `SimLink.kt` (echo), `Perception.kt` (`depthCloudSink` + depth-thread feed), `Pilot.kt` (v2 dispatch, kill switch at tick top, `noteFrameMs`/`noteRc`/`armV2Pipeline`), `MainActivity.kt` (construction + plumbing).
Fixtures: `tools/k18_gen_fixtures.py` + `app/src/test/resources/k18/{parity_rows.csv,k18_meta.json,occ_cloud.csv,occ_expected.csv,follow_v2_policy.onnx}` (seed 20261130, committed).
Tests: `app/src/test/java/com/ryan/dronerelay/K18*.kt` (9 files incl. `K18TestKit.kt` desktop-ORT reflection harness).

Commits (oldest first): `d522cbd` `c570e4c` `ac267bb` `652cfea` `e0f74f7` `9c1703e` `0bbd209`. versionCode rule (date-hour +1) and versionName 0.14.0 untouched.

## DEVIATIONS & wiring gaps (read before flying)

1. **FOV divergence (biggest known fidelity gap).** The python camera model is the 67.1° phone-crop (f=338.4 px @448×252); the app camera constant is HFOV 72° (CameraMotion), so walker bearing offsets and depth fx differ ~7 %. Not fixable inside the card without touching camera calibration — measure real FOV and align both.
2. **Metric depth is an approximation.** DepthAnything V2 gives relative disparity; `DepthCloudMapper` linearly remaps the EMA lo/hi span onto [0.3 m, 6 m]. Wrong scale biases the shield early/late but never fabricates clearance (unseen stays unknown, keep-out still applies). Calibrate with a known-distance test wall before trusting stop distances on the real bird.
3. **OccMap treats every stored point as confirmed**; the python map required conf≥2 (seen twice). TTL 30 s is the forgetting mechanism. Fixture clouds set conf=2 in python so goldens match.
4. **`freeAlong` = (clear − 0.764) ≥ dist** — the card's frozen, documented choice (space free only to what the camera confirmed minus keep-out).
5. **Gimbal write is async.** `DjiLink.setGimbalPitch` returns true = command ISSUED (absolute-angle rotation); confirmation arrives via `Telemetry.gimbalPitch`. Needs on-aircraft verification that the shipped Mavic Mini responds to the SDK gimbal write at all — if not, log shows repeated issued-true with stale read-back.
6. **Depth pitch sign** (nose-down ⇒ rays rotate down, centre pixel @ −10° lands down+0.17·L) is derived from the frozen cam_to_body + Ry convention and pinned by `K18DepthCloudTest`, but not yet verified on-device — first flight: check OccMap points land on visible obstacles (log `v2 pipeline: occ pts …`).
7. **RC kill vs existing stick behavior**: kill fires at |stick| > 0.10 first (stricter than the older 0.25 engaged-stop behavior, which remains but is now mostly preempted). Stick readings older than 1 s are forgotten (SimLink/aircraft that never emit sticks keep flying).
8. **OccMap is home-anchored** — re-setting home without a re-engage leaves the cloud in the old frame (engage/mode-entry resets it).
9. **Desktop ORT 1.20 Java has no `NamedOnnxValue`** (API removed post-1.17); the test seam uses `OrtSession.Result.get` + `OnnxValue.getValue` by reflection — same reason both onnxruntime jars are reflection-only (duplicate `ai.onnxruntime` classes with the android artifact).
10. **Lost-person policy: tss > 20 s ⇒ behavior finished ⇒ Pilot drops to HOLD** (documented card choice; obs tss caps at 10 s).
11. **Supervisor runs the state machine at the 250 ms policy tick only** (the DT contract cadence), not every 50 ms pilot tick — matches the twin's DT exactly.

## Perf lines
`FollowV2Behavior` exposes `lastInferMs`/`lastOccMs` and logs one `v2 pipeline: occ pts N, infer X ms, occ Y ms, state …` line every ~5 s of policy ticks (visible in the app log page; no HUD/UI changes).
