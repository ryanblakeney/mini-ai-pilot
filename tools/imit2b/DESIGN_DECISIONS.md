# IMIT-2b implementation spec (all design decisions FIXED — implement literally)

Repo/worktree: /home/ryan/projects/dji-relay/.worktrees/imit2b, branch `imit2b-shadow` (already checked out).
NEVER push. NEVER touch master. Commit small, on `imit2b-shadow`. Build/test: `./build.sh :app:testDebugUnitTest`
(flock'd, ~90 s). Baseline BEFORE your work: 446 tests, 0 failures, 2 skipped — must stay green + your new tests green.
student.onnx (seed2, 726 KB) is already at app/src/main/assets/models/student.onnx (gitignored dir — do NOT git-add it).

## What you build
The IMIT-2 student (imit2/run_seed2/student.onnx: input (1,465) float32 -> output (1,2) in -1..1, tanh included in graph)
runs IN THE APP next to the existing shadow planner, logs agreement, and a supervised gate decides whether its command
WOULD pass safety. Shadow only: no CommandSink is touched anywhere. Default OFF behind a settings flag.

Study first (READ before coding):
- app/src/main/java/com/ryan/dronerelay/live/ShadowPlanner.kt, LiveMapper.kt, LiveTestScene.kt, ShadowPlannerTest.kt, LiveMapperTest.kt
- pilot/src/main/java/com/ryan/dronerelay/pilot/plan/RyanSafeCheck.kt (SAFE-1 contract), backup fields in ShadowDecision
- pilot/src/main/java/com/ryan/dronerelay/pilot/map/RollingGrid.kt + GridView.kt + VoxelKeys.kt (query/occupiedKeys semantics)
- app/src/main/java/com/ryan/dronerelay/Perception.kt and OrtPick.kt (ONNX Runtime Android pattern to copy for the loader)
- The settings UI + prefs pattern for the existing "World view" toggle (search Settings/Preferences in app/) — add your flag the same way.
- Training truth (source of the obs vector, DO NOT change): /home/ryan/.hermes/plans/fpv-vision/rl/twin/imit2/imitate2.py
  (class StudentView) and planner2.py (Planner.free_of, wrap, constants).

## Fixed facts
- Twin frame = NED (x=north, y=east), yaw radians clockwise from north == app RobotState.yawDeg (radians-ised). vel features un-normalised m/s.
- Twin constants: NR=45 cols, HFOV=67.0 deg, RMAX=8.0 m, NB=72 bins (5 deg), R_SAFE=1.05 m, T_MEM=10 s, stack=8, twin dt=0.5 s,
  cameras publish every 2 steps (1.0 s) from a frame 1 step old, YAW_RATE_MAX=0.5 rad/s at |a|=1, fwd speed = 0.35+0.65*a0 m/s (0..1).
- App shadow cycle = LiveMapper planEveryMs=500 -> 2 Hz == twin dt. Publish a student scan EVERY 2 plan cycles (1.0 s == twin publish period).
- Student ONNX layout (slot k=0 oldest): obs[k*48 .. +44]=clip(d,0,8)/8 per column; obs[k*48+45]=wrap(yawScan-yawNow)/pi;
  obs[k*48+46]=(cos*y(xS-x)+sin*(yS-y))/5; obs[k*48+47]=(-sin*(xS-x)+cos*(yS-y))/5; empty leading slots = [1.0]*45,[0,0,0].
  obs[384]=min(age,2)/2 (age = plan cycles since last publish, 1 or 2); obs[385]=min(gd/10,2); obs[386]=sin(gb); obs[387]=cos(gb)
  (gb = wrap(goalBearing - yaw)); obs[388]=vf=velN*cos+velE*sin; obs[389]=vr=-velN*sin+velE*cos (m/s);
  obs[390]=wrap(yaw-yawPrevRad)/0.5 (prev = pose at previous plan cycle, radians, wrapped); obs[391]=lastAct0; obs[392]=lastAct1;
  obs[393..464]= polar 72, index 0 = straight ahead, feature min(blockDist,6)/6 (clear -> 1.0).
  Goal = the shadow default goal: 25 m straight ahead at current height (identical to ShadowPlanner default; gd=25 -> feature 2.0, gb=0).
- Polar port (mirror planner2.Planner.free_of exactly): points = speckle-filtered occupied cell CENTRES from the live grid
  (grid.occupiedKeys(nowMs,1) via VoxelKeys, same vertical band +-0.5 m around drone down as ShadowPlanner.clearanceAhead),
  within 6 m of the drone. Each point (d,b) with b=atan2(e-dE, n-dN) blocks every bin whose centre b_i satisfies
  angularDiff(b_i,b)<=half, half=asin(min(1,R_SAFE/max(d,1e-3))); bin value=min over blockers of (d*cos(half) if d>R_SAFE else 0);
  default 99. Absolute bin centres b_i = -pi + i*(2pi/72). Rotate to body: k0 = round((yawRad+pi)/(2pi)*72) mod 72; body[i]=free[(i+k0) mod 72].
- 45-col scan from the live grid (the card: from what the live map produces, not new math): azimuth psi_k = yawRad - HFOV/2 + k*HFOV/44;
  march d=0.1..8.0 m step 0.05 m from (n,e); hit = any occupied key (same occupiedKeys(nowMs,1) set + vertical band) at
  cell idx(n+d*cos(psi), e+d*sin(psi)); nearest hit d -> clip(d,0,8)/8; no hit -> 1.0 (twin: reads 99 beyond RMAX). UNKNOWN cells
  read FREE/far here on purpose == twin semantics (the memory map only ever had confirmed hits); safety is the gate's job, not the scan's.
  Build the key set once per cycle (HashSet<Long>), reuse for scan+polar (budget: both < 5 ms on JVM).
- Action -> VelCmd: fwd_mps = 0.35f+0.65f*clamp(a0,-1,1); right=0; down=0; yawRate_dps = round(clamp(a1,-1,1)*0.5*180/pi * 10)/10.
  Student can never command lateral/vertical. lastAct = the student's previous PROPOSAL every plan cycle (zero initially).

## Files to create (package com.ryan.dronerelay.live unless noted)
1. StudentScan.kt — grid -> 45-col scan + polar 72 (pure; takes GridView, pose(n,e,down,yawRad), nowMs; returns FloatArray(45)/FloatArray(72)).
2. StudentViewObs.kt — the 8-frame stack + 9 features + polar: mirrors StudentView.publish()/obs(). API:
   `class StudentViewObs { fun publish(scan45, yawRad, n, e); fun build(s: RobotState, goalN, goalE, yawPrevRad, lastAct01: FloatArray?): FloatArray(465) ; var age }`
   with fixed OBS_DIM=465 and named index constants for the mapping doc.
3. StudentInfer.kt — `fun interface StudentInfer { fun infer(obs: FloatArray): FloatArray }` + Android impl StudentNet.kt
   (copy the ONNX Runtime asset-loading pattern from Perception.kt; asset "models/student.onnx"; missing file -> available=false, no crash).
4. StudentGate.kt — pure supervisor gate:
   `data class GateResult(val accepted: Boolean, val reason: String, val cmd: VelCmd)`   // cmd = student cmd if accepted else fallback
   `class StudentGate(private val safeCheck: BackupChecker = RyanSafeCheck()) {
      fun decide(student: VelCmd, s: RobotState, grid: GridView, nowMs: Long, plannerBackupSafe: Boolean,
                 stopActive: Boolean, plannerCmd: VelCmd): GateResult }`
   Check order (first failing vetoes, fallback = plannerCmd): 1) stopActive -> "stop-active" (STOP ALWAYS wins);
   2) !plannerBackupSafe -> "planner-no-safe-backup"; 3) RyanSafeCheck.backupSafe(grid, s.north,east,down, world student vel N/E, 0, nowMs)
   false -> "student-stop-line"; 4) clearanceAhead-style check: studentSpeed = hypot(student.fwd,0); d = stopDistance(max(speedNow,studentSpeed));
   nearest occupied along heading (reuse a helper; same corridor rule as ShadowPlanner.clearanceAhead, max 40 m) <= d + 1.0 -> "clearance".
   Clamp bounds asserted before return: fwd in [0,1], |yawRate|<=30.
5. StudentShadowLog.kt — record + JSON lines. Per gated cycle: {"k":"su","t":..,"a0":..,"a1":..,"fwd":..,"yaw":..,"ok":bool,"why":"..",
   "pl_fwd":..,"pl_yaw":..,"agree":bool,"ms":float}  (ms = student infer ms). Agreement: |student fwd - planner fwd|<=0.4 && |yaw dps diff|<=12
   (planner right/down ignored — document why). Summary every 20 gated cycles: {"k":"sx","n":..,"agree":..,"pct":..}.
6. LiveMapper.kt edit — optional ctor param `studentInfer: StudentInfer? = null` + flag read from a var `var studentEnabled` set by the app layer;
   in the plan block after `shadow.step` when studentEnabled && infer!=null: publish/age bookkeeping, build obs, infer (time it),
   gate against d(ShadowDecision) (stopActive=false in shadow — no stop channel exists; keep the parameter), log lines; add `student: Long = 0` to StageMs and put student ms there.
   When infer==null && studentEnabled: log once {"k":"su","why":"model-unavailable"} and disable quietly.
7. Settings flag: add "Student pilot (shadow)" toggle, DEFAULT OFF, next to the World view toggle, same prefs pattern. Wire it to liveMapper.studentEnabled wherever the World view flag is wired (grep the prefs key).
8. tools/fetch_models.sh — add a line copying ~/.hermes/plans/fpv-vision/rl/twin/imit2/run_seed2/student.onnx to app/src/main/assets/models/ (cp -n style, mirror existing entries).
9. FIELD_BUILD_NOTES.md — short entry: IMIT-2b needs student.onnx in assets (gitignored, fetch_models.sh), APK from main checkout only.

## Golden parity test (OBS FIDELITY — the critical deliverable)
Generate a golden fixture with the REAL training code, then reproduce it in Kotlin:
- Write tools/imit2b/gen_golden.py (python, run with /home/ryan/.venvs/pilot/bin/python, run from imit2 dir via sys.path):
  build a FAKE env object (attributes _pos[3],_vel[3],_yaw,_wp[3],_rpy[3],_prev_rpy[3]) and a synthetic 20-cycle trajectory:
  straight motion at 0.5 m/s with a slow yaw ramp, one wall of "boxes" -> fake scan distances computed analytically per column
  (use planner2 wrap + HFOV/RMAX), feed StudentView.publish every 2nd cycle (scan angles = planner2 column angles for the capture yaw),
  call view.obs(env) each cycle (age handled as in imitate2.fly), last_act set after each "student action" (deterministic pseudo-values fine);
  dump JSON: per cycle {obs[465], pose...}. Save fixture under app/src/test/fixtures/student/ (or wherever JVM tests read files in this repo — check LiveReplayTest/TRK pattern for fixture dirs).
- New JVM test StudentObsParityTest: feed the SAME cycles (poses, scans, goals, last acts from the fixture JSON) into StudentViewObs and
  assert max abs diff < 1e-5 vs golden obs. This locks the mapping to the training code.

## JVM tests to add (all green, count them in your report)
- StudentScanTest: empty grid -> scan all 1.0 + polar all 1.0; one wall at known range -> expected columns < 1 near its bearing, polar bin expected;
  far cells (>8 m) ignored; vertical band respected.
- StudentObsParityTest (above).
- StudentGateTest: each veto reason once on a fixture grid (fixture grids: reuse pilot test FixtureGrids/PlanTestSupport patterns where possible);
  stop wins even when everything else safe; accepted path on open grid; fallback cmd == plannerCmd on veto.
- StudentShadowLogTest: agreement math (tolerance edges incl. planner lateral-only cmd counted agree on fwd/yaw only), "su"/"sx" JSON parseable, model-unavailable path.
- LiveMapperTest addition: studentEnabled=false changes nothing (existing tests still pass); enabled path with a fake StudentInfer returns su lines (no Android deps — inject the fun interface).

## Definition of done
`./build.sh :app:testDebugUnitTest` fully green; report baseline 446/0/2 + new total + new test file list; git log on imit2b-shadow
(one commit per piece, clean messages, no push); docs/IMIT2B_OBS_MAPPING.md written FROM the table above plus any code-level detail a maintainer
needs (feature -> obs index -> app source field -> formula), including the honest deviations section:
grid-cell walk vs twin analytic rays; unknown-cells-read-free (twin memory semantics); publish cadence 1.0 s == twin period;
phone Fold-7 ms NOT measured (phone with Ryan, INT-1 blocked) — measurement fields exist (su.ms + StageMs.student) for the INT-1 field run.
Do not modify pilot/ module sources or any existing test except adding the LiveMapper test case.
