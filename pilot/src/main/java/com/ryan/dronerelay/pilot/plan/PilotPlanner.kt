package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.ports.Planner
import com.ryan.dronerelay.pilot.ports.RobotState
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * PLAN-3Da Layer-2 pilot: tick-order per cycle (locked, PLAN3DA_DECISIONS_20261116):
 *
 *   ARRIVE gate -> route (1 Hz) -> carrot -> generate 135 candidates -> HARD rules
 *   (collision on the precomputed inflated cell list; known-free through the commit slice)
 *   -> score & sort -> commit the top survivor that passes the backup gates -> command.
 *
 * Behaviour state machine (injected clock, never System.currentTimeMillis): CRUISE normally;
 * stall (nothing committed / ~zero committed speed) for lookTimeoutS -> LOOK (hover + yaw +15
 * deg/s to see); still stuck stuckTimeoutS after LOOK began -> STUCK. Any committed candidate
 * returns to CRUISE. PilotPlanner does NOT duplicate SafetyLayer slew limits and does NOT do
 * latency prediction — the caller pre-compensates its inputs.
 */
class PilotPlanner(
    val grid: GridView,
    private val cfg: PlanConfig,
    private val routePlanner: RoutePlanner,
    private val backup: BackupChecker,
    private val clock: () -> Long,
) : Planner {
    override val name: String get() = "pilot-planner-3da"

    private val lib = PrimitiveLibrary.shared(cfg)

    // ---- inter-cycle state (driven ONLY by the injected clock) ----
    internal var route: List<RoutePoint> = emptyList()   // internal for FIX 8 guard tests (read-only elsewhere)
    private var routeMs: Long = Long.MIN_VALUE
    private var behavior: Behavior = Behavior.CRUISE
    private var stallSinceMs: Long? = null
    private var lookSinceMs: Long? = null
    private var lastSpec: PrimitiveSpec? = null

    // ---- FIX 2 (t_bd5a3add smoke15 stall livelock): progress-based stall accounting ----
    // ANY commit used to clear the stall clock, so a LOOK yaw-scan that kept committing
    // lateral/sideways primitives reset the clock forever (live: 45 s of alternating left/
    // right slides, goal_d oscillating, LOOK/STUCK never fired). Now a commit only clears
    // the stall clock when it witnesses progress:
    //  - the first committed primitive of a fresh planner bootstraps (no reference exists yet);
    //  - goal clause: straight-line goal distance improved by >= STALL_PROGRESS_M below the
    //    snapshot taken at the last stall reset/arm, and the primitive is not lateral-dominant
    //    (a side slide that happens to graze the goal axis is NOT progress — explicit rule);
    //  - anchor clause: carrotAnchor is the first route waypoint further than CARROT_REACH_M
    //    from the pose (route.last() when the route end is nearer) and NEVER moves until the
    //    anchor is reached — the per-cycle carrot re-anchors with the drone on every replan,
    //    replan, so it cannot witness anything. Progress = the distance to that fixed anchor
    //    improved by >= STALL_PROGRESS_M below the snapshot. Reaching the anchor (within
    //    CARROT_REACH_M) is NOT progress by itself — on a dense coarse-lattice route a hover
    //    is already "at" an anchor and oscillation would fake progress forever (smoke16 seed
    //    5001: reached-only oscillation); it only re-arms the anchor to the next waypoint
    //    when a genuine improvement reset occurs. A legitimate detour (the wallFront
    //    sidestep around a wall) increases the goal distance yet walks waypoint-by-waypoint
    //    into its fixed anchor, so detours keep counting as progress, while oscillation
    //    around one spot never closes 0.3 m on the fixed references (live slides are well
    //    below the threshold).
    // Snapshots refresh at every progress reset AND when a no-progress commit in an un-armed
    // cycle opens the window (the arm-snapshot keeps a pose jump — e.g. a test fixture
    // teleporting between phases — from being condemned by a stale reference from the old
    // pose). Non-progress commits keep the stall clock AGING (LOOK/STUCK fire by the same
    // timeouts); once behavior is STUCK a non-progress commit is vetoed outright — the hover
    // output is honest and the eval verdict (stuck_12s) can close the run instead of letting
    // the oscillation burn the flight budget.
    private var stallRefGoalM = Float.MAX_VALUE
    private var stallRefAnchorM = Float.MAX_VALUE
    private var hasStallRefs = false
    private var carrotAnchor: RoutePoint? = null

    // ---- FIX 8 (t_bd5a3add smoke23 seed5000/5001 spawn oscillation): escape anti-oscillation ----
    // The offline replay of smoke23_s5000 (Plan3dSpawnReplayProbeTest) proved the freeze mode:
    // an A* route to the goal EXISTS at the spawn pose (19 points, first leg NE) and the pose
    // itself is outside every envelope — but during the LOOK yaw-scan every no-progress escape
    // commit's BODY direction maps to a different WORLD bearing as the yaw sweeps, so the
    // escapes alternate around the compass (live: #4 -> #1 -> #64 -> #82, net travel ~0.5 m in
    // 37 s) and mutually cancel: "committable but no goal/carrot progress" until the stuck-veto.
    // Rule (bounded, time-boxed): once a no-progress escape commit is made, an OPPOSITE escape
    // (> 90 deg apart in WORLD endpoint bearing) is NOT accepted for the next
    // ESCAPE_REVERSE_GUARD_S, UNLESS it strictly improves the goal distance below the previous
    // escape commit's endpoint AND does not retrace the previous escape (endpoint back inside
    // ESCAPE_RETRACE_M of its start). Escapes when the route is EMPTY (true dead end) are NOT
    // guarded (dead-end fixtures stay byte-identical, same carve-out as the FIX 4 corridor);
    // progressed commits are never guarded. Rejections count into rejAltern (diag).
    // internal (not private) so the pinned rule tests can seed the state directly.
    internal var lastEscapeStart: RoutePoint? = null
    internal var lastEscapeBrgDeg = Double.NaN
    internal var lastEscapeEndGoalM = Float.MAX_VALUE
    internal var lastEscapeMs = Long.MIN_VALUE
    /** FIX 8: escape commits rejected by the anti-oscillation rule on the last cycle (diag). */
    var rejAltern = 0

    // ---- DIAG (eval instrumentation only, semantics untouched): rejections on the last cycle ----
    var rejCollide = 0; var rejFree = 0; var rejBackup = 0; var rejSpeed = 0
    /** Round 6: survivors rejected by the crash-contact envelope gate on the last cycle. */
    var rejContact = 0
    /** FIX 3: survivors rejected by the hostile-fog veto (fog touching known obstacles) on the last cycle. */
    var rejFog = 0
    /** FIX 4: no-progress survivors rejected by the route-corridor gate (route exists, escape aimed off-corridor) on the last cycle. */
    var rejCorridor = 0
    /** FIX 14: survivors rejected by the blind-band veto (UNKNOWN beyond ±0.75 m of the pose altitude) on the last cycle. */
    var rejBand = 0
    /**
     * FIX 17 (cfg.thinPoseEscape): thin-arm samples that PASSED only via the pose-inside-thin-
     * envelope non-approach escape on the last cycle (0 outside escape mode). Reported as the
     * additive ` thin_esc=#` diag suffix on the planner tag; the existing rej= decode is unchanged.
     */
    var thinEscPasses = 0
    /** Commit point of the first backup-rejected candidate of the last cycle (null: none). */
    var lastBackupFailPC: RoutePoint? = null
    /** spec (fwd/right/down) of that candidate, for the eval diag line. */
    var lastBackupFailSpec = ""

    override fun plan(state: RobotState, goalNorth: Float, goalEast: Float, goalDown: Float): VelCmd =
        planDetailed(state, goalNorth, goalEast, goalDown, clock()).cmd

    /** The full-cycle entry point the caller uses when it wants PlanOutput (logging, behaviour). */
    fun planDetailed(state: RobotState, goalN: Float, goalE: Float, goalD: Float, nowMs: Long): PlanOutput {
        // FIX 10: fresh envelope cycle caches per plan cycle (grid may have mutated since the
        // last cycle without the injected clock advancing — see CrashEnvelope.invalidateMemo).
        CrashEnvelope.invalidateMemo()
        ThinBlobClearance.invalidateMemo()
        val current = RoutePoint(state.north, state.east, state.down)

        // (a) ARRIVE gate first.
        if (hypot((goalN - state.north).toDouble(), (goalE - state.east).toDouble()) <= cfg.arriveGateM) {
            behavior = Behavior.ARRIVE
            stallSinceMs = null; lookSinceMs = null
            stallRefGoalM = Float.MAX_VALUE; stallRefAnchorM = Float.MAX_VALUE; carrotAnchor = null
            hasStallRefs = false
            return PlanOutput(VelCmd.ZERO, Behavior.ARRIVE, null, null, emptyList(), "arrive: goal inside gate")
        }

        // (b) route at most 1 Hz; carrot walks the polyline as carrotAlong does (the StraightLine
        //     placeholder returns only [goal], in which case the carrot is simply the goal).
        if (routeMs == Long.MIN_VALUE || nowMs - routeMs >= 1000L || route.isEmpty()) {
            // FIX 14 (t_bd5a3add eval_full2): route side of the shared blind-band rule — band fog
            // (UNKNOWN beyond ±BlindBandVeto.BAND_HALF_M of the CURRENT pose altitude, provably
            // invisible to the pitch-0 camera) is impassable to the route search. Same sharing
            // pattern as FIX 7b (one rule, the commit gate + the search): a per-cycle GridView view
            // reports band fog as blocked to the consumer, and the goal point — the ONE waypoint
            // RyanAstar reconstructs off the pose plane (goal cell forced passable) — has its down
            // pulled to the band edge when its own cell is blind fog, so routes never end (nor the
            // carrot reach) into fog the commit gate eternally vetoes. OFF (or envelope off) = the
            // untouched call, byte-identical frozen behaviour.
            val blindOn = cfg.blindBandVeto && cfg.crashContactM > 0f
            route = if (blindOn) {
                routePlanner.route(
                    BlindBandGrid(grid, state.down), state, goalN, goalE,
                    BlindBandVeto.routeGoalDown(grid, state.down, goalN, goalE, goalD, nowMs), nowMs,
                )
            } else {
                routePlanner.route(grid, state, goalN, goalE, goalD, nowMs)
            }
            routeMs = nowMs
        }
        val carrot = carrotAlong(route, current, cfg.carrotM)
        // FIX 2: arm the world-fixed route anchor whenever none is set (first cycle, or the
        // route was empty before) so even a lateral first commit has a detour witness. When
        // the route is empty there is no witness: the goal clause alone decides progress.
        if (carrotAnchor == null) {
            carrotAnchor = if (route.isNotEmpty()) nextAnchor(route, current) else null
        }
        val distAnchorNow = if (carrotAnchor != null) horizDist(current, carrotAnchor!!) else Float.MAX_VALUE
        val distGoalNow = hypot((goalN - state.north).toDouble(), (goalE - state.east).toDouble()).toFloat()

        // (c) generate candidates from the TRUE yaw (cells come from the rounded 15 deg bin).
        val cands = lib.forYaw(state.yawDeg, current)
        val commitIdx = (cfg.commitSliceS / cfg.dtS).toInt()          // sample at 0.5 s
        val stallEps = 0.05f

        // (d) HARD rules + (e) score survivors.
        val startCentre = cellCentre(state.north, state.east, state.down)
        rejCollide = 0; rejFree = 0
        // FIX 11a: hoisted grace constants (per-cycle, not per-candidate).
        val graceOn = cfg.firstSlicePoseGrace
        val graceSq = FIRST_SLICE_POSE_GRACE * FIRST_SLICE_POSE_GRACE
        // FIX 12: backup-corridor pose grace switch (per-cycle; OFF = byte-identical frozen path).
        val backupGraceOn = cfg.backupPoseGrace
        // FIX 12 eligibility probe: the grace exists ONLY for the fog ring MAP-1 can never paint
        // (camera 0.30 m ahead + min-ray shadow keeps ~0.5 m around the pose UNKNOWN forever). It
        // must NOT grace merely-unpainted fog (lookable space that may hide a real, unmapped pole
        // — the Plan3dRouteCorridorEscapeTest box_contact class). Evidence: sample the ring at
        // radius POSE_BACKUP_GRACE-0.05; a majority-UNKNOWN ring is blind fog by construction.
        val poseRingFog = backupGraceOn && poseRingIsBlindFog(state.north, state.east, state.down, nowMs)
        // FIX 15 (cfg.backupPerSampleGrace): the same per-sample UNKNOWN-only grace WITHOUT the
        // ring-majority eligibility, at any pose — mid-route mixed-paint edges (smoke27 class B1).
        val perSampleGraceOn = cfg.backupPerSampleGrace
        // FIX 17 (cfg.thinPoseEscape, envelope-live only): pose-inside-thin-envelope NON-APPROACH
        // escape mode for THIS cycle — the 5020/5030 permanent-stall class: the pose sits inside
        // the ThinBlobClearance smear envelope, so every candidate violates the thin arm at
        // worldPoints[0] and the frozen rule stalls forever (see PlanConfig.thinPoseEscape).
        // Escape ON iff !pointClear(pose); poseThinSq = the pose's own squared distance to the
        // nearest thin cell VOLUME (the non-approach floor). Outside escape mode the thin arm
        // below is EXACTLY the pre-existing per-sample pointClear (byte-identical).
        val thinEscMode = cfg.thinPoseEscape && cfg.thinBlobClearance && cfg.crashContactM > 0f &&
            !ThinBlobClearance.pointClear(grid, state.north, state.east, state.down, cfg.crashContactM, nowMs, cfg.cell)
        val poseThinSq = if (thinEscMode)
            ThinBlobClearance.minThinDistanceSqToThin(grid, state.north, state.east, state.down, cfg.crashContactM, nowMs, cfg.cell)
        else Float.MAX_VALUE
        thinEscPasses = 0
        // A cell-list OCC hit within pathMargin of the START CELL CENTRE cannot veto motion:
        // that inflation bubble is centered where the drone already provably flies, and every
        // primitive's list contains it — so a pose whose centre sits exactly on the (inclusive)
        // 0.5 m margin of a wall cell rejected all 135 candidates in EVERY yaw bin: no commit,
        // LOOK useless, STUCK (fixture wallFront corner (1.065, 3.30): wall-cell centre exactly
        // 0.50 m east of the start centre; live seed 5000 froze at 45/0/0/0 rejects at its wall).
        // Such candidates instead pass a stricter per-sample check: every future world point must
        // itself lie outside OCC cells (no inflation — the drone's own clearance is the exception,
        // everything down-path along is not), which keeps thin-wall punch-through rejected.
        val nearEps = cfg.pathMargin * cfg.pathMargin + 1e-6f
        val scored = ArrayList<Pair<PrimitiveCandidate, Float>>(cands.size)
        for (c in cands) {
            var hit = false
            var nearHit = false
            var x = 0
            while (x < c.cells.size) {
                val di = c.cells[x]; val dj = c.cells[x + 1]; val dk = c.cells[x + 2]
                val dn = startCentre[0] + di * cfg.cell
                val de = startCentre[1] + dj * cfg.cell
                val dd = startCentre[2] + dk * cfg.cell
                if (grid.query(dn, de, dd, nowMs) == CellState.OCCUPIED) {
                    val zn = di * cfg.cell; val ze = dj * cfg.cell; val zd = dk * cfg.cell
                    if (zn * zn + ze * ze + zd * zd > nearEps) { hit = true; break }
                    nearHit = true
                }
                x += 3
            }
            if (hit) { rejCollide++; continue }
            if (nearHit) {
                // Round-6 backstop strengthening: past the commit slice every sample must keep
                // BUBBLE_MIN_CLEAR_M (0.3 m) from OCC space (occupied cell VOLUMES) — the round-5
                // rule only required "outside OCC", which still let samples hug cell edges and
                // (through the bubble) whole committed paths graze OCC space below the twin's
                // contact margin. A sample INSIDE an OCC cell is caught too (gap 0 < 0.3), so the
                // thin-wall punch-through rejection of 91f0a12 is strictly preserved.
                for (i in commitIdx + 1 until c.worldPoints.size) {
                    val p = c.worldPoints[i]
                    if (!CrashEnvelope.pointClear(grid, p.north, p.east, p.down, BUBBLE_MIN_CLEAR_M, nowMs, cfg.cell)) {
                        rejCollide++
                        hit = true
                        break
                    }
                }
                if (hit) continue
            }
            // FIX 11a (cfg.firstSlicePoseGrace, default ON): a first-slice cell passes if it is
            // NOT occupied AND (known-FREE OR within FIRST_SLICE_POSE_GRACE of the CURRENT pose).
            // The cells the drone is standing on may be UNKNOWN fog — MAP-1 cannot retrodict cells
            // inside minRay/pose shadow, so the frozen all-known-free rule starves a spawn-in-fog
            // planner forever (see PlanConfig.firstSlicePoseGrace for the full pinned rationale).
            // Grace is COMMIT-GATE ONLY: RyanSafeCheck/backup still demands known-FREE (UNKNOWN
            // stays unsafe for the braking corridor). OFF = byte-identical frozen semantics.
            var freeOk = true
            for (i in 0..min(commitIdx, c.worldPoints.size - 1)) {
                val p = c.worldPoints[i]
                val cs = grid.query(p.north, p.east, p.down, nowMs)
                if (cs == CellState.FREE) continue
                if (graceOn && cs != CellState.OCCUPIED) {
                    val dn = p.north - state.north; val de = p.east - state.east; val dd = p.down - state.down
                    if (dn * dn + de * de + dd * dd <= graceSq) continue
                }
                freeOk = false; break
            }
            if (!freeOk) { rejFree++; continue }
            val s = cfg.wProgress * progress(c.worldPoints, current, carrot) +
                cfg.wClearance * clearance(grid, c.worldPoints, state.yawDeg, nowMs) +
                cfg.wLookWhereYouFly * lookWhereYouFly(c.spec, grid, current, state.yawDeg, nowMs) +
                cfg.wSmoothness * smoothness(c.spec, lastSpec, cfg) +
                cfg.wInformation * information(grid, current, state.yawDeg, RoutePoint(goalN, goalE, goalD), nowMs) +
                cfg.wVisibility * visibility(grid, current, state.yawDeg, RoutePoint(goalN, goalE, goalD), nowMs)
            scored.add(c to s)
        }

        // sort: score desc; ties break to the SLOWER primitive, then the LOWER index (deterministic).
        scored.sortWith(Comparator { a, b ->
            val c = b.second.compareTo(a.second)
            if (c != 0) return@Comparator c
            val s = speed(a.first.spec).compareTo(speed(b.first.spec))
            if (s != 0) return@Comparator s
            a.first.index.compareTo(b.first.index)
        })

        val loggedCandidates = scored.take(cfg.maxCandidates).map { cap(it.first.worldPoints) }

        // (f) commit the top survivor that the backup layer signs off on.
        rejBackup = 0; rejSpeed = 0; rejContact = 0; rejFog = 0; rejCorridor = 0; rejAltern = 0; rejBand = 0; lastBackupFailPC = null; lastBackupFailSpec = ""
        var envelopeChecks = 0
        var stuckVeto = false
        for ((c, _) in scored) {
            val p0 = c.worldPoints[0]
            val pc = c.worldPoints[commitIdx]
            // world velocity sampled over the commit slice (average) — same number gates and commands.
            val vnRaw = (pc.north - p0.north) / cfg.commitSliceS
            val veRaw = (pc.east - p0.east) / cfg.commitSliceS
            val vD = (pc.down - p0.down) / cfg.commitSliceS
            // A zero-motion candidate (pure hover or yaw-only) is NOT a motion decision. Committing
            // it used to mask the stall: live seed 5000 committed "primitive#13 v=0.00" every cycle
            // at a wall-front (tag stayed "cruise", LOOK never actually yaw-scanned, verdict was
            // stuck_12s with free sides), and the hover's constant baseline score (progress 0,
            // look-where-you-fly 1, smoothness 1 vs itself) beat every negative/near-zero-progress
            // sidestep that a detour route demands. Hover + yaw-scan + STUCK belong exclusively to
            // the no-committable branch below, which also drives the behaviour state machine.
            if (hypot(vnRaw.toDouble(), veRaw.toDouble()) <= stallEps) continue
            // FIX 11b (twin-actuation floor): the Blocks twin attenuates/ignores sub-0.35 m/s
            // lateral commands, and the constant-accel ramp means a v=0.4 primitive only commits
            // hypot ~0.33 m/s averaged over the 0.5 s slice — the twin barely moves for exactly the
            // slow escape commands the spawn-freeze class depends on. When cfg.commitSpeedFloorMps
            // > 0, the COMMITTED command of a motion candidate is raised ALONG its own direction to
            // at least that floor (direction untouched; worst scale with the locked library is
            // 0.4/0.33 = 1.21x; zero-motion candidates are never floored — backup-stop semantics
            // preserved). The floor is applied to the OUTPUT, after the gates: the gates certify at
            // the primitive's native slice velocity and stopping rule — flooring BEFORE the gates
            // was measured (this FIX, replay) to explode backup rejections 6k -> 26k on the fog
            // map (the +25 % braking line crosses the fog frontier around every OCC blob) and keep
            // the spawn frozen. The command gap the twin sees is 0.07 m/s -> ~4 cm of stop distance,
            // absorbed 16x by the 0.65 crash envelope; honest limitation stated here, not hidden.
            // Default 0 = OFF keeps :pilot frozen fixtures byte-identical; the runner sets 0.4.
            val floorMps = cfg.commitSpeedFloorMps
            val vH0 = hypot(vnRaw.toDouble(), veRaw.toDouble())
            val vScale = if (floorMps > 0f && vH0 <= floorMps.toDouble()) floorMps / vH0.toFloat() else 1f
            val vn = vnRaw; val ve = veRaw // gates + tag certify the native slice velocity below
            // ROUND-6 CRASH-CONTACT ENVELOPE GATE (cfg.crashContactM > 0; default 0 = gate off,
            // frozen suites byte-identical): reject before backup if ANY sampled world point of
            // the FULL primitive polyline (worldPoints[0..end], every point) sits closer than
            // crashContactM from OCC space (occupied cell VOLUMES — exact test, see CrashEnvelope
            // for the honest coverage statement). Every motion survivor is checked until one
            // commits (CONTACT_GATE_TOP_K is never binding); a survivor is NEVER committed unchecked
            // — all-fail means honest stall. Consequence
            // stated honestly: if the pose itself already sits inside the envelope (inside
            // crashContactM of mapped OCC space), EVERY candidate hits it at worldPoints[0],
            // nothing commits and the drone brakes to hover — an honest stall beats a crash.
            if (cfg.crashContactM > 0f) {
                if (envelopeChecks >= CONTACT_GATE_TOP_K) continue
                envelopeChecks++
                if (!CrashEnvelope.polylineClear(grid, c.worldPoints, cfg.crashContactM, nowMs, cfg.cell)) {
                    rejContact++
                    continue
                }
                // FIX D1 (t_bd5a3add smoke 2, seed 5000): the braking line emitted as `backup`
                // must honor the SAME envelope as the motion polyline. Every chosen polyline
                // there kept >= 0.65 true clearance but the committed backup braked past a thin
                // pole at 0.60 m — RyanSafeCheck only demands a 0.3 m known-FREE centre corridor,
                // so the envelope leaked through the backup leg. Same CrashEnvelope semantics
                // (OCC cell VOLUMES), same sampling convention (polyline points), same counter.
                if (!CrashEnvelope.polylineClear(grid, backupLine(pc, vn, ve), cfg.crashContactM, nowMs, cfg.cell)) {
                    rejContact++
                    continue
                }
                // FIX 6 (t_bd5a3add smoke19 seed 5000, blob support): the per-cell envelope is
                // EXACT against the mapped cells — and that is the hole: the sensor maps a thin
                // true pole as a smeared blob 0.5-0.9 m off truth, and committed polylines
                // honored 0.65 per-cell while crossing the TRUE pole at gt_min 0.013 m. Same
                // motion + braking-line pair now also keeps crashContactM from the SOLID blob
                // (per-layer closed footprint — BlobEnvelope): routes may no longer thread an
                // internal slot of one connected mapped blob where the map error can hide the
                // true obstacle. cfg.envelopeBlobSupport defaults true but is only reached when
                // the envelope itself is live, so frozen envelope-off suites stay byte-identical.
                if (cfg.envelopeBlobSupport) {
                    if (!BlobEnvelope.polylineBlobClear(grid, c.worldPoints, cfg.crashContactM, nowMs, cfg.cell)) {
                        rejContact++
                        continue
                    }
                    if (!BlobEnvelope.polylineBlobClear(grid, backupLine(pc, vn, ve), cfg.crashContactM, nowMs, cfg.cell)) {
                        rejContact++
                        continue
                    }
                }
                // FIX 7b (t_bd5a3add smoke19/20/21 seed 5000, thin-blob smear awareness): the
                // smeared blob of a thin true obstacle can hide the true surface OUTSIDE the 0.65
                // per-cell envelope (committed points sat 0.78-0.90 m from mapped cells yet
                // crossed the true pole at gt_min ~0.02). Same motion + braking-line pair now also
                // keeps crashContactM + 0.45 SMEAR from THIN map blobs (per-layer 8-connected OCC
                // regions <= 3 cells thick — the class the grid provably displaces by ~0.5 m);
                // thick clusters are untouched (no new paralysis around real walls). ThinBlobClearance
                // shares its rule with RyanAstar's inflation so routes bend around the smear shadow
                // instead of threading lanes this gate eternally vetoes. cfg flag, envelope-live only.
                if (cfg.thinBlobClearance) {
                    if (thinEscMode) {
                        // FIX 17 escape mode: the thin arm for BOTH the chosen polyline AND the
                        // backup braking line becomes STRICT NON-APPROACH (a sample passes only if
                        // it stays no closer to thin space than the pose already is, or its normal
                        // thin check passes; see PlanConfig.thinPoseEscape). Everything else in the
                        // battery above/below stays byte-identical — the raw CrashEnvelope stays hard.
                        if (!thinPolylineNonApproach(c.worldPoints, poseThinSq, nowMs)) {
                            rejContact++
                            continue
                        }
                        if (!thinPolylineNonApproach(backupLine(pc, vn, ve), poseThinSq, nowMs)) {
                            rejContact++
                            continue
                        }
                    } else {
                        if (!ThinBlobClearance.polylineClear(grid, c.worldPoints, cfg.crashContactM, nowMs, cfg.cell)) {
                            rejContact++
                            continue
                        }
                        if (!ThinBlobClearance.polylineClear(grid, backupLine(pc, vn, ve), cfg.crashContactM, nowMs, cfg.cell)) {
                            rejContact++
                            continue
                        }
                    }
                }
                // FIX 3 (t_bd5a3add smoke16 seed 5000, crash box_contact gt_min=0.411): fog that
                // TOUCHES a known obstacle counts as hostile — no motion (nor its braking line)
                // may commit within crashContactM of an UNKNOWN cell adjacent to an OCCUPIED one.
                // The live seed A*-aimed at a ~0.75 m gap between partially-mapped pole columns
                // that read UNKNOWN at planning time and materialized into the committed path
                // after commitment; the envelope can only certify KNOWN occupancy, so committing
                // into fog hugging mapped obstacles was never certifiable. Open fog elsewhere
                // stays passable (admissible-fog design, dead-end escapes) — see CrashEnvelope
                // .pointHostileFogClear for the exact rule and RyanAstar (semantics untouched).
                if (!CrashEnvelope.polylineHostileFogClear(grid, c.worldPoints, cfg.crashContactM, nowMs, cfg.cell, cfg.crashContactM)) {
                    rejFog++
                    continue
                }
                if (!CrashEnvelope.polylineHostileFogClear(grid, backupLine(pc, vn, ve), cfg.crashContactM, nowMs, cfg.cell, cfg.crashContactM)) {
                    rejFog++
                    continue
                }
                // FIX 14 (t_bd5a3add eval_full2 GT_VIOLATION / stuck class, blind-band veto): the
                // pitch-0 camera provably never sees beyond ~0.43 x horizontal distance above/below
                // its plane, so UNKNOWN cells further than BlindBandVeto.BAND_HALF_M (0.75 m)
                // VERTICAL offset from the CURRENT pose are blind fog that may hide the thin poles
                // (12 cm poles to 7.2 m while the hold altitude is 4.7 m — eval_full2 committed
                // paths at AGL 6-6.9 clipped them at true clearances down to -0.028 m). Neither the
                // chosen full polyline NOR the backup braking line may commit into it; in-band
                // points keep every pre-existing rule unchanged, and beyond-band points the sensor
                // actually SAW (FREE) stay legal — the rule is about UNSEEN fog, not altitude.
                // Shares its cells with the route search via BlindBandGrid + the goal clamp (FIX 7b
                // sharing pattern: A* never routes lanes this gate eternally vetoes). cfg flag,
                // envelope-live only, so frozen envelope-off suites stay byte-identical.
                if (cfg.blindBandVeto) {
                    if (!BlindBandVeto.polylineBlindFree(grid, c.worldPoints, state.down, nowMs)) {
                        rejBand++
                        continue
                    }
                    if (!BlindBandVeto.polylineBlindFree(grid, backupLine(pc, vn, ve), state.down, nowMs)) {
                        rejBand++
                        continue
                    }
                }
            }
            // FIX 12 (cfg.backupPoseGrace, default ON; t_bd5a3add smoke23 spawn-in-fog freeze,
            // BACKUP arm): the braking corridor that starts within the pose-adjacent fog ring may
            // grace that ring exactly like FIX 11a graced the first slice — every offending
            // braking-line sample UNKNOWN-only and within POSE_BACKUP_GRACE of the CURRENT pose
            // (see backupSafePoseGraced for the exact RyanSafeCheck-mirroring rule; the grace
            // only ever RELAXES the checker's own verdict — an injected checker's false with no
            // UNKNOWN-only ring violation behind it stays false). Graced passes count as backup
            // passes (rejBackup keeps the meaning "failed the graced check"); the speed gate gets
            // the matching graceful ray-walk as a floor RAISE only: max(base cap, graced cap),
            // so grace ON never commits anything grace OFF would have rejected on speed. OFF
            // (|| short-circuit and the backupGraceOn ? baseCap branch) is byte-identical frozen.
            val backupOk = backup.backupSafe(grid, pc.north, pc.east, pc.down, vn, ve, vD, nowMs) ||
                (poseRingFog && backupSafePoseGraced(pc, vn, ve, state.north, state.east, state.down, nowMs)) ||
                (perSampleGraceOn && backupSafePerSampleGraced(pc, vn, ve, state.north, state.east, state.down, nowMs))
            if (!backupOk) {
                rejBackup++
                if (lastBackupFailPC == null) {
                    lastBackupFailPC = pc
                    lastBackupFailSpec = "%.1f/%.1f/%.1f".format(c.spec.fwd, c.spec.right, c.spec.down)
                }
                continue
            }
            val baseCap = backup.maxSafeSpeed(grid, pc.north, pc.east, pc.down, state.yawDeg, nowMs)
            val speedCapGraceful = when {
                backupGraceOn -> max(baseCap, maxSafeSpeedPoseGraced(pc, state.yawDeg, state.north, state.east, state.down, nowMs))
                perSampleGraceOn -> max(baseCap, maxSafeSpeedGraced(pc, state.yawDeg, state.north, state.east, state.down, nowMs, BACKUP_OFFENDER_GRACE_M))
                else -> baseCap
            }
            // PLAN-3Db step 4 (t_2875e54f): the sensing-range speed cap is an ABSOLUTE ceiling —
            // min'd in AFTER every grace branch above, so no grace arm can lift a commit above the
            // speed that stops inside d_see (see PlanConfig.senseSpeedCapMps / SenseSpeed.kt).
            // cfg.senseSpeedCapMps == null (the default) keeps the frozen when-block result
            // byte-identical.
            val speedCap = cfg.senseSpeedCapMps?.let { min(speedCapGraceful, it) } ?: speedCapGraceful
            if (hypot(vn.toDouble(), ve.toDouble()) > speedCap) { rejSpeed++; continue }

            // FIX 2: a commit clears the stall clock only when it witnesses progress on the
            // goal (forward-dominant) or on the world-fixed route anchor. See field docs.
            val lateralDominant = abs(c.spec.right) > abs(c.spec.fwd)
            val anchorWitnessed = distAnchorNow != Float.MAX_VALUE &&
                distAnchorNow <= stallRefAnchorM - STALL_PROGRESS_M
            val progressed = !hasStallRefs ||
                (!lateralDominant && distGoalNow <= stallRefGoalM - STALL_PROGRESS_M) ||
                anchorWitnessed
            // FIX 4 (t_bd5a3add smoke18/sweep_m080/smoke16 seed 5000 — PLAN3D_FORENSICS_5000):
            // the no-progress escape clause below accepted ANY gate-passing primitive, so after
            // the LOOK yaw-scan the committed escapes drove AWAY from the goal into arbitrary
            // fog (live: ESE into an unmapped thin pole the commit gates can never certify).
            // When an A* route to the goal EXISTS, an escape commit's polyline endpoint must lie
            // within +/- ESCAPE_CORRIDOR_DEG of the route's first-leg bearing, so escapes follow
            // the route (through admissible fog if needed) instead of diverging from it. When A*
            // has NO route (true dead end) the ANY-direction escape stays UNCHANGED (dead-end /
            // livelock fixtures). No in-corridor candidate -> the loop ends and the existing
            // brake-to-hover fall-through runs: stall clock ages, LOOK keeps scanning, no divergence.
            if (!progressed && !escapeBearingInCorridor(route, current, c.worldPoints.last())) {
                rejCorridor++
                continue
            }
            // FIX 8: anti-oscillation guard on no-progress escapes (see field docs).
            if (!progressed && !escapeAntiOscillationOk(current, c.worldPoints.last(),
                    RoutePoint(goalN, goalE, goalD), nowMs)) {
                rejAltern++
                continue
            }
            if (progressed) {
                hasStallRefs = true
                stallRefGoalM = distGoalNow
                // housekeeping: at/past a dense-anchored waypoint, arm the next one (the
                // re-arm alone is NOT progress — smoke16 seed 5001 reached-only oscillation).
                stallRefAnchorM = if (distAnchorNow <= CARROT_REACH_M) {
                    carrotAnchor = nextAnchor(route, current)
                    if (carrotAnchor != null) horizDist(current, carrotAnchor!!) else Float.MAX_VALUE
                } else stallRefAnchorM
                behavior = Behavior.CRUISE
                stallSinceMs = null; lookSinceMs = null
            } else {
                if (stallSinceMs == null) { // opening the window re-snapshots at the CURRENT pose
                    stallRefGoalM = distGoalNow
                    stallRefAnchorM = distAnchorNow
                }
                advanceStall(nowMs)
                if (behavior == Behavior.STUCK) { stuckVeto = true; continue }
                // FIX 8: record this escape commit's world motion for the anti-oscillation guard.
                val end = c.worldPoints.last()
                val eN = end.north - current.north; val eE = end.east - current.east
                if (hypot(eN.toDouble(), eE.toDouble()) >= 1e-3) {
                    lastEscapeStart = current
                    lastEscapeBrgDeg = Math.toDegrees(atan2(eE.toDouble(), eN.toDouble()))
                    lastEscapeEndGoalM = hypot((goalN - end.north).toDouble(), (goalE - end.east).toDouble()).toFloat()
                    lastEscapeMs = nowMs
                }
            }

            val (bf, br, bd) = Geo.nedToBody(vn, ve, vD, state.yawDeg)
            // FIX 11b floor applied to the emitted command (see the block above the gates).
            val cmd = if (vScale != 1f) VelCmd(bf * vScale, br * vScale, bd, c.spec.yawRate)
                      else VelCmd(bf, br, bd, c.spec.yawRate)
            lastSpec = c.spec
            // committed candidates always exceed stallEps (filtered above): real motion.
            return PlanOutput(
                cmd = cmd,
                behavior = behavior,
                chosen = cap(c.worldPoints),
                backup = backupLine(pc, vn, ve),
                candidates = loggedCandidates,
                tag = "cruise: primitive#" + c.index +
                    " v=" + "%.2f".format(hypot(vn.toDouble(), ve.toDouble())) + " m/s" +
                    (if (progressed) "" else " (no-progress: stall clock aging)") +
                    (if (thinEscMode) " thin_esc=$thinEscPasses" else ""),
            )
        }

        // nothing committable (or every motion survivor was STUCK-vetoed, FIX 2): brake to
        // hover, run the behaviour state machine, honest tag.
        if (!stuckVeto) {
            if (stallSinceMs == null) { // opening the window re-snapshots at the CURRENT pose
                stallRefGoalM = distGoalNow
                stallRefAnchorM = distAnchorNow
            }
            advanceStall(nowMs)
        }
        val noSafe = if (stuckVeto)
            "stuck-veto: motion committable but no goal/carrot progress for look+stuck windows"
        else "no-committable-candidate: brake to hover"
        // FIX 17: additive diag suffix — escape-mode cycles report their escape-pass count even on
        // a stall (which samples got rescued by the non-approach rule before other gates killed them).
        val escDiag = if (thinEscMode) " thin_esc=$thinEscPasses" else ""
        // PLAN-3Db step 5 (t_2875e54f): the STUCK-SLIDE ESCAPE (see PlanConfig.stuck5SlideEscape).
        // Flag-gated: OFF (default) falls through to the frozen brake-to-hover branch untouched.
        // ON and the behaviour is LOOK or STUCK (the stall already aged past the look window —
        // LOOK-first, PLAN-3Da discipline): attempt one short, slow, goal-monotone slide that the
        // backup checker signs. The step-2d forensics: 18/18 stuck seeds froze with the nearest
        // mapped OCC cell 1.13-3.66 m away (gt_min ≥ 1.1 m) because every long primitive's cell
        // list / crash envelope / thin-smear arm hit obstacles no primitive ever reached the gap
        // of; the slide certifies only what those 1.1-3.7 m of clean space prove: nothing known is
        // within 0.3 m of the slide or its braking line, and backup signs the stop corridor.
        if (cfg.stuck5SlideEscape && (behavior == Behavior.LOOK || behavior == Behavior.STUCK)) {
            stuck5Slide(current, RoutePoint(goalN, goalE, goalD), distGoalNow, distAnchorNow,
                nowMs, poseRingFog, perSampleGraceOn, state.yawDeg, loggedCandidates)?.let { return it }
        }
        return when (behavior) {
            Behavior.LOOK -> PlanOutput(VelCmd(0f, 0f, 0f, cfg.lookYawRateDps), Behavior.LOOK, null, null,
                loggedCandidates, "look: yaw-scan +${cfg.lookYawRateDps} deg/s, $noSafe$escDiag")
            Behavior.STUCK -> PlanOutput(VelCmd.ZERO, Behavior.STUCK, null, null,
                loggedCandidates, "stuck: $noSafe for > look+stuck timeouts$escDiag")
            else -> PlanOutput(VelCmd.ZERO, Behavior.CRUISE, null, null,
                loggedCandidates, "stall: $noSafe$escDiag")
        }
    }

    /** Speed proxy used only for deterministic tie-breaks (slower wins a tie). */
    private fun speed(spec: PrimitiveSpec): Float =
        (hypot(spec.fwd.toDouble(), spec.right.toDouble()) + abs(spec.down) + abs(spec.yawRate) / 1000f).toFloat()

    /** CRUISE -> LOOK after lookTimeoutS stalled -> STUCK stuckTimeoutS after LOOK began. */
    private fun advanceStall(nowMs: Long) {
        val stalled = stallSinceMs
        if (stalled == null) {
            stallSinceMs = nowMs
        } else if (behavior == Behavior.CRUISE && nowMs - stalled >= (cfg.lookTimeoutS * 1000).toLong()) {
            behavior = Behavior.LOOK
            lookSinceMs = nowMs
        } else {
            val looked = lookSinceMs
            if (behavior == Behavior.LOOK && looked != null && nowMs - looked >= (cfg.stuckTimeoutS * 1000).toLong()) {
                behavior = Behavior.STUCK
            }
        }
    }

    /**
     * FIX 2: the world-fixed stall-progress anchor for this route — the first route waypoint
     * further than [CARROT_REACH_M] from the pose (route.last() when the route end is nearer,
     * null for an empty route). Re-armed only when the anchor is reached.
     */
    private fun nextAnchor(route: List<RoutePoint>, current: RoutePoint): RoutePoint? {
        for (p in route) if (horizDist(current, p) > CARROT_REACH_M) return p
        return route.lastOrNull()
    }

    /** Centre of the fine cell containing the given world point (matches the cell-list frame). */
    private fun cellCentre(n: Float, e: Float, d: Float): FloatArray {
        val c = cfg.cell
        return floatArrayOf(
            kotlin.math.floor(n / c) * c + c / 2f,
            kotlin.math.floor(e / c) * c + c / 2f,
            kotlin.math.floor(d / c) * c + c / 2f,
        )
    }

    /**
     * FIX 4: true when the escape endpoint's bearing from [current] lies within
     * +/- [ESCAPE_CORRIDOR_DEG] of [route]'s first-leg bearing. Design decisions encoded:
     *  - EMPTY route (A* found nothing — true dead end): ALWAYS true (the ANY-direction
     *    dead-end escape behaviour stays byte-identical);
     *  - a degenerate bearing (route entirely at the pose, or a zero-length endpoint offset):
     *    true — no direction exists to condemn;
     *  - otherwise the endpoint bearing (compass degrees clockwise from north, same frame as
     *    the world) must stay in the corridor so escapes follow the route through fog
     *    instead of fleeing away from the goal (seed-5000 eastward-divergence class).
     */
    internal fun escapeBearingInCorridor(route: List<RoutePoint>, current: RoutePoint, endpoint: RoutePoint): Boolean {
        if (route.size < 2) return route.isEmpty()
        // AXIS = the first coarse-lattice edge A* actually took: centre of the route's start
        // cell -> the next waypoint. RyanAstar emits every waypoint after route[0] at coarse
        // cell centres ((i+0.5) * coarseCell); route[0] is the exact pose, so its cell centre
        // restores the lattice the search moved on. Measuring the lattice edge instead of a
        // pose-relative bearing matters: on an 8-connected lattice the along-route offsets are
        // exactly 0 deg (straight) and 45 deg (diagonal), so a locked +/-45 deg corridor admits
        // escapes that slide along the route's travel lattice (the wallFront sidestep around a
        // wall's end, a margin-0.95 walk hugging a mapped face — both pure lateral offsets of a
        // DIAGONAL lattice edge, exactly 45 deg off it) while rejecting escapes lateral to the
        // route (90 deg) — the seed5000 crash class: a side-slide off a due-north route into
        // untouched fog, across the invisible thin pole. The bearing is taken from the cell
        // centre, not the drifted pose, so pose offset cannot skew the lattice direction.
        val c = cfg.coarseCell
        val fromN = (floor(route.first().north / c).toInt() + 0.5f) * c
        val fromE = (floor(route.first().east / c).toInt() + 0.5f) * c
        var legN = 0f; var legE = 0f
        var i = 1
        while (i < route.size) {
            val dn = route[i].north - fromN; val de = route[i].east - fromE
            if (hypot(dn.toDouble(), de.toDouble()) >= 0.1) { legN = dn; legE = de; break }
            i++
        }
        if (legN == 0f && legE == 0f) return true
        val edN = endpoint.north - current.north; val edE = endpoint.east - current.east
        if (hypot(edN.toDouble(), edE.toDouble()) < 1e-3) return true
        val legB = Math.toDegrees(atan2(legE.toDouble(), legN.toDouble()))
        val endB = Math.toDegrees(atan2(edE.toDouble(), edN.toDouble()))
        var d = abs(endB - legB) % 360.0
        if (d > 180.0) d = 360.0 - d
        // Eps: a straight lattice edge and a lateral endpoint are EXACTLY 45 deg apart
        // (atan2(0.5,0.5) vs atan2(1.565,0.0)); a float-noise epsilon keeps that intended
        // boundary case inside the corridor without admitting anything meaningfully past it.
        return d <= ESCAPE_CORRIDOR_DEG.toDouble() + 1e-4
    }

    /**
     * FIX 8: true when a no-progress escape commit passes the anti-oscillation guard (see field
     * docs). FALSE only when an escape was committed within ESCAPE_REVERSE_GUARD_S, this escape's
     * world endpoint bearing is more than 90 deg from that one's, and it neither strictly improves
     * the goal distance below the previous escape's endpoint nor clears the retrace floor.
     */
    internal fun escapeAntiOscillationOk(current: RoutePoint, endpoint: RoutePoint, goal: RoutePoint, nowMs: Long): Boolean {
        if (route.isEmpty()) return true     // dead-end ANY-direction escape: unguarded (FIX 4 parity)
        val started = lastEscapeMs
        if (started == Long.MIN_VALUE || nowMs - started > (ESCAPE_REVERSE_GUARD_S * 1000).toLong()) return true
        val eN = endpoint.north - current.north; val eE = endpoint.east - current.east
        if (hypot(eN.toDouble(), eE.toDouble()) < 1e-3) return true    // degenerate: no bearing to condemn
        val brg = Math.toDegrees(atan2(eE.toDouble(), eN.toDouble()))
        var d = abs(brg - lastEscapeBrgDeg) % 360.0
        if (d > 180.0) d = 360.0 - d
        if (d <= ESCAPE_REVERSE_DEG) return true
        // opposite within the window: allowed only as a strict goal improvement that is not a retrace
        if (horizDist(endpoint, goal) >= lastEscapeEndGoalM - 1e-3f) return false
        val s = lastEscapeStart
        if (s != null && horizDist(endpoint, s) < ESCAPE_RETRACE_M) return false
        return true
    }

    /**
     * PLAN-3Db step 5 (t_2875e54f): one attempt at the STUCK-SLIDE escape (contract documented at
     * PlanConfig.stuck5SlideEscape). Returns the committed PlanOutput when a slide passes every
     * gate, null otherwise (caller keeps the frozen brake-to-hover branch). Directions: goal
     * bearing first, then +-30/60/90 deg; lengths 1.0 m then 0.6 m. Every accepted slide endpoint
     * improves the horizontal goal distance by >= ESC5_MIN_PROGRESS_M, which makes consecutive
     * escapes goal-monotone — the FIX 8 oscillation class is impossible by construction, so the
     * escape deliberately does NOT consult lastEscapeBrg/lastEscapeMs anti-osc state.
     */
    private fun stuck5Slide(current: RoutePoint, goal: RoutePoint, distGoalNow: Float,
                            distAnchorNow: Float, nowMs: Long, poseRingFog: Boolean,
                            perSampleGraceOn: Boolean, yawDeg: Float,
                            logged: List<List<RoutePoint>>): PlanOutput? {
        val gN = goal.north - current.north; val gE = goal.east - current.east
        if (hypot(gN.toDouble(), gE.toDouble()) < 1e-3) return null
        val brg0 = atan2(gE.toDouble(), gN.toDouble())
        for (len in ESC5_LENGTHS_M) for (offDeg in ESC5_OFFSET_DEG) {
            val b = brg0 + Math.toRadians(offDeg.toDouble())
            val ux = cos(b).toFloat(); val ue = sin(b).toFloat()
            val end = RoutePoint(current.north + len * ux, current.east + len * ue, current.down)
            if (distGoalNow - horizDist(end, goal) < ESC5_MIN_PROGRESS_M) continue
            val vn = ESC5_SPEED_MPS * ux; val ve = ESC5_SPEED_MPS * ue
            val slide = slidePolyline(current, end, len)
            val brake = backupLine(end, vn, ve)
            if (!esc5CorridorClear(slide, brake, nowMs)) continue
            // the frozen backup contract (same trio of arms the normal commit loop uses):
            val backupOk = backup.backupSafe(grid, end.north, end.east, end.down, vn, ve, 0f, nowMs) ||
                (poseRingFog && backupSafePoseGraced(end, vn, ve, current.north, current.east, current.down, nowMs)) ||
                (perSampleGraceOn && backupSafePerSampleGraced(end, vn, ve, current.north, current.east, current.down, nowMs))
            if (!backupOk) continue
            // commit — bookkeeping identical to the progressed commit arm: this commit IS progress.
            hasStallRefs = true
            stallRefGoalM = distGoalNow
            stallRefAnchorM = if (distAnchorNow <= CARROT_REACH_M) {
                carrotAnchor = nextAnchor(route, current)
                if (carrotAnchor != null) horizDist(current, carrotAnchor!!) else Float.MAX_VALUE
            } else stallRefAnchorM
            behavior = Behavior.CRUISE
            stallSinceMs = null; lookSinceMs = null
            val (bf, br, bd) = Geo.nedToBody(vn, ve, 0f, yawDeg)
            return PlanOutput(
                cmd = VelCmd(bf, br, bd, 0f),
                behavior = Behavior.CRUISE,
                chosen = cap(slide),
                backup = cap(brake),
                candidates = logged,
                tag = "stuck5-escape: certified slide %.2f m v=%.2f off_goal=%+d end_d_goal=%.2f"
                    .format(len, ESC5_SPEED_MPS, offDeg, horizDist(end, goal)),
            )
        }
        return null
    }

    /** Slide polyline: pose -> endpoint sampled every ESC5_SAMPLE_M (endpoint included). */
    private fun slidePolyline(from: RoutePoint, to: RoutePoint, len: Float): List<RoutePoint> {
        val steps = (len / ESC5_SAMPLE_M).toInt().coerceAtLeast(1)
        val out = ArrayList<RoutePoint>(steps + 1)
        for (i in 0..steps) {
            val t = len * i / steps
            out.add(RoutePoint(from.north + (to.north - from.north) / len * t,
                from.east + (to.east - from.east) / len * t, from.down))
        }
        return out
    }

    /**
     * Escape corridor: every slide + braking-line sample keeps ESC5_CLEAR_M from OCC cell VOLUMES
     * (CrashEnvelope.pointClear — the exact test) and the pair passes the hostile-fog veto at that
     * radius (fog touching known obstacles stays impassable — the FIX 3 crash class is NOT
     * waived, only the wide envelope/thin-smear margins are).
     */
    private fun esc5CorridorClear(slide: List<RoutePoint>, brake: List<RoutePoint>, nowMs: Long): Boolean {
        for (p in slide) if (!CrashEnvelope.pointClear(grid, p.north, p.east, p.down, ESC5_CLEAR_M, nowMs, cfg.cell)) return false
        for (p in brake) if (!CrashEnvelope.pointClear(grid, p.north, p.east, p.down, ESC5_CLEAR_M, nowMs, cfg.cell)) return false
        if (!CrashEnvelope.polylineHostileFogClear(grid, slide, ESC5_CLEAR_M, nowMs, cfg.cell, ESC5_CLEAR_M)) return false
        if (!CrashEnvelope.polylineHostileFogClear(grid, brake, ESC5_CLEAR_M, nowMs, cfg.cell, ESC5_CLEAR_M)) return false
        return true
    }

    /** Downsample a path to at most cfg.maxPathPoints points, keeping the last point. */
    private fun cap(points: List<RoutePoint>): List<RoutePoint> {
        if (points.size <= cfg.maxPathPoints) return points
        val stride = ((points.size + cfg.maxPathPoints - 1) / cfg.maxPathPoints)
        val out = ArrayList<RoutePoint>(cfg.maxPathPoints + 1)
        var i = 0
        while (i < points.size) { out.add(points[i]); i += stride }
        if (out.last() != points.last()) out.add(points.last())
        return out
    }

    /** Braking line per the frozen contract: straight along the commit heading, d = v*L + v^2/(2a). */
    private fun backupLine(commit: RoutePoint, velN: Float, velE: Float): List<RoutePoint> {
        val v = hypot(velN.toDouble(), velE.toDouble()).toFloat()
        val len = v * cfg.latencyS + v * v / (2f * cfg.brakeAccel)
        if (len < 1e-4f) return listOf(commit, commit)
        val ux = velN / v
        val ue = velE / v
        val n = min(32, max(2, (len / 0.25f).toInt() + 1))
        val out = ArrayList<RoutePoint>(n)
        for (i in 0 until n) {
            val t = len * i / (n - 1)
            out.add(RoutePoint(commit.north + t * ux, commit.east + t * ue, commit.down))
        }
        return out
    }

    /**
     * FIX 17 (cfg.thinPoseEscape): the escape-mode thin arm for one polyline. A sample PASSES if
     * its normal thin check passes (pointClear) or its squared thin distance is >= poseThinSq minus
     * THIN_ESC_NON_APPROACH_EPS_SQ — strict NON-APPROACH: no sample may come closer to thin space
     * than the current pose already is (the pose sample itself trivially passes). Samples that pass
     * only via the non-approach clause count into [thinEscPasses] (diag). Rejection semantics are
     * the caller's: the first failing sample vetoes the polyline (rejContact), same as the frozen arm.
     */
    private fun thinPolylineNonApproach(pts: List<RoutePoint>, poseThinSq: Float, nowMs: Long): Boolean {
        for (p in pts) {
            if (ThinBlobClearance.pointClear(grid, p.north, p.east, p.down, cfg.crashContactM, nowMs, cfg.cell)) continue
            if (ThinBlobClearance.minThinDistanceSqToThin(grid, p.north, p.east, p.down, cfg.crashContactM, nowMs, cfg.cell)
                    >= poseThinSq - THIN_ESC_NON_APPROACH_EPS_SQ) {
                thinEscPasses++
                continue
            }
            return false
        }
        return true
    }

    /**
     * FIX 12 eligibility: is the POSE_BACKUP_GRACE ring around the pose BLIND fog — the fog
     * MAP-1 can NEVER paint (minRay/pose shadow), as opposed to merely-unpainted LOOKABLE fog
     * that may hide a real, unmapped obstacle (the frozen corridor-test crash class)? Eight
     * azimuth samples at radius POSE_BACKUP_GRACE - 0.05: a majority (>= 4/8) UNKNOWN reads as
     * the permanent spawn ring; the moment a mapped FREE region surrounds the pose the ring is
     * lookable and the grace stays OFF (ambiguous evidence = frozen semantics, conservative).
     */
    private fun poseRingIsBlindFog(poseN: Float, poseE: Float, down: Float, nowMs: Long): Boolean {
        val r = POSE_BACKUP_GRACE - 0.05f
        var unknown = 0
        for (k in 0 until 8) {
            val a = Math.toRadians(45.0 * k)
            val qn = poseN + (r * cos(a)).toFloat()
            val qe = poseE + (r * sin(a)).toFloat()
            if (grid.query(qn, qe, down, nowMs) == CellState.UNKNOWN) unknown++
        }
        return unknown >= 4
    }

    /**
     * FIX 12 (cfg.backupPoseGrace): graced re-evaluation of the backup contract, planner-local
     * (RyanSafeCheck.kt and BackupChecker are FROZEN). The braking polyline is recomputed with
     * the SAME arithmetic as RyanSafeCheck.backupSafe / PlanTestSupport.brakingLineSamples —
     * double d = v*L + v²/(2a) from PlanConfig, ceil(d/0.1) samples ending at min(d, s*0.1),
     * degenerate d <= 1e-6 = single start sample, same float step (t*ux).toFloat(), and the same
     * ±2-cell centre scan with the brakingCheckRadius + 1e-4 Euclidean gate. The check PASSES
     * when every offending sample (a sample with a non-FREE cell centre in the 0.3 m disc — a
     * "violation" in brakingContractViolation terms) is UNKNOWN-only AND within
     * POSE_BACKUP_GRACE of the CURRENT pose: MAP-1 can never paint the ~0.5 m ring around its
     * own pose (camera 0.30 m ahead of the pose origin + min-ray shadow), so that fog is
     * structurally unfalsifiable and freezing on it freezes the drone forever (see
     * PlanConfig.backupPoseGrace for the live-proof). An offending sample whose disc contains an
     * OCCUPIED centre is fatal (a known hazard is never graced), UNKNOWN beyond the grace circle
     * is fatal (the grace never extends into lookable fog), and a FULLY CLEAN recomputation is
     * NOT grace-eligible: the grace only explains UNKNOWN-ring violations away, it never
     * overrules a checker whose false verdict the re-computation cannot attribute to pose fog
     * (a permissive map + an always-false fake checker stays always-false — frozen semantics).
     */
    private fun backupSafePoseGraced(commit: RoutePoint, velN: Float, velE: Float,
                                     poseN: Float, poseE: Float, poseD: Float, nowMs: Long): Boolean =
        backupSafeGraced(commit, velN, velE, poseN, poseE, poseD, nowMs, POSE_BACKUP_GRACE)

    /**
     * FIX 15 (cfg.backupPerSampleGrace): the FIX 12 graced verdict applied at ANY pose with the
     * per-sample cap BACKUP_OFFENDER_GRACE_M instead of the 0.5 m ring radius — UNKNOWN-only
     * offenders within 0.6 m of the current pose are excused without requiring the ring-majority
     * blind-fog eligibility (see PlanConfig.backupPerSampleGrace for the smoke27 evidence).
     */
    private fun backupSafePerSampleGraced(commit: RoutePoint, velN: Float, velE: Float,
                                          poseN: Float, poseE: Float, poseD: Float, nowMs: Long): Boolean =
        backupSafeGraced(commit, velN, velE, poseN, poseE, poseD, nowMs, BACKUP_OFFENDER_GRACE_M)

    private fun backupSafeGraced(commit: RoutePoint, velN: Float, velE: Float,
                                 poseN: Float, poseE: Float, poseD: Float, nowMs: Long, cap: Float): Boolean {
        val v = hypot(velN.toDouble(), velE.toDouble())
        val d = v * cfg.latencyS.toDouble() + v * v / (2.0 * cfg.brakeAccel.toDouble())
        val ux = if (v <= 1e-9) 0.0 else velN / v
        val ue = if (v <= 1e-9) 0.0 else velE / v
        val steps = if (d <= 1e-6) 0 else ceil(d / 0.1).toInt()
        var gracedOffenders = false
        for (s in 0..steps) {
            val t = if (d <= 1e-6) 0.0 else minOf(d, s * 0.1)
            val sn = commit.north + (t * ux).toFloat()
            val se = commit.east + (t * ue).toFloat()
            when (backupSampleVerdict(sn, se, commit.down, poseN, poseE, poseD, nowMs, cap)) {
                SAMPLE_FATAL -> return false
                SAMPLE_GRACED -> gracedOffenders = true
            }
        }
        return gracedOffenders
    }

    /**
     * Per-sample verdict for [backupSafePoseGraced]: CLEAN = every centre within
     * brakingCheckRadius + 1e-4 queries FREE (identical scan to RyanSafeCheck.sampleClean);
     * GRACED = every violating centre is UNKNOWN and the sample itself lies within
     * POSE_BACKUP_GRACE (3-D, same metric as FIX 11a's first-slice grace) of the current pose;
     * FATAL = an OCCUPIED centre in the disc, or an UNKNOWN violation on a sample beyond it.
     */
    private fun backupSampleVerdict(sn: Float, se: Float, down: Float,
                                    poseN: Float, poseE: Float, poseD: Float, nowMs: Long, cap: Float): Int {
        val cell = cfg.cell
        val ci = floor(sn / cell).toInt()
        val cj = floor(se / cell).toInt()
        var verdict = SAMPLE_CLEAN
        for (di in -2..2) for (dj in -2..2) {
            val cn = (ci + di) * cell + cell / 2f
            val ce = (cj + dj) * cell + cell / 2f
            if (hypot((cn - sn).toDouble(), (ce - se).toDouble()) <= cfg.brakingCheckRadius + 1e-4) {
                val cs = grid.query(cn, ce, down, nowMs)
                if (cs == CellState.FREE) continue
                if (cs == CellState.OCCUPIED) return SAMPLE_FATAL
                val dn = sn - poseN; val de = se - poseE; val dd = down - poseD
                if (dn * dn + de * de + dd * dd > cap * cap) return SAMPLE_FATAL
                verdict = SAMPLE_GRACED
            }
        }
        return verdict
    }

    /**
     * FIX 12: graceful twin of RyanSafeCheck.maxSafeSpeed for the speed gate (same geometry:
     * ray-walk from the commit point along the heading, cell/4 = 0.0625 m steps, 20 m cap, same
     * inverse v = (−1.6 + √(2.56 + 16·(free − margin)))/4). The pose-adjacent fog ring that the
     * backup grace excuses is skipped here too — an UNKNOWN sample within POSE_BACKUP_GRACE of
     * the CURRENT pose does NOT stop the walk; the first non-FREE beyond the ring sets the free
     * distance; an OCCUPIED cell on the walk gives 0. The gate consumes this as a floor RAISE,
     * max(backup.maxSafeSpeed, this), so a known hazard can never make grace ON stricter than
     * grace OFF (only more permissive around the ring), and UNKNOWN is never graced beyond it.
     */
    private fun maxSafeSpeedPoseGraced(commit: RoutePoint, headingDeg: Float,
                                       poseN: Float, poseE: Float, poseD: Float, nowMs: Long): Float =
        maxSafeSpeedGraced(commit, headingDeg, poseN, poseE, poseD, nowMs, POSE_BACKUP_GRACE)

    /**
     * FIX 15: same walk with the per-sample cap as the grace radius (see
     * [backupSafePerSampleGraced]); consumed only as a floor RAISE over the frozen cap.
     */
    private fun maxSafeSpeedGraced(commit: RoutePoint, headingDeg: Float,
                                   poseN: Float, poseE: Float, poseD: Float, nowMs: Long, cap: Float): Float {
        val rad = Math.toRadians(headingDeg.toDouble())
        val ux = cos(rad)
        val ue = sin(rad)
        val step = cfg.cell / 4.0
        var free = 20.0
        var t = 0.0
        while (t <= 20.0) {
            val qn = commit.north + (t * ux).toFloat()
            val qe = commit.east + (t * ue).toFloat()
            val cs = grid.query(qn, qe, commit.down, nowMs)
            if (cs != CellState.FREE) {
                if (cs == CellState.OCCUPIED) return 0f
                val dn = qn - poseN; val de = qe - poseE; val dd = commit.down - poseD
                if (dn * dn + de * de + dd * dd > cap * cap) {
                    free = t
                    break
                }
            }
            t += step
        }
        val headroom = free - cfg.speedRuleMargin
        if (headroom <= 0.0) return 0f
        val v = (-1.6 + sqrt(2.56 + 16.0 * headroom)) / 4.0
        return if (v < 0.0) 0f else v.toFloat()
    }

    private companion object {
        /** Round-6 start-bubble backstop: past-commit-slice samples keep this from OCC space. */
        const val BUBBLE_MIN_CLEAR_M = 0.30f
        /** FIX 2: a stall reset needs this much goal/carrot improvement (m). */
        const val STALL_PROGRESS_M = 0.3f
        /** FIX 4: escape-commit endpoint bearing must stay this close to the route first-leg bearing (deg). */
        const val ESCAPE_CORRIDOR_DEG = 45f
        /** FIX 8: an opposite-bearing escape (> this many deg from the last one) is refused for this long (s). */
        const val ESCAPE_REVERSE_GUARD_S = 1.0
        const val ESCAPE_REVERSE_DEG = 90.0
        /** FIX 8: an escape endpoint back inside this of the previous escape's start retraces (m). */
        const val ESCAPE_RETRACE_M = 0.2f
        /** FIX 2: within this of the carrot anchor counts as reaching it (re-anchor + reset). */
        const val CARROT_REACH_M = 0.75f
        /**
         * FIX 11a: first-slice pose grace radius (m) — UNKNOWN first-slice cells within this of
         * the CURRENT pose pass the commit KNOWN gate (cells you are standing on can be fog the
         * MAP-1 sensor can never retrodict; see PlanConfig.firstSlicePoseGrace).
         */
        const val FIRST_SLICE_POSE_GRACE = 0.5f
        /**
         * FIX 12: backup-corridor pose grace radius (m) — offending braking-line samples that
         * are UNKNOWN-only and within this of the CURRENT pose pass the backup gate (the ring
         * MAP-1 can never paint; same radius as FIX 11a, own name for clarity of the two rules).
         */
        const val POSE_BACKUP_GRACE = FIRST_SLICE_POSE_GRACE
        /**
         * FIX 15 (cfg.backupPerSampleGrace): per-sample offender cap (m) for the mixed-paint-edge
         * backup grace — the live smoke27/seed5022 offender histogram maxes at 0.60 m (102/126
         * candidates; 0.5 m reaches only 66), see PlanConfig.backupPerSampleGrace.
         */
        const val BACKUP_OFFENDER_GRACE_M = 0.6f
        /**
         * FIX 17 (cfg.thinPoseEscape): non-approach tolerance on the squared thin distance —
         * an escape-mode sample passes iff its thin distance^2 >= poseThin^2 - this (squared
         * floats, so a plain 1e-3 slack; see PlanConfig.thinPoseEscape).
         */
        const val THIN_ESC_NON_APPROACH_EPS_SQ = 1e-3f
        /** FIX 12: [backupSampleVerdict] verdicts — clean / graced ring violation / fatal violation. */
        const val SAMPLE_CLEAN = 0
        const val SAMPLE_GRACED = 1
        const val SAMPLE_FATAL = 2
        /**
         * PLAN-3Db step 5 (t_2875e54f): STUCK-SLIDE escape constants (contract at
         * PlanConfig.stuck5SlideEscape). Speed = the twin-actuation floor (commitSpeedFloorMps
         * pin from FIX 11b: sub-0.35 m/s commands physically never actuate on the Blocks twin).
         */
        const val ESC5_SPEED_MPS = 0.4f
        val ESC5_LENGTHS_M = floatArrayOf(1.0f, 0.6f)
        val ESC5_OFFSET_DEG = intArrayOf(0, -30, 30, -60, 60, -90, 90)
        /** Every escape commit must cut this from the goal distance (= STALL_PROGRESS_M). */
        const val ESC5_MIN_PROGRESS_M = 0.3f
        /** Known-obstacle clearance on slide + braking line (= brakingCheckRadius). */
        const val ESC5_CLEAR_M = 0.30f
        const val ESC5_SAMPLE_M = 0.25f
        /**
         * Round-6 envelope gate: every motion survivor is envelope-checked until one commits
         * (survivors <= 135 primitives, so this cap is never binding — measured worst case
         * ~0.9 ms/tick crowded with envelope ON, well inside the 3 ms eval mean budget and the
         * 30 ms phone budget). A survivor is NEVER committed unchecked; all-fail = honest stall.
         */
        const val CONTACT_GATE_TOP_K = 135
    }
}
