package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.ports.Planner
import com.ryan.dronerelay.pilot.ports.RobotState
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min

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
    private var route: List<RoutePoint> = emptyList()
    private var routeMs: Long = Long.MIN_VALUE
    private var behavior: Behavior = Behavior.CRUISE
    private var stallSinceMs: Long? = null
    private var lookSinceMs: Long? = null
    private var lastSpec: PrimitiveSpec? = null

    // ---- DIAG (eval instrumentation only, semantics untouched): rejections on the last cycle ----
    var rejCollide = 0; var rejFree = 0; var rejBackup = 0; var rejSpeed = 0
    /** Round 6: survivors rejected by the crash-contact envelope gate on the last cycle. */
    var rejContact = 0
    /** Commit point of the first backup-rejected candidate of the last cycle (null: none). */
    var lastBackupFailPC: RoutePoint? = null
    /** spec (fwd/right/down) of that candidate, for the eval diag line. */
    var lastBackupFailSpec = ""

    override fun plan(state: RobotState, goalNorth: Float, goalEast: Float, goalDown: Float): VelCmd =
        planDetailed(state, goalNorth, goalEast, goalDown, clock()).cmd

    /** The full-cycle entry point the caller uses when it wants PlanOutput (logging, behaviour). */
    fun planDetailed(state: RobotState, goalN: Float, goalE: Float, goalD: Float, nowMs: Long): PlanOutput {
        val current = RoutePoint(state.north, state.east, state.down)

        // (a) ARRIVE gate first.
        if (hypot((goalN - state.north).toDouble(), (goalE - state.east).toDouble()) <= cfg.arriveGateM) {
            behavior = Behavior.ARRIVE
            stallSinceMs = null; lookSinceMs = null
            return PlanOutput(VelCmd.ZERO, Behavior.ARRIVE, null, null, emptyList(), "arrive: goal inside gate")
        }

        // (b) route at most 1 Hz; carrot walks the polyline as carrotAlong does (the StraightLine
        //     placeholder returns only [goal], in which case the carrot is simply the goal).
        if (routeMs == Long.MIN_VALUE || nowMs - routeMs >= 1000L || route.isEmpty()) {
            route = routePlanner.route(grid, state, goalN, goalE, goalD, nowMs)
            routeMs = nowMs
        }
        val carrot = carrotAlong(route, current, cfg.carrotM)

        // (c) generate candidates from the TRUE yaw (cells come from the rounded 15 deg bin).
        val cands = lib.forYaw(state.yawDeg, current)
        val commitIdx = (cfg.commitSliceS / cfg.dtS).toInt()          // sample at 0.5 s
        val stallEps = 0.05f

        // (d) HARD rules + (e) score survivors.
        val startCentre = cellCentre(state.north, state.east, state.down)
        rejCollide = 0; rejFree = 0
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
            var freeOk = true
            for (i in 0..min(commitIdx, c.worldPoints.size - 1)) {
                val p = c.worldPoints[i]
                if (grid.query(p.north, p.east, p.down, nowMs) != CellState.FREE) { freeOk = false; break }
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
        rejBackup = 0; rejSpeed = 0; rejContact = 0; lastBackupFailPC = null; lastBackupFailSpec = ""
        var envelopeChecks = 0
        for ((c, _) in scored) {
            val p0 = c.worldPoints[0]
            val pc = c.worldPoints[commitIdx]
            // world velocity sampled over the commit slice (average) — same number gates and commands.
            val vn = (pc.north - p0.north) / cfg.commitSliceS
            val ve = (pc.east - p0.east) / cfg.commitSliceS
            val vD = (pc.down - p0.down) / cfg.commitSliceS
            // A zero-motion candidate (pure hover or yaw-only) is NOT a motion decision. Committing
            // it used to mask the stall: live seed 5000 committed "primitive#13 v=0.00" every cycle
            // at a wall-front (tag stayed "cruise", LOOK never actually yaw-scanned, verdict was
            // stuck_12s with free sides), and the hover's constant baseline score (progress 0,
            // look-where-you-fly 1, smoothness 1 vs itself) beat every negative/near-zero-progress
            // sidestep that a detour route demands. Hover + yaw-scan + STUCK belong exclusively to
            // the no-committable branch below, which also drives the behaviour state machine.
            if (hypot(vn.toDouble(), ve.toDouble()) <= stallEps) continue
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
            }
            if (!backup.backupSafe(grid, pc.north, pc.east, pc.down, vn, ve, vD, nowMs)) {
                rejBackup++
                if (lastBackupFailPC == null) {
                    lastBackupFailPC = pc
                    lastBackupFailSpec = "%.1f/%.1f/%.1f".format(c.spec.fwd, c.spec.right, c.spec.down)
                }
                continue
            }
            if (hypot(vn.toDouble(), ve.toDouble()) > backup.maxSafeSpeed(grid, pc.north, pc.east, pc.down, state.yawDeg, nowMs)) { rejSpeed++; continue }

            val (bf, br, bd) = Geo.nedToBody(vn, ve, vD, state.yawDeg)
            val cmd = VelCmd(bf, br, bd, c.spec.yawRate)
            lastSpec = c.spec
            // committed candidates always exceed stallEps (filtered above): real motion.
            behavior = Behavior.CRUISE
            stallSinceMs = null; lookSinceMs = null
            return PlanOutput(
                cmd = cmd,
                behavior = behavior,
                chosen = cap(c.worldPoints),
                backup = backupLine(pc, vn, ve),
                candidates = loggedCandidates,
                tag = "cruise: primitive#" + c.index +
                    " v=" + "%.2f".format(hypot(vn.toDouble(), ve.toDouble())) + " m/s",
            )
        }

        // nothing committable: brake to hover, run the behaviour state machine, honest tag.
        advanceStall(nowMs)
        val noSafe = "no-committable-candidate: brake to hover"
        return when (behavior) {
            Behavior.LOOK -> PlanOutput(VelCmd(0f, 0f, 0f, cfg.lookYawRateDps), Behavior.LOOK, null, null,
                loggedCandidates, "look: yaw-scan +${cfg.lookYawRateDps} deg/s, $noSafe")
            Behavior.STUCK -> PlanOutput(VelCmd.ZERO, Behavior.STUCK, null, null,
                loggedCandidates, "stuck: $noSafe for > look+stuck timeouts")
            else -> PlanOutput(VelCmd.ZERO, Behavior.CRUISE, null, null,
                loggedCandidates, "stall: $noSafe")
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

    /** Centre of the fine cell containing the given world point (matches the cell-list frame). */
    private fun cellCentre(n: Float, e: Float, d: Float): FloatArray {
        val c = cfg.cell
        return floatArrayOf(
            kotlin.math.floor(n / c) * c + c / 2f,
            kotlin.math.floor(e / c) * c + c / 2f,
            kotlin.math.floor(d / c) * c + c / 2f,
        )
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

    private companion object {
        /** Round-6 start-bubble backstop: past-commit-slice samples keep this from OCC space. */
        const val BUBBLE_MIN_CLEAR_M = 0.30f
        /**
         * Round-6 envelope gate: every motion survivor is envelope-checked until one commits
         * (survivors <= 135 primitives, so this cap is never binding — measured worst case
         * ~0.9 ms/tick crowded with envelope ON, well inside the 3 ms eval mean budget and the
         * 30 ms phone budget). A survivor is NEVER committed unchecked; all-fail = honest stall.
         */
        const val CONTACT_GATE_TOP_K = 135
    }
}
