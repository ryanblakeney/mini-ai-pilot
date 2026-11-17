package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.plan3d.Box
import com.ryan.dronerelay.pilot.plan3d.minBoxClearance
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.ceil
import kotlin.math.hypot
import kotlin.math.min

/**
 * PLAN-3D FIX D regression fixtures (t_bd5a3add smokes, 2026-11-17).
 *
 * D1 (smoke 2): the commit gate checked only the CHOSEN motion polyline against the crash
 * envelope; seed 5000 committed a candidate whose every chosen point kept >= 0.65 m of the
 * true box AABBs while its BACKUP braking line braked past a thin pole at 0.60 m — the
 * verdict monitors the true pose and a committed backup is part of the promise. The gate now
 * rejects (rejContact++) a candidate unless BOTH polylines keep crashContactM from OCC space.
 *
 * D2 (smoke 3): the eval verdict fires at true clearance 0.65 but the Blocks controller
 * realizes ~0.3-0.5 m of execution error, so the runner now PLANS at 0.95 (--plan-contact-m).
 * The margin-0.95 fixtures below keep the round-6 envelope geometries solvable and assert the
 * stronger per-point invariant on BOTH committed polylines.
 */
class Plan3dBackupEnvelopeTest {

    // ---- smoke2 signature fixture: thin 1-cell pole, pose/legal-motion/illegal-brake ----
    // Sweep-derived: spec fwd=1.5 right=0.4 from pose (2.25,-0.2) yaw 30 deg: motion polyline
    // min clearance 0.7177 m (legal at 0.65), braking line grazes the pole corner at 0.6399 m.
    private val c1Pole = listOf(Box(1.875f, 0.875f, -1.375f, 0.25f, 0.25f, 3.25f))  // n[1.75,2) e[0.75,1)

    private fun c1Grid(): TestGrid {
        val g = FixtureGrids.freeRoom()
        g.box(1.75f, 2.0f, 0.75f, 1.0f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        return g
    }

    /** Mirror of PilotPlanner.backupLine (same L=0.4, a=2.0, same 0.25 m sampling). */
    private fun backupLine(commit: RoutePoint, velN: Float, velE: Float): List<RoutePoint> {
        val cfg = PlanConfig()
        val v = hypot(velN.toDouble(), velE.toDouble()).toFloat()
        val len = v * cfg.latencyS + v * v / (2f * cfg.brakeAccel)
        if (len < 1e-4f) return listOf(commit, commit)
        val ux = velN / v; val ue = velE / v
        val n = min(32, maxOf(2, (len / 0.25f).toInt() + 1))
        return (0 until n).map { i ->
            val t = len * i / (n - 1)
            RoutePoint(commit.north + t * ux, commit.east + t * ue, commit.down)
        }
    }

    /** TRUE point->box-AABB min over every polyline point AND every segment (0.05 m probe). */
    private fun trueClear(pts: List<RoutePoint>, boxes: List<Box>): Float {
        var m = Float.MAX_VALUE
        for (i in pts.indices) {
            m = min(m, minBoxClearance(pts[i].north, pts[i].east, pts[i].down, boxes))
            if (i > 0) {
                val a = pts[i - 1]; val b = pts[i]
                val steps = maxOf(1, ceil(hypot((b.north - a.north).toDouble(), (b.east - a.east).toDouble()) / 0.05).toInt())
                for (s in 1 until steps) {
                    val t = s / steps.toFloat()
                    m = min(m, minBoxClearance(a.north + t * (b.north - a.north), a.east + t * (b.east - a.east), a.down, boxes))
                }
            }
        }
        return m
    }

    /** The smoke2 signature exists: motion legal at 0.65, braking line in the 0.60..0.64 band, and legacy backupSafe signs it off. */
    @Test fun smoke2Signature_motionLegalButBackupViolates() {
        val g = c1Grid()
        val pose = RoutePoint(2.25f, -0.2f, -1f)
        val cand = PrimitiveLibrary(PlanConfig()).forYaw(30f, pose).first {
            it.spec == PrimitiveSpec(1.5f, 0.4f, 0f, 0f)
        }
        val wp = cand.worldPoints
        val pc = wp[5]   // commitIdx = commitSliceS/dtS = 5
        val vn = (pc.north - wp[0].north) / 0.5f
        val ve = (pc.east - wp[0].east) / 0.5f
        assertTrue("violator's motion polyline must be legal at 0.65 (that is the trap)",
            CrashEnvelope.polylineClear(g, wp, 0.65f, 0L, 0.25f))
        val bk = backupLine(pc, vn, ve)
        assertTrue("braking line must violate the 0.65 OCC envelope",
            !CrashEnvelope.polylineClear(g, bk, 0.65f, 0L, 0.25f))
        val clr = trueClear(bk, c1Pole)
        assertTrue("braking line must pass the thin pole at true clearance in the smoke2 band [0.60,0.64], got %.3f".format(clr),
            clr >= 0.60f && clr <= 0.64f)
        assertTrue("the legacy RyanSafeCheck brake check signs this line off (0.3 m centre corridor) — why the envelope leaked",
            RyanSafeCheck().backupSafe(g, pc.north, pc.east, pc.down, vn, ve, 0f, 0L))
    }

    /** The FIX D gate rejects the smoke2 candidate; whatever commits keeps BOTH polylines legal. */
    @Test fun backupGateRejectsSmoke2Candidate_gateOffLeaks() {
        val g = c1Grid()
        val st = robotAt(2.25f, -0.2f, -1f).copy(yawDeg = 30f)
        // gate OFF (pre-FIX-D behaviour): document the leak on this same pose
        val outOff = PilotPlanner(g, PlanConfig(), RyanAstar(), RyanSafeCheck()) { 0L }
            .planDetailed(st, 6f, 6f, -1f, 0L)
        assertNotNull("gate-OFF baseline must commit something at this pose", outOff.chosen)
        val bkOff = outOff.backup ?: emptyList()
        val cOff = trueClear(bkOff, c1Pole)
        println("backupGate OFF: tag=${outOff.tag} chosen_clr=%.3f backup_clr=%.3f".format(trueClear(outOff.chosen!!, c1Pole), cOff))
        assertTrue("gate-OFF committed backup must reproduce the smoke2 leak (< 0.65 m), got %.3f".format(cOff), cOff < 0.65f)
        // gate ON: the violator cannot commit; every committed point of BOTH polylines keeps 0.65
        val planner = PilotPlanner(g, PlanConfig(crashContactM = 0.65f), RyanAstar(), RyanSafeCheck()) { 0L }
        val outOn = planner.planDetailed(st, 6f, 6f, -1f, 0L)
        println("backupGate ON : tag=${outOn.tag} rejContact=${planner.rejContact}")
        assertTrue("envelope gate must reject at least one survivor this cycle (rejContact)", planner.rejContact >= 1)
        outOn.chosen?.let {
            assertTrue("committed chosen must keep >= 0.65 true clearance, got %.3f".format(trueClear(it, c1Pole)),
                trueClear(it, c1Pole) >= 0.649f)
        }
        outOn.backup?.let {
            assertTrue("committed BACKUP must keep >= 0.65 true clearance, got %.3f".format(trueClear(it, c1Pole)),
                trueClear(it, c1Pole) >= 0.649f)
        }
    }

    // ---- C2: round-6 envelope geometries at the runner's 0.95 PLAN margin ----
    private val margin95 = PlanConfig(crashContactM = 0.95f)

    private class Walk(val arrived: Boolean, val n: Float, val minClr: Float, val worst: String, val committed: Int)

    /** Same dynamics as the frozen round-6 walks, but tracks BOTH committed polylines. */
    private fun walkBoth(g: TestGrid, boxes: List<Box>, cfg: PlanConfig, goalN: Float, goalE: Float, cycles: Int): Walk {
        var t = 0L
        val planner = PilotPlanner(g, cfg, RyanAstar(), RyanSafeCheck()) { t }
        var n = 0f; var e = 0f; var yaw = 0f
        var arrived = false; var committed = 0
        var minClr = Float.MAX_VALUE; var worst = "-"
        for (i in 0 until cycles) {
            val st = robotAt(n, e, -1f).copy(yawDeg = yaw)
            val o = planner.planDetailed(st, goalN, goalE, -1f, t)
            o.chosen?.let { ch ->
                committed++
                assertNeverCrossesOccupied(ch, g, "cycle $i chosen")
                o.backup?.let { assertNeverCrossesOccupied(it, g, "cycle $i backup") }
                for ((tag, pts) in listOf("chosen" to ch, "backup" to o.backup.orEmpty())) {
                    for (p in pts) {
                        val c = minBoxClearance(p.north, p.east, p.down, boxes)
                        if (c < minClr) { minClr = c; worst = "cycle $i $tag p=(" + "%.2f".format(p.north) + "," + "%.2f".format(p.east) + ")" }
                    }
                }
            }
            if (o.behavior == Behavior.ARRIVE) { arrived = true; break }
            val (vn, ve) = Geo.bodyToNe(o.cmd.fwd, o.cmd.right, yaw)
            n += vn * 0.5f; e += ve * 0.5f; yaw += o.cmd.yawRate * 0.5f
            if (yaw >= 360f) yaw -= 360f; if (yaw < 0f) yaw += 360f
            t += 500L
        }
        return Walk(arrived, n, minClr, worst, committed)
    }

    /** Wall + 3 m gap (round-6 geometry unchanged) at the 0.95 plan margin: still solvable,
     *  every chosen AND backup point keeps >= 0.95 TRUE clearance (0.95 cell-volume on cell-tiled
     *  boxes = exactly 0.95 true, CrashEnvelope coverage note). */
    @Test fun wallGapAtPlanMargin095_arrivesAndKeeps095OnBothPolylines() {
        val g = FixtureGrids.freeRoom()
        g.box(4.0f, 4.25f, -5.0f, 0.5f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        g.box(4.0f, 4.25f, 3.5f, 5.0f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        val boxes = listOf(
            Box(4.125f, -2.25f, -1.375f, 0.25f, 5.5f, 3.25f),
            Box(4.125f, 4.25f, -1.375f, 0.25f, 1.5f, 3.25f),
        )
        val w = walkBoth(g, boxes, margin95, 6f, 2f, cycles = 160)
        println("wallGap M0.95: min_clr=${"%.3f".format(w.minClr)} at ${w.worst} arrived=${w.arrived} n=${"%.2f".format(w.n)} c=${w.committed}")
        assertTrue("every chosen AND backup point must keep >= 0.95 m from the true AABBs (worst ${"%.3f".format(w.minClr)} at ${w.worst})",
            w.minClr >= 0.949f)
        assertTrue("fixture must stay solvable at the plan margin: arrived=${w.arrived}, final n=${"%.2f".format(w.n)} m",
            w.arrived || w.n >= 5.0f)
    }

    /** Thin pole offset (round-6 geometry unchanged) at the 0.95 plan margin. */
    @Test fun thinPoleAtPlanMargin095_staysSafe() {
        val g = FixtureGrids.freeRoom()
        g.box(2.0f, 2.25f, -1.0f, 1.25f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        val pole = listOf(Box(2.125f, 0.125f, -1.375f, 0.25f, 2.25f, 3.25f))
        val w = walkBoth(g, pole, margin95, 6f, 0f, cycles = 160)
        println("thinPole M0.95: min_clr=${"%.3f".format(w.minClr)} at ${w.worst} arrived=${w.arrived} n=${"%.2f".format(w.n)} c=${w.committed}")
        assertTrue("every chosen AND backup point must keep >= 0.95 m from the true AABBs (worst ${"%.3f".format(w.minClr)} at ${w.worst})",
            w.minClr >= 0.949f)
        assertTrue("fixture must stay solvable at the plan margin: arrived=${w.arrived}, final n=${"%.2f".format(w.n)} m",
            w.arrived || w.n >= 5.0f)
    }
}
