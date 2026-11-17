package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.ports.RobotState
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.hypot

/**
 * PLAN-3D round 5: the cell-list margin-tie deadlock (the deeper half of the live S1
 * 'wall-front stall' rejCollide=45/0/0/0 with free sides, and the final stall of live seeds
 * 5002/5004 whose LOOK window never regained a committable candidate) plus the S2 fog-drift
 * investigation numbers.
 *
 * Deadlock mechanism: a primitive's inflated cell list contains every OCC cell within
 * pathMargin (0.5 m, INCLUSIVE) of any swept sample — including the start cell centre. Once
 * a walk parks the pose so an OCC cell centre is exactly <= 0.5 m from its start cell centre
 * (A* coarse routing keeps the centreline just over 0.5 m away and quantization lands the pose
 * right on the tie), that OCC cell sits in EVERY candidate's list in EVERY yaw bin: 135/135
 * collide, LOOK can never clear it, STUCK forever. Offline repro: wallFront walk froze at
 * pose (1.065, 3.30) — wall cell centre exactly 0.50 m east of the start centre — after the
 * hover-commit fix had already restored honest motion.
 */
class Plan3dMarginTrapTest {
    private val goal = RoutePoint(6f, 1f, -1f)

    private fun robot(n: Float, e: Float, yaw: Float = 0f): RobotState =
        robotAt(n, e, -1f).copy(yawDeg = yaw)

    @Test fun marginTrapPoseStillCommitsSidestep() {
        val g = FixtureGrids.wallFront()
        var t = 0L
        val planner = PilotPlanner(g, PlanConfig(), RyanAstar(), RyanSafeCheck()) { t }
        // the frozen corner pose: start cell centre (1.125, 3.375), wall cell centre
        // (1.125, 2.875) exactly 0.50 m away -> pre-fix every cell list contains it.
        val out = planner.planDetailed(robot(1.065f, 3.30f), goal.north, goal.east, goal.down, 0L)
        val ch = out.chosen
        assertNotNull("the margin-tie pose must commit a real motion (pre-fix: all 135 candidates " +
            "rejected as rejCollide in every yaw bin, LOOK useless): tag=${out.tag}", ch)
        assertTrue("committed path must actually move",
            hypot((ch!!.last().north - ch.first().north).toDouble(),
                (ch.last().east - ch.first().east).toDouble()) > 0.05)
        assertNeverCrossesOccupied(ch, g, "trap-pose chosen")
        // and the full wallFront walk now REACHES: sidestep, around the east edge, north to goal.
        var n = 0f; var e = 0f; var yaw = 0f; var arrived = false
        t = 1000L   // keep the injected clock monotone across the two phases
        for (i in 0 until 60) {
            val o = planner.planDetailed(robot(n, e, yaw), goal.north, goal.east, goal.down, t)
            o.chosen?.let { assertNeverCrossesOccupied(it, g, "trap walk cycle $i") }
            if (o.behavior == Behavior.ARRIVE) { arrived = true; break }
            val (vn, ve) = Geo.bodyToNe(o.cmd.fwd, o.cmd.right, yaw)
            n += vn * 0.5f; e += ve * 0.5f; yaw += o.cmd.yawRate * 0.5f
            t += 500L
        }
        assertTrue("wallFront walk must ARRIVE within 30 s (pose ($n, $e), goal dist " +
            "%.2f m)".format(hypot((goal.north - n).toDouble(), (goal.east - e).toDouble())), arrived)
    }

    @Test fun thinWallPunchThroughStillRejected() {
        val g = FixtureGrids.freeRoom()
        // one-cell-thick wall at north [0.5, 0.75): pose start centre (0.125) is exactly 0.5 m
        // from the wall cell centre (0.625) -> the start bubble wraps it, but punching THROUGH
        // the thin wall must still be rejected by the per-sample backstop.
        g.box(0.5f, 0.75f, -5f, 5f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        var t = 0L
        val planner = PilotPlanner(g, PlanConfig(), RyanAstar(), RyanSafeCheck()) { t }
        val out = planner.planDetailed(robot(0.1f, 0f), 6f, 0f, -1f, 0L)
        // Whatever commits (the heading-toward-wall speed rule may honestly stall the pose
        // instead), nothing that commits may cross or punch the thin wall.
        out.chosen?.let { assertNeverCrossesOccupied(it, g, "thin-wall adjacent chosen") }
        assertTrue("no forward motion may be committed into the thin wall (tag=${out.tag})",
            out.chosen == null || out.cmd.fwd < 0.1f)
    }

    /**
     * S2 'fog drift' investigation (live 5001 drifted 5.9 m east over 21 s). Offline verdict on
     * THIS fog fixture: the A* route does NOT wander when a straight corridor exists — over a
     * 40-cycle walk (fake camera painting a 2.25 m free disc at every pose) lateral deviation
     * from the straight start->goal line stays 0.00 m (gate: 2 m) and the drone covers >= 8 m
     * north of the 10 m run in 20 s. The live drift decomposes into legitimate A* avoidance of
     * seed 5001's obstacle cluster straddling the goal axis plus the stall/overshoot pathology
     * this round fixed; no carrot/route retune was justified by the fixture numbers.
     */
    @Test fun fogCorridorWalkKeepsStraightLine() {
        val g = FixtureGrids.fogPoleField()
        var t = 0L
        val planner = PilotPlanner(g, PlanConfig(), RyanAstar(), RyanSafeCheck()) { t }
        var n = 0f; var e = 0f; var yaw = 0f
        var maxEast = 0f
        val goalN = 10f
        for (i in 0 until 40) {
            val out = planner.planDetailed(robot(n, e, yaw), goalN, 0f, -1f, t)
            out.chosen?.let { assertNeverCrossesOccupied(it, g, "fog cycle $i chosen") }
            maxEast = max(maxEast, abs(e))
            val (vn, ve) = Geo.bodyToNe(out.cmd.fwd, out.cmd.right, yaw)
            n += vn * 0.5f; e += ve * 0.5f; yaw += out.cmd.yawRate * 0.5f
            // fake camera: UNKNOWN cells inside 2.25 m of the new pose become FREE (OCC wins)
            var ci = kotlin.math.floor((n - 2.25f) / 0.25f).toInt()
            while (ci * 0.25f <= n + 2.25f) {
                var cj = kotlin.math.floor((e - 2.25f) / 0.25f).toInt()
                while (cj * 0.25f <= e + 2.25f) {
                    val cn = ci * 0.25f + 0.125f; val ce = cj * 0.25f + 0.125f
                    val dn = cn - n; val de = ce - e
                    if (dn * dn + de * de <= 2.25f * 2.25f &&
                        g.query(cn, ce, -1f, t) == CellState.UNKNOWN) g.set(cn, ce, -1f, CellState.FREE)
                    cj++
                }
                ci++
            }
            t += 500L
        }
        assertTrue("fog walk must not wander: max lateral ${"%.2f".format(maxEast)} m (gate 2 m)", maxEast <= 2f)
        assertTrue("fog walk must make north progress: reached n=${"%.2f".format(n)} m of 10 m (gate 8 m)", n >= 8f)
    }

    private fun max(a: Float, b: Float): Float = if (a > b) a else b
}
