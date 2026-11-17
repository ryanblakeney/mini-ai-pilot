package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

/**
 * PLAN-3D round 5, S1 'wall-front stall' (live seed 5000, /tmp/plan3d_exp1: after cruising
 * 7.5 -> 6.7 m the drone froze at a wall ~1.2 m ahead, every cycle tagging
 * "cruise: primitive#13 v=0.00 m/s" — the zero-motion HOVER candidate was committable and its
 * constant baseline score (progress 0, look-where-you-fly 1, smoothness 1 against itself) beat
 * every negative/near-zero-progress sidestep the detour route needed; LOOK never yaw-scanned
 * and the verdict was stuck_12s with free sides).
 *
 * Pre-fix reproduction on this fixture: the planner sidesteps east to (0.00, 2.64) in ~8 s,
 * then commits #13 v=0.00 every cycle from t=8.0 s to the end while LOOK/STUCK accumulate —
 * exactly the live signature.
 */
class Plan3dWallFrontStallTest {
    private fun walk(g: TestGrid, cycles: Int, n0: Float = 0f, e0: Float = 0f, yaw0: Float = 0f):
        List<Pair<com.ryan.dronerelay.pilot.ports.RobotState, PlanOutput>> {
        var t = 0L
        val planner = PilotPlanner(g, PlanConfig(), RyanAstar(), RyanSafeCheck()) { t }
        var n = n0; var e = e0; var yaw = yaw0
        val out = ArrayList<Pair<com.ryan.dronerelay.pilot.ports.RobotState, PlanOutput>>()
        for (i in 0 until cycles) {
            val st = robotAt(n, e, -1f).copy(yawDeg = yaw)
            val o = planner.planDetailed(st, 6f, 1f, -1f, t)
            out.add(st to o)
            o.chosen?.let { assertNeverCrossesOccupied(it, g, "wall-front cycle $i chosen") }
            val (vn, ve) = Geo.bodyToNe(o.cmd.fwd, o.cmd.right, yaw)
            n += vn * 0.5f; e += ve * 0.5f; yaw += o.cmd.yawRate * 0.5f
            if (yaw >= 360f) yaw -= 360f
            t += 500L
        }
        return out
    }

    @Test fun wallFrontCommitsSidestepAndWalksNeverZeroMotion() {
        val run = walk(FixtureGrids.wallFront(), 22)
        val first = run[0].second
        assertNotNull("cycle 0 must commit a motion primitive", first.chosen)
        val c0 = first.chosen!!
        assertTrue("cycle 0 must commit an EAST SIDESTEP (goal line is blocked by the wall): " +
            "dN=${c0.last().north - c0.first().north} dE=${c0.last().east - c0.first().east}",
            c0.last().east - c0.first().east > 0.5f && kotlin.math.abs(c0.last().north - c0.first().north) < 0.1f)
        for ((i, step) in run.withIndex()) {
            val ch = step.second.chosen
            assertNotNull("cycle $i must commit a real motion, not the old v=0.00 hover", ch)
            val p0 = ch!!.first(); val p1 = ch.last()
            assertTrue("cycle $i committed a ZERO-MOTION path (the S1 defect): tag=${step.second.tag}",
                hypot((p1.north - p0.north).toDouble(), (p1.east - p0.east).toDouble()) > 0.05)
        }
        val (poseN, poseE) = run.last().first.north to run.last().first.east
        assertTrue("the walk must clear the wall's east edge (e>=3.25 m), got e=$poseE", poseE >= 3.25f)
        assertTrue("the walk must have turned north past the wall (n>=0.5 m), got n=$poseN", poseN >= 0.5f)
        val d0 = hypot((6f - 0f).toDouble(), (1f - 0f).toDouble())
        val d1 = hypot((6f - poseN).toDouble(), (1f - poseE).toDouble())
        assertTrue("net progress toward the goal: start ${"%.2f".format(d0)} m -> end ${"%.2f".format(d1)} m", d1 < d0)
    }
}
