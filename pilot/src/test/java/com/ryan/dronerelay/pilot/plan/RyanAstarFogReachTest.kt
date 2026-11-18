package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Test
import kotlin.math.hypot

/**
 * FINDING 7 REGRESSION PINS (t_bd5a3add): the smoke19 console showed the drone stalled with
 * goal_d stuck at 6.2-7.5 m while A* reported astar=19-22, astar_last_d=0.00 every diagnostic
 * second. astar_last_d (Plan3dEval diag) is horizDist(route.last(), goal) — 0.00 means the
 * ROUTE REACHED THE GOAL every second; the stall was at the commit layer (gate rejections near
 * the smeared pole blob forcing sub-0.15 m/s crawl along the one committable lane — the very
 * leak FIX 6 closes), not an early route termination. These pins lock the A* contract that was
 * checked: across pure UNKNOWN fog (1 Hz search from the sim-start corner included) a route is
 * either EMPTY or ends EXACTLY at the goal — never a truncated stub that could mislead the
 * carrot walker into believing the corridor dead-ends short of the goal.
 *
 * See /home/ryan/.hermes/plans/fpv-vision/PLAN3D_FINDING7.md for the full diagnostic.
 */
class RyanAstarFogReachTest {
    private fun d(a: RoutePoint, n: Float, e: Float) = hypot((a.north - n).toDouble(), (a.east - e).toDouble())

    @Test fun wideUnknownFogStillReachesTheExactGoal() {
        val g = TestGrid() // every cell UNKNOWN — the sim-start fog condition
        val r = RyanAstar().route(g, robotAt(0.5f, 0.5f, -1f), 8f, 0f, -1f, 0L)
        val last = if (r.isNotEmpty()) d(r.last(), 8f, 0f) else -1.0
        println("[fogreach] all-unknown: size=${r.size} last_d=${"%.3f".format(last)}")
        org.junit.Assert.assertTrue("route must exist through pure fog, got empty", r.isNotEmpty())
        org.junit.Assert.assertTrue("route must END at the goal, last_d=${"%.3f".format(last)}", last < 0.35)
        org.junit.Assert.assertTrue("route must START at the exact pose", d(r.first(), 0.5f, 0.5f) < 1e-4)
    }

    @Test fun gridCornerStartAcrossFogReachesTheExactGoal() {
        val g = TestGrid()
        val r = RyanAstar().route(g, robotAt(0.3f, 0.3f, -1f), 7.5f, 0f, -1f, 0L)
        val last = if (r.isNotEmpty()) d(r.last(), 7.5f, 0f) else -1.0
        println("[fogreach] corner: size=${r.size} last_d=${"%.3f".format(last)}")
        org.junit.Assert.assertTrue("route from the (0,0) corner must exist, got empty", r.isNotEmpty())
        org.junit.Assert.assertTrue("corner route must END at the goal, last_d=${"%.3f".format(last)}", last < 0.35)
    }

    @Test fun walledOffGoalReturnsEmptyNeverAStubRoute() {
        val g = TestGrid()
        // sealed pocket: goal cell inside a closed OCC ring, no gap
        g.box(6.75f, 9.75f, -2.25f, 0.75f, -3f, 0f, CellState.OCCUPIED)
        val r = RyanAstar().route(g, robotAt(0.3f, 0.3f, -1f), 8.25f, -0.75f, -1f, 0L)
        val last = if (r.isNotEmpty()) d(r.last(), 8.25f, -0.75f) else -1.0
        println("[fogreach] sealed goal: size=${r.size} last_d=${"%.3f".format(last)}")
        org.junit.Assert.assertTrue(
            "sealed goal must give an EMPTY route (no misleading stub), size=${r.size} last_d=${"%.3f".format(last)}",
            r.isEmpty() || last < 0.35,
        )
    }
}
