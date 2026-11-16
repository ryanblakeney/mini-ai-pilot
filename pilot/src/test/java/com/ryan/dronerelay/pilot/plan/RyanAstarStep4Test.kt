package com.ryan.dronerelay.pilot.plan

import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * RYAN-ASTAR step 4 — the planner must be fast enough to run at 1 Hz with margin, on a
 * 100 x 100 m coarse field, corner to corner: 50 runs, mean <= 10 ms per plan.
 * Red until route() stops TODO-ing: work ASTAR_GUIDE.md step 4.
 */
class RyanAstarStep4Test {
    @Test fun fiftyPlansOnTheHundredMetreFieldAverUnderTenMs() {
        val grid = FixtureGrids.perfField100()
        val planner = RyanAstar()
        val warm = planner.route(grid, robotAt(-45f, -45f, -1f), 45f, 45f, -1f, 0L)
        assertRouteReaches(warm, 45f, 45f, "RYAN-ASTAR step4")
        var totalNs = 0L
        for (i in 0 until 50) {
            val from = robotAt(-45f + i * 0.1f, -45f, -1f)
            val t0 = System.nanoTime()
            planner.route(grid, from, 45f, 45f, -1f, i * 1000L)
            totalNs += System.nanoTime() - t0
        }
        val meanMs = totalNs / 50 / 1_000_000.0
        assertTrue("mean replan ${"%.2f".format(meanMs)} ms over 50 runs (bar: 10 ms)", meanMs <= 10.0)
    }
}
