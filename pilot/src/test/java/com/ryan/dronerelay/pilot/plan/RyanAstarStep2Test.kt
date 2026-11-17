package com.ryan.dronerelay.pilot.plan

import org.junit.Test

/**
 * RYAN-ASTAR step 2 — back out of a dead end. Fixture: a stub north of an east-west corridor;
 * start deep in the stub, goal on the far side of the corridor. A greedy "head at the goal"
 * walk rams the stub end wall — real graph search finds the way out.
 * Red until route() stops TODO-ing: work ASTAR_GUIDE.md step 2.
 */
class RyanAstarStep2Test {
    @Test fun routeBacksOutOfTheDeadEndToTheExitSide() {
        val grid = FixtureGrids.deadEnd()
        val route = RyanAstar().route(grid, robotAt(3.5f, 4f, -1f), -3f, -4f, -1f, 0L)
        assertRouteReaches(route, -3f, -4f, "RYAN-ASTAR step2")
        assertNeverCrossesOccupied(route, grid, "RYAN-ASTAR step2")
    }
}
