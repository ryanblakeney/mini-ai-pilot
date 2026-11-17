package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

/**
 * FIX 1 (t_bd5a3add smoke15 deadlock at --plan-contact-m 0.9): the A* inflation must be at
 * least as wide as the primitive commit gate (CrashEnvelope at cfg.crashContactM in
 * PilotPlanner). With pathMargin 0.5 inflation ONLY, the route threaded lanes whose forward
 * primitives the envelope gate could never commit (0/108 committable at margins 0.9-1.1 in
 * the sweep fixtures -> permanent stuck). RyanAstar therefore inflates by
 * max(pathMargin, crashContactM); with the frozen default crashContactM = 0 the search is
 * byte-identical to before (the five RyanAstarStep* contract tests pin that).
 */
class RyanAstarMarginGateTest {

    // One-cell-thick pole: OCCUPIED n [3.0,3.25) x e [0.0,0.25), cell centre (3.125, 0.125).
    // The (0,0) -> (6,0) run must pass it on either side.
    private fun poleField(): TestGrid {
        val g = FixtureGrids.freeRoom()
        g.box(3.0f, 3.25f, 0.0f, 0.25f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        return g
    }

    /** Min centre-distance from the route (exact start/goal skipped: both forced passable). */
    private fun minDistToPole(route: List<RoutePoint>): Float =
        route.drop(1).dropLast(1)
            .minOf { hypot((it.north - 3.125).toDouble(), (it.east - 0.125).toDouble()).toFloat() }

    @Test fun crashContactMarginBendsTheRouteOutOfTheCommitEnvelopesWay() {
        val g = poleField()
        val start = robotAt(0f, 0f, -1f)
        val base = RyanAstar().route(g, start, 6f, 0f, -1f, 0L)
        assertRouteReaches(base, 6f, 0f, "margin-gate baseline")
        assertNeverCrossesOccupied(base, g, "margin-gate baseline")

        val wide = RyanAstar(PlanConfig(crashContactM = 0.9f)).route(g, start, 6f, 0f, -1f, 0L)
        assertRouteReaches(wide, 6f, 0f, "margin-gate 0.9")
        assertNeverCrossesOccupied(wide, g, "margin-gate 0.9")

        val dBase = minDistToPole(base)
        val dWide = minDistToPole(wide)
        assertTrue("with pathMargin 0.5 only the route threads ${"%.3f".format(dBase)} m from the " +
            "pole centre — closer than a 0.9 m commit gate would ever sign off", dBase < 0.9f)
        assertTrue("with crashContactM 0.9 the route must bend to >= 0.9 m centre distance " +
            "from the pole (got ${"%.3f".format(dWide)} m)", dWide >= 0.9f)
    }

    @Test fun defaultConfigRouteIsUnchangedByTheFix() {
        // crashContactM defaults to 0 -> routeMargin == pathMargin: the wide-planner result
        // must equal the baseline exactly (frozen contract behaviour, no silent inflation).
        val g = poleField()
        val start = robotAt(0f, 0f, -1f)
        val base = RyanAstar().route(g, start, 6f, 0f, -1f, 0L)
        val explicit = RyanAstar(PlanConfig(crashContactM = 0f)).route(g, start, 6f, 0f, -1f, 0L)
        assertTrue("default and explicit crashContactM=0 routes must be identical", base == explicit)
    }
}
