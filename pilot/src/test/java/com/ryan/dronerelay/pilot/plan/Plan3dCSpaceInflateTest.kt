package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

/**
 * PLAN-3Db step3 (t_2875e54f): range-growing C-space inflation (DROAN-style C-space expansion) of
 * the COARSE occupied cells: r(d) = min(cap 0.50, droneRadius 0.15 + marginBase 0.10 + slope 0.05 * d)
 * with d the horizontal distance from the QUERY ORIGIN (the drone pose) to the occupied cell CENTRE,
 * applied at query/expansion time in the CrashEnvelope coarse window scan and the RyanAstar
 * inflation, flag-gated (cfg.cSpaceInflate). The blocking radius of a cell is max(callerBase, r(d))
 * — the caller's fixed margin stays a floor, so the flag can only ADD blocking. The thin-obstacle
 * arm (ThinBlobClearance requiredM) and the fine-grid crash arm are untouched by this step.
 *
 * Baseline snapshots pinned from the base commit (ec7ff6d, pre-step3 code) via a throwaway probe.
 */
class Plan3dCSpaceInflateTest {

    private val cell = 0.25f
    private val t = 0L

    // OCCUPIED column n [5.75,6.0) x e [0.0,0.25) (fine centre (5.875, 0.125), ~5.9 m from origin).
    private fun colGrid(): TestGrid {
        val g = FixtureGrids.freeRoom()
        g.box(5.75f, 6.0f, 0.0f, 0.25f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        return g
    }

    private fun boxAt(n0: Float): TestGrid {
        val g = FixtureGrids.freeRoom()
        g.box(n0, n0 + 0.25f, 0.0f, 0.25f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        return g
    }

    private fun fmt(r: List<RoutePoint>): String =
        r.joinToString(";") { "%.3f,%.3f".format(it.north, it.east) }

    // ---- base-commit snapshots (pre-step3 code, verified by probe at ec7ff6d) ----
    private val astarDefault = "0.000,0.000;0.750,0.250;1.250,0.250;1.750,0.250;2.250,0.250;2.750,0.250;3.250,0.250;" +
        "3.750,0.250;4.250,0.250;4.750,0.250;5.250,0.250;5.750,0.750;6.250,0.750;6.750,0.250;7.250,0.250;" +
        "7.750,0.250;8.250,0.250;8.000,0.000"
    private val astarM025 = "0.000,0.000;0.750,0.250;1.250,0.250;1.750,0.250;2.250,0.250;2.750,0.250;3.250,0.250;" +
        "3.750,0.250;4.250,0.250;4.750,0.250;5.250,0.250;5.750,0.750;6.250,0.250;6.750,0.250;7.250,0.250;" +
        "7.750,0.250;8.250,0.250;8.000,0.000"
    private val astarWallGap = "0.000,0.000;0.750,0.750;1.250,1.250;1.750,1.750;2.250,1.750;2.750,1.750;3.250,1.750;" +
        "3.750,1.750;4.250,1.750;4.750,1.750;5.250,1.750;5.750,1.750;6.250,1.750;6.000,1.750"

    // --------------------------------------------------------------- (a) flag-off parity
    @Test fun flagOffParityWithBaseSnapshots() {
        // RyanAstar: flag OFF must equal the pinned pre-step3 routes exactly (both margin regimes),
        // and the FLAG-ON default config equals the base too (routeMargin 0.5 >= cap 0.5 => the
        // range term can never exceed the frozen fixed inflation — max(floor, r) never lifts).
        assertEquals("flag-off default-margin route must equal the base snapshot", astarDefault,
            fmt(RyanAstar(PlanConfig(cSpaceInflate = false)).route(colGrid(), robotAt(0f, 0f, -1f), 8f, 0f, -1f, t)))
        assertEquals("flag-off low-margin route must equal the base snapshot", astarM025,
            fmt(RyanAstar(PlanConfig(pathMargin = 0.25f, cSpaceInflate = false)).route(colGrid(), robotAt(0f, 0f, -1f), 8f, 0f, -1f, t)))
        assertEquals("flag-ON default route must equal the base snapshot (cap == pathMargin floor)", astarDefault,
            fmt(RyanAstar().route(colGrid(), robotAt(0f, 0f, -1f), 8f, 0f, -1f, t)))
        assertEquals(astarWallGap,
            fmt(RyanAstar(PlanConfig(cSpaceInflate = false)).route(FixtureGrids.wallWithGap(), robotAt(0f, 0f, -1f), 6f, 1.75f, -1f, t)))
        assertEquals(astarWallGap,
            fmt(RyanAstar(PlanConfig(pathMargin = 0.25f, cSpaceInflate = false)).route(FixtureGrids.wallWithGap(), robotAt(0f, 0f, -1f), 6f, 1.75f, -1f, t)))

        // CrashEnvelope: flag OFF => no expander => the exact old fixed-margin verdicts (base battery).
        val offCs = PlanConfig(cSpaceInflate = false).cSpaceExpander(0f, 0f)
        assertEquals("flag OFF yields no expander (null = frozen call path)", null, offCs)
        val g5 = boxAt(5.0f)
        val battery = listOf(
            Triple(4.65f, 0.3f, true), Triple(4.65f, 0.65f, false),
            Triple(4.95f, 0.3f, false), Triple(4.95f, 0.65f, false),
            Triple(5.05f, 0.3f, false), Triple(5.05f, 0.65f, false),
        )
        for ((n, r, expected) in battery) {
            val old = CrashEnvelope.pointClear(g5, n, 0.125f, -1f, r, t, cell)
            assertEquals("pinned base verdict n=$n r=$r", expected, old)
            assertEquals("flag-off expander call must equal the old call (n=$n r=$r)", old,
                CrashEnvelope.pointClear(g5, n, 0.125f, -1f, r, t, cell, offCs))
        }
        assertTrue(CrashEnvelope.pointClear(boxAt(1.0f), 0.65f, 0.125f, -1f, 0.3f, t, cell))
        assertTrue(CrashEnvelope.pointClear(boxAt(20.0f), 19.65f, 0.125f, -1f, 0.3f, t, cell))
        assertTrue(CrashEnvelope.pointClear(boxAt(20.0f), 19.40f, 0.125f, -1f, 0.3f, t, cell))
    }

    // ------------------------------------------------- (b) margin at range: veto flips at 5 m
    @Test fun boxAt5mVetoedByRangeMarginFlagOn() {
        val cs = PlanConfig().cSpaceExpander(0f, 0f)!!
        // formula sanity (cell-centre d): r(5)=0.50 exactly at the cap; r(1)=0.30; r(0)=0.25.
        assertEquals(0.25f, cs.radiusAt(0f, 0f), 1e-5f)
        assertEquals(0.25f + 0.05f * hypot(1.125 - 0.0, 0.125 - 0.0).toFloat(), cs.radiusAt(1.125f, 0.125f), 1e-4f)
        assertEquals(0.50f, cs.radiusAt(5.125f, 0.125f), 1e-6f)   // 0.15+0.10+0.05*5.126 = 0.506 -> cap 0.50

        val g5 = boxAt(5.0f)
        // candidate point 0.35 m outside the GT box FACE (cell face at n=5.0, point at n=4.65),
        // caller base margin 0.3 (the bubble arm's yardstick): flag OFF PASSES (0.35 > 0.30),
        // flag ON VETOES — r(5.126)=0.50 >= 0.35.
        assertTrue("flag-off (null expander) must pass: 0.35 > base 0.3",
            CrashEnvelope.pointClear(g5, 4.65f, 0.125f, -1f, 0.3f, t, cell))
        assertFalse("flag ON must veto via the range-growing margin r(5)=0.50",
            CrashEnvelope.pointClear(g5, 4.65f, 0.125f, -1f, 0.3f, t, cell, cs))
        // polyline form, same flip through polylineClear (all samples outside the base 0.3 bubble):
        val leg = listOf(RoutePoint(4.25f, 0.125f, -1f), RoutePoint(4.65f, 0.125f, -1f), RoutePoint(4.68f, 0.125f, -1f))
        assertTrue(CrashEnvelope.polylineClear(g5, leg, 0.3f, t, cell))
        assertFalse(CrashEnvelope.polylineClear(g5, leg, 0.3f, t, cell, cs))
        // at 1 m the SAME 0.35 offset stays clear with the flag ON: r(1.13)~0.30 < 0.35 — the veto
        // is the RANGE-GROWING margin, not a flat one.
        val g1 = boxAt(1.0f)
        assertTrue("r(1m)~0.30 must NOT veto the same-offset point at short range",
            CrashEnvelope.pointClear(g1, 0.65f, 0.125f, -1f, 0.3f, t, cell, cs))
    }

    // ------------------------------ (c) A* never expands a node inside the range-inflated ring
    @Test fun astarExpansionRespectsRangeGrowingInflation() {
        val g = colGrid()
        val from = robotAt(0f, 0f, -1f)
        val off = PlanConfig(pathMargin = 0.25f, cSpaceInflate = false)
        val on = PlanConfig(pathMargin = 0.25f)          // flag default ON; fixed floor 0.25 < cap 0.5
        val offRoute = RyanAstar(off).route(g, from, 8f, 0f, -1f, t)
        val onRoute = RyanAstar(on).route(g, from, 8f, 0f, -1f, t)
        assertEquals(astarM025, fmt(offRoute))
        assertRouteReaches(onRoute, 8f, 0f, "cspace-on low-margin route")
        assertNeverCrossesOccupied(onRoute, g, "cspace-on low-margin route")

        // The range-dependent inflation is OBSERVABLE in the path: the flag-off route runs a coarse
        // waypoint through the ring between the old fixed inflation (0.25) and r(d) (0.50 at ~5.9 m).
        val occN = 5.875f; val occE = 0.125f
        fun ringHits(route: List<RoutePoint>): List<RoutePoint> =
            route.drop(1).dropLast(1).filter {
                val d = hypot((it.north - occN).toDouble(), (it.east - occE).toDouble()).toFloat()
                d > 0.25f + 1e-6f && d < 0.5f - 1e-6f
            }
        assertTrue("flag-off baseline must thread the (0.25, 0.5) ring (proves the ring is traversable pre-step3)",
            ringHits(offRoute).isNotEmpty())
        // flag ON: no expanded waypoint sits within r(d) of the occupied cell CENTRE beyond what the
        // old fixed inflation already blocked — the (0.25, 0.5) ring is empty of waypoints.
        assertEquals("flag-ON route must not expand inside the range-inflated ring: ${ringHits(onRoute)}",
            emptyList<RoutePoint>(), ringHits(onRoute))
        assertNotEquals("the inflation must bend the route (observable)", fmt(offRoute), fmt(onRoute))
    }

    // --------------------------------------------------------------- (d) cap respected at range
    @Test fun inflationIsCappedAtLargeRange() {
        val cs = PlanConfig().cSpaceExpander(0f, 0f)!!
        assertEquals("formula 0.25+0.05*20.13=1.26 must clamp to the cap", 0.50f, cs.radiusAt(20.125f, 0.125f), 1e-6f)
        val g20 = boxAt(20.0f)
        // 0.35 outside the far face: inflated (r=cap 0.50) vetoes...
        assertFalse(CrashEnvelope.pointClear(g20, 19.65f, 0.125f, -1f, 0.3f, t, cell, cs))
        // ...but a point 0.60 outside stays clear: an UNCAPPED r(20) = 1.26 would have vetoed it.
        assertTrue("cap 0.50 must stop the growth — 0.60 clearance at 20 m passes",
            CrashEnvelope.pointClear(g20, 19.40f, 0.125f, -1f, 0.3f, t, cell, cs))
        // and a bigger caller base still dominates (max floor, never a shrink): base 0.65 vetoes.
        assertFalse(CrashEnvelope.pointClear(g20, 19.40f, 0.125f, -1f, 0.65f, t, cell, cs))
    }
}
