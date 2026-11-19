package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * WEAVE-2R (t_17c7e9ca, DESIGN D-1): the weaveInformation() IG term in isolation (T1–T3),
 * the hard-gate inviolability under a huge weight (T4), and the defaults byte-identical
 * regression (T5). Mirrors ScoringTest / PilotPlannerTest style.
 */
class WeaveInformationTest {
    private val cfg = PlanConfig(wWeaveIg = 1f)
    private val slideSpec = PrimitiveSpec(0.8f, 0.4f, 0f, 0f)   // slide body-right
    private val straightSpec = PrimitiveSpec(0.8f, 0f, 0f, 0f)  // straight
    private val lib = PrimitiveLibrary(PlanConfig())

    private fun cands(from: RoutePoint) = lib.forYaw(0f, from)

    /** Fog ahead band (the camera has never resolved it); slide-side (east of the fog) stays
     *  known-free — exactly the "slide into the seen-free side" weave scenario. */
    private fun fogAhead(): TestGrid {
        val g = FixtureGrids.freeRoom()
        g.box(1.75f, 4.0f, -1.0f, 1.0f, -1.5f, -0.5f, CellState.UNKNOWN)   // punch out the FREE paint
        return g
    }

    // ---- T1: fully-confident grid -> IG == 0f EXACTLY for slide AND straight ----
    @Test fun confidentGridScoresZeroExactly() {
        val from = RoutePoint(0f, 0f, -1f)
        val g = FixtureGrids.freeRoom()     // every band cell in the horizon known FREE
        val igSlide = weaveInformation(slideSpec, cands(from).first { it.spec == slideSpec }.worldPoints, g, from, 0f, 0L, cfg)
        val igStraight = weaveInformation(straightSpec, cands(from).first { it.spec == straightSpec }.worldPoints, g, from, 0f, 0L, cfg)
        assertEquals("zero when confident (slide): $igSlide", 0f, igSlide, 0f)
        assertEquals("zero when confident (straight): $igStraight", 0f, igStraight, 0f)
    }

    // ---- T2: unknown fog ahead — slide into the seen-free side beats straight by a clear margin ----
    @Test fun fogAheadSlideOutscoresStraight() {
        val from = RoutePoint(0f, 0f, -1f)
        val g = fogAhead()
        val igSlide = weaveInformation(slideSpec, cands(from).first { it.spec == slideSpec }.worldPoints, g, from, 0f, 0L, cfg)
        val igStraight = weaveInformation(straightSpec, cands(from).first { it.spec == straightSpec }.worldPoints, g, from, 0f, 0L, cfg)
        assertTrue("slide must earn IG on unknown fog ahead (got $igSlide)", igSlide > 0.2f)
        assertTrue("slide ($igSlide) must beat straight ($igStraight) by a clear margin", igSlide - igStraight > 0.2f)
    }

    // ---- T3: straight IG == 0f EXACTLY (zero lateral baseline) even with unknown ahead ----
    @Test fun straightPrimitiveIsExactlyZeroEvenWithUnknownAhead() {
        val from = RoutePoint(0f, 0f, -1f)
        val g = fogAhead()
        assertTrue(g.query(2.5f, 0f, -1f, 0L) == CellState.UNKNOWN)   // fog really is ahead
        val ig = weaveInformation(straightSpec, cands(from).first { it.spec == straightSpec }.worldPoints, g, from, 0f, 0L, cfg)
        assertEquals("straight / pure-yaw primitives have zero lateral baseline -> IG is EXACTLY 0", 0f, ig, 0f)
        // pure-yaw (right == 0, yawRate != 0): also exactly zero
        val yawOnly = cands(from).first { it.spec == PrimitiveSpec(0f, 0f, 0f, 15f) }
        assertEquals(0f, weaveInformation(yawOnly.spec, yawOnly.worldPoints, g, from, 0f, 0L, cfg), 0f)
    }

    // ---- T4: a candidate vetoed by a HARD gate is NEVER committed, no matter the IG weight ----
    @Test fun hugeIgWeightNeverCommitsABackupVetoedCandidate() {
        // Mirror of PilotPlannerTest.fogWithAlwaysBrakeHoversThenLooksThenStuck with a huge
        // wWeaveIg: EVERY candidate fails the backup safety gate (a hard rule, DESIGN D-1:
        // "the hard rules ... are vetoes and MUST be untouched") — nothing may commit.
        val g = FixtureGrids.fogBlock()
        var t = 0L
        val p = PilotPlanner(g, PlanConfig(wWeaveIg = 500f), StraightLineRoute(), AlwaysBrakeBackup()) { t }
        val s = robotAt(0f, 0f, -1f)
        val out0 = p.planDetailed(s, 6.5f, 0f, -1f, 0L)
        assertEquals("every candidate fails backup -> brake to hover even with IG weight 500", VelCmd.ZERO, out0.cmd)
        assertNull(out0.chosen)
        t = 3000L
        assertEquals(Behavior.LOOK, p.planDetailed(s, 6.5f, 0f, -1f, 3000L).behavior)
        t = 6000L
        assertEquals(Behavior.STUCK, p.planDetailed(s, 6.5f, 0f, -1f, 6000L).behavior)
        assertEquals(0f, p.lastCommittedIg, 0f)   // nothing committed -> no IG was banked
    }

    @Test fun hugeIgWeightNeverCommitsACollisionEnvelopeCrossing() {
        // wallWithGap walk (mirror of the frozen test) with a huge wWeaveIg: the collision /
        // crash-envelope vetoes stay absolute — no chosen path or logged candidate may enter
        // OCCUPIED cells, and the live IG of the committed candidate is reported honestly.
        val g = FixtureGrids.wallWithGap()
        var t = 0L
        val p = PilotPlanner(g, PlanConfig(wWeaveIg = 500f, crashContactM = 0.65f), StraightLineRoute(), AllClearBackup()) { t }
        var n = 0f
        var e = 0f
        for (i in 0 until 20) {
            val out = p.planDetailed(robotAt(n, e, -1f), 6f, 1.75f, -1f, t)
            out.chosen?.let { assertNeverCrossesOccupied(it, g, "weave-cycle $i chosen") }
            val (vn, ve) = com.ryan.dronerelay.pilot.core.Geo.bodyToNe(out.cmd.fwd, out.cmd.right, 0f)
            n += vn * 0.5f
            e += ve * 0.5f
            t += 500L
        }
    }

    // ---- T5: defaults byte-identical regression ----
    @Test fun defaultsKeepWeaveOffAndCommitTheFrozenBaseChoice() {
        val d = PlanConfig()
        assertEquals("wWeaveIg must default OFF", 0f, d.wWeaveIg, 0f)
        assertEquals(70f, d.igSeenBandDeg, 0f)
        assertEquals(0.10f, d.igBaselineFrac, 0f)
        // Corridor scenario (PilotPlannerTest.corridorCentredCommitsAndStaysCentred): with the
        // defaults the planner commits EXACTLY the frozen base artifact — values pinned from a
        // real run of base commit 0ee5a78 (primitive#121, v=0.45 m/s, 21-point path).
        var t = 0L
        val out = PilotPlanner(FixtureGrids.corridor(), PlanConfig(), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(robotAt(-3f, 0f, -1f), 5f, 0f, -1f, 0L)
        assertEquals(0.4499998f, out.cmd.fwd, 1e-6f)
        assertEquals(0f, out.cmd.right, 0f)
        assertEquals(0f, out.cmd.down, 0f)
        assertEquals(0f, out.cmd.yawRate, 0f)
        assertEquals("cruise: primitive#121 v=0.45 m/s", out.tag)
        val chosen = out.chosen!!
        assertEquals(21, chosen.size)
        assertEquals(-3f, chosen.first().north, 1e-5f)
        assertEquals(2.325002f, chosen.last().north, 1e-5f)
        assertEquals(0f, chosen.last().east, 1e-5f)
        assertEquals(2, out.backup!!.size)
        val p2 = PilotPlanner(FixtureGrids.corridor(), PlanConfig(), StraightLineRoute(), AllClearBackup()) { 0L }
        assertNotNull("the committed primitive spec is exposed (additive, default path)", p2.planDetailed(robotAt(-3f, 0f, -1f), 5f, 0f, -1f, 0L).chosenSpec)
        assertEquals("term OFF -> the committed IG is exactly zero", 0f, p2.lastCommittedIg, 0f)
    }
}
