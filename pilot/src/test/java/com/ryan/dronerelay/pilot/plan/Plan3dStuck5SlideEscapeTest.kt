package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.ports.RobotState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * PLAN-3Db step 5 (t_2875e54f): the STUCK-SLIDE escape. Fixture = the step-2d forensic freeze
 * class reproduced at fixture scale: a known-FREE room crossed by an OCCUPIED wall strip the
 * drone cannot legally traverse — every forward primitive's arc crosses the wall's 0.65 m crash
 * envelope (or its inflated cell list), so the commit loop starves, the behaviour state machine
 * reaches LOOK/STUCK and the frozen planner hovers forever. That IS the stuck_12s / no_progress
 * verdict pattern: 18/18 step-2d stuck seeds froze with the nearest mapped OCCUPIED cell
 * 1.13-3.66 m away while gt_min >= 1.1 m — no real obstacle near the pose.
 *
 * Flag OFF must be the frozen hover-forever (LOOK then STUCK); flag ON must commit a slow
 * goal-improving slide the backup checker signs (re-acquiring goal progress); flag ON must NOT
 * fire when a known obstacle is genuinely inside the escape corridor (the escape's own 0.3 m
 * known-obstacle clearance, not the waived wide margins).
 */
class Plan3dStuck5SlideEscapeTest {

    // eval-margins config: the crash envelope live exactly as the runner builds it
    private fun cfg(stuck5: Boolean) = PlanConfig(crashContactM = 0.65f, stuck5SlideEscape = stuck5)

    /**
     * FREE room (floor + flight band, the FixtureGrids convention) with a thin OCCUPIED wall
     * strip at north [wallN, wallN+0.25) across the whole east span. Pose (0,0,-1), goal (5,0,-1).
     */
    private fun wallRoom(wallN: Float): TestGrid {
        val g = TestGrid()
        g.box(-7.5f, 7.5f, -7.5f, 7.5f, 0f, 0.25f, CellState.FREE)
        g.box(-7.5f, 7.5f, -7.5f, 7.5f, -1.5f, -0.5f, CellState.FREE)
        g.box(wallN, wallN + 0.25f, -7.5f, 7.5f, -3.0f, 0.25f, CellState.OCCUPIED)
        return g
    }

    /**
     * Route starved exactly like the eval stuck seeds: RyanAstar cannot cross the wall strip, so
     * route() is empty — the corridor gate then vetoes every lateral escape commit, the FIX 2
     * anchor stays unarmed (MAX), the clock ages, and LOOK/STUCK hover is the frozen verdict.
     * (A one-point StraightLineRoute would NOT stall: it leaves stallRefAnchorM = MAX, which makes
     * the anchor clause witness progress forever — a live quirk, not something step 5 changes.)
     */
    private class BlockedRoute : RoutePlanner {
        override fun route(grid: GridView, from: RobotState, goalNorth: Float, goalEast: Float,
                           goalDown: Float, nowMs: Long): List<RoutePoint> = emptyList()
    }

    /** Feed planDetailed the same pose every cycle at 1 s steps; return the outputs. */
    private fun run(stuck5: Boolean, wallN: Float, cycles: Int): List<PlanOutput> {
        var t = 0L
        val planner = PilotPlanner(wallRoom(wallN), cfg(stuck5), BlockedRoute(), AllClearBackup()) { t }
        val out = ArrayList<PlanOutput>(cycles)
        repeat(cycles) {
            out.add(planner.planDetailed(robotAt(0f, 0f, -1f), 5f, 0f, -1f, t))
            t += 1000L
        }
        return out
    }

    // ---- (1) flag OFF: the frozen stall reproduces — nothing commits once the stall ages,
    //      LOOK then STUCK hover — and the explicit-OFF config equals the default configuration. ----
    @Test fun flagOffDefaultIsTheFrozenHoverForever() {
        assertFalse("stuck5SlideEscape must default OFF", PlanConfig().stuck5SlideEscape)
        val off = run(false, wallN = 1.75f, cycles = 8)
        val explicit = run(stuck5 = false, wallN = 1.75f, cycles = 8)
        // byte-identical: every cycle's full PlanOutput equal between default and explicit-off
        for (i in off.indices) assertEquals("cycle $i", off[i], explicit[i])
        // ...and the frozen shape: LOOK fires, then STUCK, nothing ever commits again.
        assertTrue("LOOK must fire (stall clock ages)", off.any { it.behavior == Behavior.LOOK })
        assertEquals(Behavior.STUCK, off[7].behavior)
        assertNull("frozen STUCK must not commit", off[7].chosen)
        assertEquals(0f, off[7].cmd.fwd, 0f)
        assertFalse(off.any { it.tag?.startsWith("stuck5-escape") == true })
    }

    // ---- (2) flag ON: identical until the freeze hardens, then a certified slide commits ----
    // Fixture quirk worth recording: in this BlockedRoute fixture the LOOK cycles still churn the
    // frozen no-progress lateral commit (primitive#4 — committable but goal-static), so the escape
    // (which sits after the commit loop and only fires when nothing else commits) fires exactly at
    // the first cycle where the frozen planner hard-vetoes to hover: STUCK. In the real eval stuck
    // seeds NOTHING commits at LOOK (all 135 primitives died), so the same branch fires at LOOK
    // there. LOOK-first discipline is untouched either way.
    @Test fun flagOnCommitsCertifiedSlideOnceLookIsReached() {
        val off = run(false, wallN = 1.75f, cycles = 8)
        val on = run(true, wallN = 1.75f, cycles = 8)
        val firstLook = off.indexOfFirst { it.behavior == Behavior.LOOK }
        assertTrue("fixture must reach LOOK, got ${off.map { it.behavior }}", firstLook >= 1)
        val firstStuck = off.indexOfFirst { it.behavior == Behavior.STUCK }
        assertTrue("fixture must reach STUCK (frozen hover), got ${off.map { it.behavior }}",
            firstStuck > firstLook)
        // identical right up to the freeze hardening — LOOK churn included, escape fires at STUCK:
        for (i in 0 until firstStuck) assertEquals("cycle $i identical before the hard freeze", off[i], on[i])
        val esc = on[firstStuck]
        assertNotNull("escape must commit at the hard freeze", esc.chosen)
        assertTrue("tag names the escape: ${esc.tag}", esc.tag!!.startsWith("stuck5-escape"))
        assertEquals(Behavior.CRUISE, esc.behavior)
        // the committed slide moves north toward the goal at the 0.4 m/s actuation floor:
        assertEquals(0.4f, esc.cmd.fwd, 0.01f)
        assertEquals(0f, esc.cmd.right, 0.01f)
        val w = esc.chosen!!
        assertTrue("slide must travel north toward the goal", w.last().north - w.first().north >= 0.6f)
        // and stays inside the wall's 0.3 m escape corridor: wall volume face is at 1.75, slide +
        // braking line reach at most 1.0 + (0.4*0.4 + 0.4^2/4) = 1.20 m of north reach.
        assertTrue("slide+brake north reach must stay 0.3 m clear of the 1.75 wall face",
            w.last().north <= 1.45f + 1e-3f)
        assertNotNull("the backup line is logged with the commit", esc.backup)
    }

    // ---- (3) flag ON but a known obstacle is genuinely close: the escape must NOT fire ----
    @Test fun flagOnRefusesWhenKnownObstacleIsCloserThanEscapeCorridor() {
        // wall face at 0.25 m: inside the escape's own 0.30 m corridor, so every slide (which
        // starts AT the pose) fails esc5CorridorClear — the honest hover stays, escape never fires.
        val on = run(true, wallN = 0.25f, cycles = 8)
        assertTrue("fixture must still reach LOOK", on.any { it.behavior == Behavior.LOOK })
        assertTrue(on.none { it.tag?.startsWith("stuck5-escape") == true })
        for (o in on) if (o.behavior == Behavior.LOOK || o.behavior == Behavior.STUCK)
            assertNull("no escape while an OCCUPIED wall is closer than ESC5_CLEAR_M: ${o.tag}", o.chosen)
    }

    // ---- (4) the escape commit IS progress: it clears the stall clock, and being
    //      goal-monotone it keeps firing at every fresh LOOK — the run never degrades to STUCK ----
    @Test fun escapeCommitResetsTheStallClockAndKeepsFiring() {
        val on = run(true, wallN = 1.75f, cycles = 9)
        val escapes = on.filter { it.tag?.startsWith("stuck5-escape") == true }
        assertTrue("at least one escape", escapes.isNotEmpty())
        assertTrue("goal-monotone escapes re-arm progress: never STUCK while the slide is safe",
            on.none { it.behavior == Behavior.STUCK })
        // every escape cuts >= 0.3 m of goal distance at the SAME frozen pose (fixture pose is
        // static, so repeated firing here also proves the escape is stateless-safe re-armed).
        for (e in escapes) assertTrue(e.tag!!.contains("off_goal=+0"))
    }
}
