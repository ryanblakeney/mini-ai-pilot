package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.core.VelCmd
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/** Green lab for PilotPlanner: commit, behaviour state machine, arrive gate, wall safety, determinism. */
class PilotPlannerTest {
    private fun planner(grid: TestGrid, rp: RoutePlanner, bk: BackupChecker, clock: () -> Long) =
        PilotPlanner(grid, PlanConfig(), rp, bk, clock)

    @Test fun corridorCentredCommitsAndStaysCentred() {
        val g = FixtureGrids.corridor()
        var t = 0L
        val p = planner(g, StraightLineRoute(), AllClearBackup()) { t }
        val out = p.planDetailed(robotAt(-3f, 0f, -1f), 5f, 0f, -1f, 0L)
        assertEquals(Behavior.CRUISE, out.behavior)
        assertNotNull("a centred corridor primitive must commit", out.chosen)
        assertNotNull("committed cycles carry a backup braking line", out.backup)
        assertTrue("committed command must actually move", out.cmd.horiz > 0.1f)
        val chosen = out.chosen!!
        assertTrue("chosen capped for fpvlog", chosen.size <= 32)
        val maxDrift = chosen.maxOf { abs(it.east) }
        assertTrue("east drift ${"%.2f".format(maxDrift)} m must stay centred (<= 0.5 m)", maxDrift <= 0.5f)
        assertNeverCrossesOccupied(chosen, g, "corridor chosen")
        assertAllKnownFree(chosen, g, "corridor chosen")
    }

    @Test fun fogWithAlwaysBrakeHoversThenLooksThenStuck() {
        val g = FixtureGrids.fogBlock()
        var t = 0L
        val p = planner(g, StraightLineRoute(), AlwaysBrakeBackup()) { t }
        val s = robotAt(0f, 0f, -1f)

        val out0 = p.planDetailed(s, 6.5f, 0f, -1f, 0L)
        assertEquals("start of a stall is still CRUISE", Behavior.CRUISE, out0.behavior)
        assertEquals("Every candidate fails the backup gate -> brake to hover", VelCmd.ZERO, out0.cmd)
        assertNotNull("honest tag required", out0.tag)
        assertNull(out0.chosen)

        t = 3000L
        val look = p.planDetailed(s, 6.5f, 0f, -1f, 3000L)
        assertEquals(Behavior.LOOK, look.behavior)
        assertEquals("LOOK hovers", 0f, look.cmd.horiz, 0f)
        assertTrue("LOOK yaws to see (yawRate ${look.cmd.yawRate})", look.cmd.yawRate != 0f)
        assertNotNull(look.tag)

        t = 6000L
        val stuck = p.planDetailed(s, 6.5f, 0f, -1f, 6000L)
        assertEquals(Behavior.STUCK, stuck.behavior)
        assertEquals(VelCmd.ZERO, stuck.cmd)
        assertNotNull(stuck.tag)
    }

    @Test fun arriveGateInsideOneMetre() {
        var t = 0L
        val p = planner(FixtureGrids.freeRoom(), StraightLineRoute(), AllClearBackup()) { t }
        val out = p.planDetailed(robotAt(0f, 0f, -1f), 0.5f, 0f, -1f, 0L)
        assertEquals(Behavior.ARRIVE, out.behavior)
        assertEquals(VelCmd.ZERO, out.cmd)
        assertNotNull("honest tag required", out.tag)
    }

    @Test fun wallWithGapNeverCrashesAndChosenNeverCrossesOccupied() {
        val g = FixtureGrids.wallWithGap()
        var t = 0L
        val p = planner(g, StraightLineRoute(), AllClearBackup()) { t }
        var n = 0f
        var e = 0f
        for (i in 0 until 20) {
            val out = p.planDetailed(robotAt(n, e, -1f), 6f, 1.75f, -1f, t)
            out.chosen?.let { assertNeverCrossesOccupied(it, g, "cycle $i chosen") }
            out.candidates.forEachIndexed { j, c -> assertNeverCrossesOccupied(c, g, "cycle $i candidate $j") }
            assertTrue("candidates list respects the cap", out.candidates.size <= 8)
            // walk the fake drone along the command (body yaw stays 0), 0.5 s per cycle
            val (vn, ve) = Geo.bodyToNe(out.cmd.fwd, out.cmd.right, 0f)
            n += vn * 0.5f
            e += ve * 0.5f
            t += 500L
        }
    }

    @Test fun sameInputsTwiceGiveIdenticalChosenPaths() {
        var t = 0L
        val s = robotAt(-3f, 0f, -1f)
        val a = PilotPlanner(FixtureGrids.corridor(), PlanConfig(), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(s, 5f, 0f, -1f, 0L)
        val b = PilotPlanner(FixtureGrids.corridor(), PlanConfig(), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(s, 5f, 0f, -1f, 0L)
        assertEquals(a.chosen, b.chosen)
        assertEquals(a.cmd, b.cmd)
        assertEquals(a.backup, b.backup)
    }

    @Test fun planPortDelegatesToPlanDetailed() {
        var t = 0L
        val s = robotAt(-3f, 0f, -1f)
        val viaPort = planner(FixtureGrids.corridor(), StraightLineRoute(), AllClearBackup()) { t }
            .plan(s, 5f, 0f, -1f)
        val viaDetailed = planner(FixtureGrids.corridor(), StraightLineRoute(), AllClearBackup()) { t }
            .planDetailed(s, 5f, 0f, -1f, t).cmd
        assertEquals(viaDetailed, viaPort)
    }
}
