package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * FIX 2 (t_bd5a3add smoke15 stall livelock): a commit must only reset the stall clock when
 * it makes progress toward the goal/carrot. The fpvlog signature was a LOOK yaw-scan whose
 * committed lateral/sideways primitives kept clearing `stallSinceMs` — 45 s of alternating
 * left/right slides, goal_d oscillating, LOOK/STUCK never firing and the seed burning its
 * whole flight budget.
 *
 * Fixture: the goal sits INSIDE a solid OCC block, so A* finds no route (no carrot witness:
 * the goal clause alone decides progress) and the only surviving motion primitives are ones
 * that cannot close on the sealed goal. The pose is deliberately held constant — the worst
 * case where every committed primitive advances nothing, strictly harder than the live
 * oscillation (a lateral commit that DOES close 0.3 m on the goal is legal progress and is
 * covered by the wallFront detour test). Pre-fix the planner commits its way through the
 * whole 24-cycle window with behavior CRUISE forever; post-fix it must age through LOOK into
 * STUCK and then veto the pointless motion (honest hover beats livelock).
 */
class PilotPlannerStallLivelockTest {

    @Test fun goallessLivelockCommitsThenTransitionsToStuck() {
        val g = FixtureGrids.freeRoom()
        // sealed goal block: every coarse cell around the goal cell (4.25, 0.25) is
        // inflation-blocked, so route() returns empty and no commit can ever close on the goal.
        g.box(3.0f, 5.5f, -1.5f, 1.5f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        var t = 0L
        val p = PilotPlanner(g, PlanConfig(), RyanAstar(), RyanSafeCheck()) { t }
        var committed = 0
        var last: PlanOutput? = null
        for (i in 0 until 24) {
            val o = p.planDetailed(robotAt(0f, 0f, -1f), 4.25f, 0f, -1f, t)
            if (o.chosen != null) committed++
            last = o
            t += 500L
        }
        val l = last!!
        assertTrue("the livelock must first actually commit motion (got $committed cycles)", committed >= 5)
        assertTrue("commits must stop once STUCK holds (got $committed of 24)", committed <= 16)
        assertEquals("planner must transition to STUCK instead of livelocking forever: tag=${l.tag}",
            Behavior.STUCK, l.behavior)
        assertNull("STUCK vetoes the no-progress motion (honest hover)", l.chosen)
        assertNotNull("honest tag required", l.tag)
        assertTrue("tag must report the stuck-veto honestly: ${l.tag}", l.tag!!.contains("stuck"))
    }
}
