package com.ryan.dronerelay.live

import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.ports.RobotState
import org.json.JSONObject
import org.junit.Assert.*
import org.junit.Test

class ShadowPlannerTest {
    private fun gridWithWall(x: Float): RollingGrid {
        val g = RollingGrid(GridConfig.live())
        for (e in -20..20) for (d in -16..4) { val k = VoxelKeys.keyOf(g.cfg, x, e * 0.25f, -3f + d * 0.25f); g.updateCell(k, 3f, 1000L) ; g.updateCell(VoxelKeys.keyOf(g.cfg, x + 0.25f, e * 0.25f, -3f + d * 0.25f), 3f, 1000L) }
        // set the ring origin without adding evidence
        g.update(com.ryan.dronerelay.pilot.map.GridPose(1000L, 0f, 0f, -3f, 0f, 0f), com.ryan.dronerelay.pilot.map.DepthFrame(1000L, 4, 4, 4f, 4f, 2f, 2f, FloatArray(16) { Float.NaN }))
        return g
    }
    private fun state(v: Float, t: Long = 1000L) = RobotState(t, 0f, 0f, -3f, v, 0f, 0f, 0f)

    @Test fun stopDistanceIsVTimesLatencyPlusVSquaredOverTwoA() {
        assertEquals(0f, ShadowPlanner.stopDistance(0f), 1e-6f)
        assertEquals(3f * 0.4f + 9f / 4f, ShadowPlanner.stopDistance(3f), 1e-5f)
        assertEquals(8f * 0.4f + 64f / 4f, ShadowPlanner.stopDistance(8f), 1e-5f)
    }
    @Test fun clearanceAheadFindsTheWallInMetres() {
        val sp = ShadowPlanner(gridWithWall(12f)); val c = sp.clearanceAhead(state(0f), 1000L)
        assertEquals(12f, c, 0.6f)
        assertTrue(ShadowPlanner(gridWithWall(12f).also { }).clearanceAhead(RobotState(1000L, 0f, 0f, -3f, 0f, 0f, 0f, 180f), 1000L).isInfinite())   // wall is behind
    }
    @Test fun wouldBrake_whenTheWallIsInsideTheStopDistance_notWhenFar() {
        val near = ShadowPlanner(gridWithWall(4f)).step(state(3f), 1000L)!!                                       // stop dist 3.45 m + 1 m margin > 4 m
        assertTrue(near.wouldBrake); assertEquals(3f, near.speedMps, 1e-3f); assertEquals(3.45f, near.stopDistM, 1e-3f)
        val far = ShadowPlanner(gridWithWall(25f)).step(state(3f), 1000L)!!
        assertFalse(far.wouldBrake)
        val slow = ShadowPlanner(gridWithWall(4f)).step(state(0.1f), 1000L)!!; assertFalse(slow.wouldBrake)      // standing still is not "braking"
    }
    @Test fun producesAPlannedPathAndAJsonDecisionLine_withoutAnyCommandSink() {
        val d = ShadowPlanner(gridWithWall(25f)).step(state(1f), 1000L)!!
        assertNotNull(d.behavior)
        val j = JSONObject(d.toJson()); assertEquals("sp", j.getString("k")); assertTrue(j.has("clear") && j.has("stop") && j.has("brake") && j.has("backup") && j.has("fwd"))
        assertEquals(25f, j.getDouble("clear").toFloat(), 0.6f)
    }
    @Test fun speckleDoesNotCountAsAnObstacle() {
        val g = RollingGrid(GridConfig.live()); g.updateCell(VoxelKeys.keyOf(g.cfg, 6f, 0f, -3f), 3f, 1000L)       // one lone occupied cell right ahead
        g.update(com.ryan.dronerelay.pilot.map.GridPose(1000L, 0f, 0f, -3f, 0f, 0f), com.ryan.dronerelay.pilot.map.DepthFrame(1000L, 4, 4, 4f, 4f, 2f, 2f, FloatArray(16) { Float.NaN }))
        assertTrue(ShadowPlanner(g).clearanceAhead(state(0f), 1000L).isInfinite())
    }
    @Test fun invalidStateGivesNoDecision() { assertNull(ShadowPlanner(RollingGrid(GridConfig.live())).step(RobotState(0L, Float.NaN, 0f, 0f, 0f, 0f, 0f, 0f), 0L)) }
}
