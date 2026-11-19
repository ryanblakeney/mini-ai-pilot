package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.MemoryGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan3d.Box
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.floor

/**
 * Pure helpers of PlanFollowEval (FOL-1): G-frame parsing, sliding-window target velocity, the
 * person column mask, pixel projection and the occlusion ray — sockets-free, TestGrid-style.
 */
class PlanFollowEvalTest {

    /** Hand-painted store like pilot's TestGrid (not visible from this module), MAP-1 key pack. */
    private class FakeGrid(override val cfg: GridConfig = GridConfig()) : MemoryGrid {
        val cells = HashMap<Long, CellState>()
        override fun updateCell(key: Long, delta: Float, nowMs: Long) { cells[key] = if (delta >= 0f) CellState.OCCUPIED else CellState.FREE }
        override fun queryCell(key: Long, nowMs: Long): CellState = cells[key] ?: CellState.UNKNOWN
        override fun update(pose: GridPose, depth: DepthFrame) {}
        override fun query(north: Float, east: Float, down: Float, nowMs: Long) = queryCell(VoxelKeys.keyOf(cfg, north, east, down), nowMs)
        override fun prune(pose: GridPose): Int = 0
        override fun occupiedCount(nowMs: Long) = cells.values.count { it == CellState.OCCUPIED }
        override fun toPly(path: String, nowMs: Long) {}
        fun stateAt(n: Float, e: Float, d: Float, nowMs: Long): CellState = query(n, e, d, nowMs)
    }

    // ---- G parsing ----
    @Test fun gFrameParsesWithLocalTime() {
        val j = JSONObject("""{"t":123,"n":5.5,"e":-2.25,"alt":0.875,"yaw_deg":90,"speed":1.0,"done":true}""")
        val g = parseFollowG(j, 999_999L)
        assertEquals(999_999L, g.tMs)          // LOCAL receive time wins (PILOT-CORE clock rule)
        assertEquals(5.5f, g.n, 1e-6f); assertEquals(-2.25f, g.e, 1e-6f)
        assertEquals(0.875f, g.alt, 1e-6f); assertEquals(90f, g.yawDeg, 1e-6f)
        assertEquals(1f, g.speed, 1e-6f); assertTrue(g.done)
    }

    // ---- target velocity ----
    @Test fun velocityFiniteDifferenceOverWindow() {
        // person walking east at exactly 1 m/s, samples every 200 ms
        val s = (0..5).map { Triple(1_000L + it * 200L, 4f, it * 0.2f) }
        val (vn, ve) = followTargetVel(s, 1f, 0f)
        assertEquals(0f, vn, 1e-3f)
        assertEquals(1f, ve, 1e-2f)
    }

    @Test fun velocityFallsBackToSpeedYawHeading() {
        val one = listOf(Triple(1_000L, 4f, 0f))
        val (vn, ve) = followTargetVel(one, 1f, 90f)      // heading east, speed 1
        assertEquals(0f, vn, 1e-5f)
        assertEquals(1f, ve, 1e-5f)
        val empty = followTargetVel(emptyList(), 0.5f, 0f) // heading north
        assertEquals(0.5f, empty.first, 1e-5f)
        assertEquals(0f, empty.second, 1e-5f)
    }

    @Test fun velocityIgnoresSamplesOlderThanOneSecond() {
        // old frozen sample 5 s back + a fresh one: the 1 s window must yield ~0 not the 5 m jump
        val s = listOf(Triple(0L, 0f, 0f), Triple(5_000L, 5f, 0f), Triple(5_500L, 5f, 0f))
        val (vn, ve) = followTargetVel(s, 0f, 0f)
        assertEquals(0f, vn, 1e-3f)
        assertEquals(0f, ve, 1e-3f)
    }

    // ---- person column mask ----
    @Test fun clearPersonColumnFreesThePersonBoxBand() {
        val g = FakeGrid()
        val now = 0L
        // pre-paint the column OCCUPIED (as if the person mapped as a wall) + a wall OUTSIDE the band
        g.updateCell(VoxelKeys.keyOf(g.cfg, 1.0f, 0.5f, -1.0f), 1f, now)     // inside person column
        g.updateCell(VoxelKeys.keyOf(g.cfg, 1.0f, 0.5f, -3.0f), 1f, now)     // below downLo  -> stays OCC
        g.updateCell(VoxelKeys.keyOf(g.cfg, 2.0f, 0.5f, -1.0f), 1f, now)     // > 0.75 m horiz -> stays OCC
        val n = clearPersonColumn(g, 1.0f, 0.5f, now)
        assertTrue("marked a column of cells, got $n", n > 100)
        assertEquals(CellState.FREE, g.stateAt(1.0f, 0.5f, -1.0f, now))
        assertEquals(CellState.OCCUPIED, g.stateAt(1.0f, 0.5f, -3.0f, now))
        assertEquals(CellState.OCCUPIED, g.stateAt(2.0f, 0.5f, -1.0f, now))
        // an UNKNOWN cell in the band becomes FREE evidence too
        assertEquals(CellState.FREE, g.stateAt(1.0f, 0.5f, 0.0f, now))
    }

    // ---- projection ----
    @Test fun pointOnOpticalAxisProjectsToPrincipalPoint() {
        // pitch -15, yaw 0 (north): a point 4 m north, 4*tan15 below the pose lies ON the axis
        val drop = 4f * kotlin.math.tan(Math.toRadians(15.0)).toFloat()
        val px = projectCamPoint(4.3f, 0f, -1f + drop, 0.3f, 0f, -1f, 0f, -15f, 0f, 338f, 338f, 224f, 126f, 448, 252)
        assertNotNull(px)
        assertEquals(224.0, px!!.first.toDouble(), 2.0)   // principal point within rounding
        assertEquals(126.0, px.second.toDouble(), 2.0)
    }

    @Test fun pointBehindCameraIsNotProjected() {
        assertNull(projectCamPoint(-5f, 0f, -1f, 0f, 0f, -1f, 0f, -15f, 0.3f, 338f, 338f, 224f, 126f, 448, 252))
        // xFwd must exceed 0.3: a point only 0.2 m ahead of the camera plane -> null
        assertNull(projectCamPoint(0.2f, 0f, -1f, 0f, 0f, -1f, 0f, 0f, 0f, 338f, 338f, 224f, 126f, 448, 252))
    }

    @Test fun pointOutsideFrameIsNotProjected() {
        // 60 deg east of north, facing north -> way outside the 67 deg hfov -> off frame
        assertNull(projectCamPoint(1f, 5f, -1f, 0f, 0f, -1f, 0f, 0f, 0.3f, 338f, 338f, 224f, 126f, 448, 252))
    }

    // ---- occlusion ----
    @Test fun occlusionRayHitsBoxBetween() {
        val wall = Box(5f, 0f, -1f, 0.5f, 4f, 2f)
        assertTrue(rayOccludedByBoxes(0f, 0f, -1f, 8f, 0f, -1f, listOf(wall)))
        assertEquals(false, rayOccludedByBoxes(0f, 3f, -1f, 8f, 3f, -1f, listOf(wall)))  // clear lane
        // target stopping 0.25 m IN FRONT of the box face: interior samples stay > eps from it
        assertEquals(false, rayOccludedByBoxes(0f, 0f, -1f, 4.5f, 0f, -1f, listOf(wall)))
        assertEquals(false, rayOccludedByBoxes(0f, 0f, -1f, 1f, 0f, -1f, emptyList()))
    }

    // ---- scene loader sanity (fixture written to the scratch dir) ----
    @Test fun followSceneFileParses() {
        val f = java.io.File.createTempFile("fol1scenes", ".json")
        f.writeText("""{"version":"fol1-1","seeds":[{"seed":5000,"path":[[4.0,-6.0],[4.0,6.0]],"speed":1.0,
            |"person":{"w":0.4,"h":1.75}}]}""".trimMargin())
        val m = loadFollowScenes(f.path)
        val sc = m.getValue(5000)
        assertEquals(2, sc.path.size)
        assertEquals(1f, sc.speed, 1e-6f)
        assertEquals(0.4f, sc.personW, 1e-6f)
        assertEquals(1.75f, sc.personH, 1e-6f)
        f.delete()
    }
}
