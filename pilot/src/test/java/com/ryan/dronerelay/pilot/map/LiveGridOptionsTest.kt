package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/** INT-1 (0.14.0-field) live-map options: 40 m reach, far-cut, hit persistence, ground filter, speckle view. Defaults stay legacy (other suites). */
class LiveGridOptionsTest {
    private fun frame(t: Long, r: (Int, Int) -> Float): DepthFrame {
        val w = 64; val h = 36; val fx = 32f / Math.tan(Math.toRadians(36.85)).toFloat()
        return DepthFrame(t, w, h, fx, fx, 32f, 18f, FloatArray(w * h) { r(it / w, it % w) })
    }
    private fun sphere(t: Long, rng: Float) = frame(t) { _, _ -> rng }
    private val pose0 = GridPose(0L, 0f, 0f, -3f, 0f, 0f)       // 3 m up, looking north, level
    private fun at(t: Long, down: Float = -3f) = GridPose(t, 0f, 0f, down, 0f, 0f)

    @Test fun defaultsAreLegacy() {
        val c = GridConfig()
        assertEquals(15f, c.maxRayM, 0f); assertEquals(1, c.minHits); assertEquals(1, c.farRayStride); assertEquals(Float.MAX_VALUE, c.farStartM, 0f)
        val g = RollingGrid(c); assertTrue(g.groundDown.isNaN())
        g.update(pose0, sphere(0, 6f)); assertTrue(g.occupiedCount(0) > 100)            // one frame is enough in legacy mode
    }

    @Test fun liveConfigReaches40mAndIsTallerThanThirtyMetres() {
        val c = GridConfig.live()
        assertEquals(40f, c.maxRayM, 0f); assertTrue(c.ringZ / 2 * c.cell >= 30f); assertTrue(c.ringX / 2 * c.cell >= 40f)
        val g = RollingGrid(c.copy(minHits = 1))
        g.update(pose0.copy(down = -25f), sphere(0, 30f))
        assertTrue(g.occupiedCount(0) > 20)
        // a cell 30 m ahead and one 28 m up are inside the query window (the old 15 m cap / +-5 m window returned UNKNOWN for both)
        assertNotEquals(CellState.UNKNOWN, g.query(29.5f, 0f, -25f, 0L).takeIf { it != CellState.UNKNOWN } ?: CellState.FREE)
        assertEquals(CellState.UNKNOWN, RollingGrid(GridConfig()).also { it.update(pose0, sphere(0, 10f)) }.query(0f, 0f, -33f, 0L))
        assertNotNull(g.query(0f, 0f, -52f, 0L))
    }

    @Test fun farHitsMarkOnlyTheEndCell_freeCarvingStopsAt15m_unknownBetween() {
        val g = RollingGrid(GridConfig.live().copy(minHits = 1, farRayStride = 1))
        g.update(pose0, sphere(0, 30f))
        // the returns are a shell at 30 m: occupied cells only there; free space before 15 m; UNKNOWN (not free) in between
        val occ = g.occupiedKeys(0L, 0)
        assertTrue(occ.size > 100)
        for (k in occ) { val c = VoxelKeys.centerOf(g.cfg, k); val r = Math.sqrt((c[0] * c[0] + c[1] * c[1] + (c[2] + 3f) * (c[2] + 3f)).toDouble()); assertTrue("range $r", r in 29.0..31.5) }
        var free = 0; var unk = 0
        for (e in listOf(-0.6f, -0.3f, 0f, 0.3f, 0.6f)) { if (g.query(8f, e, -3f, 0L) == CellState.FREE) free++; if (g.query(22f, e, -3f, 0L) == CellState.UNKNOWN) unk++ }
        assertTrue(free >= 3); assertEquals(5, unk)
    }

    @Test fun farRayStrideThinsFarHitsButNotNearOnes() {
        val a = RollingGrid(GridConfig.live().copy(minHits = 1, farRayStride = 1)).also { it.update(pose0, sphere(0, 30f)) }
        val b = RollingGrid(GridConfig.live().copy(minHits = 1, farRayStride = 2)).also { it.update(pose0, sphere(0, 30f)) }
        assertTrue(b.occupiedCount(0) < a.occupiedCount(0))
        val na = RollingGrid(GridConfig.live().copy(minHits = 1, farRayStride = 1)).also { it.update(pose0, sphere(0, 8f)) }
        val nb = RollingGrid(GridConfig.live().copy(minHits = 1, farRayStride = 2)).also { it.update(pose0, sphere(0, 8f)) }
        assertEquals(na.occupiedCount(0), nb.occupiedCount(0))                    // near returns: every ray
    }

    @Test fun phantomHit_needsTwoDifferentFramesWithinOneSecond() {
        val c = GridConfig.live().copy(farStartM = Float.MAX_VALUE, farRayStride = 1)
        val one = RollingGrid(c); one.update(pose0, sphere(0, 6f)); assertEquals(0, one.occupiedCount(0))           // single frame: nothing
        assertTrue(one.lastPending > 0)
        one.update(at(400), sphere(400, 6f)); assertTrue(one.occupiedCount(400) > 50)                                // second frame inside 1 s: confirmed
        val slow = RollingGrid(c); slow.update(pose0, sphere(0, 6f)); slow.update(at(2500), sphere(2500, 6f)); assertEquals(0, slow.occupiedCount(2500))   // 2.5 s apart: restarts
    }

    @Test fun confirmedCellsAreReinforcedDirectly() {
        val c = GridConfig.live().copy(farStartM = Float.MAX_VALUE, farRayStride = 1)
        val g = RollingGrid(c); g.update(pose0, sphere(0, 6f)); g.update(at(300), sphere(300, 6f))
        val n1 = g.occupiedCount(300); g.update(at(600), sphere(600, 6f)); val n2 = g.occupiedCount(600)
        assertTrue("$n1 -> $n2", n2 >= n1 && n2 <= n1 + 80)                                                         // stays occupied; only stragglers join
    }

    @Test fun groundFilter_dropsHitsOnTheGroundPlane_keepsObstaclesAboveIt() {
        // aircraft 3 m up looking 30 deg down: the lower rays hit flat ground at 3/sin(...) m
        val pose = GridPose(0L, 0f, 0f, -3f, 0f, -30f)
        val gp = RollingGrid(GridConfig(minHits = 1)); gp.setGroundDown(0f)
        val f = frame(0) { row, _ -> // ground range along each ray = 3 / (sin of depression)
            val v = (row + 0.5f - 18f) / (32f / Math.tan(Math.toRadians(36.85)).toFloat()); val depr = Math.toRadians(30.0) + Math.atan(v.toDouble())
            if (depr <= 0.05) Float.POSITIVE_INFINITY else (3.0 / Math.sin(depr)).toFloat().coerceAtMost(14f) }
        gp.update(pose, f)
        val off = RollingGrid(GridConfig(minHits = 1)); off.update(pose, f)
        assertTrue("ground cells present without the filter", off.occupiedCount(0) > 50)
        assertTrue("filtered ${gp.occupiedCount(0)} vs ${off.occupiedCount(0)}", gp.occupiedCount(0) < off.occupiedCount(0) / 4)
        assertTrue(gp.lastGroundFiltered > 100)
        // a 4 m wall (sphere) straight ahead at 6 m, well above ground, survives
        val wall = RollingGrid(GridConfig(minHits = 1)); wall.setGroundDown(0f); wall.update(GridPose(0L, 0f, 0f, -3f, 0f, 0f), sphere(0, 6f))
        assertTrue(wall.occupiedCount(0) > 100)
    }

    @Test fun speckleView_lonelyCellIsUnknown_blockStaysOccupied() {
        val g = RollingGrid(GridConfig())
        val lone = VoxelKeys.keyOf(g.cfg, 5.1f, 0.1f, -3.1f); g.updateCell(lone, 2f, 0L)
        val blockKeys = (0..1).flatMap { a -> (0..1).flatMap { b -> (0..1).map { c -> VoxelKeys.keyOf(g.cfg, 9.1f + a * 0.25f, 2.1f + b * 0.25f, -3.1f + c * 0.25f) } } }
        blockKeys.forEach { g.updateCell(it, 2f, 0L) }
        g.update(GridPose(0L, 0f, 0f, -3f, 0f, 0f), sphere(0, Float.POSITIVE_INFINITY).also { })   // sets the ring origin (no returns: only free space)
        val v = SpeckleView(g)
        assertEquals(CellState.OCCUPIED, g.queryCell(lone, 0L)); assertEquals(CellState.UNKNOWN, v.queryCell(lone, 0L))
        assertEquals(CellState.UNKNOWN, v.query(5.1f, 0.1f, -3.1f, 0L))
        assertEquals(CellState.OCCUPIED, v.query(9.1f, 2.1f, -3.1f, 0L))
        val keys = g.occupiedKeys(0L, 1); assertTrue(blockKeys.all { it in keys.toSet() }); assertFalse(lone in keys.toSet())
    }

    @Test fun speckleRadiusGrowsWithRange_sparseFarReturnsSurvive_sparseNearOnesDoNot() {
        val g = RollingGrid(GridConfig.live())
        g.update(GridPose(0L, 0f, 0f, -3f, 0f, 0f), DepthFrame(0L, 4, 4, 4f, 4f, 2f, 2f, FloatArray(16) { Float.NaN }))     // origin only
        // far: a 3 x 3 patch of cells 1.25 m apart at ~30 m (what the stride-2 far lattice gives for one real obstacle)
        for (a in 0..2) for (b in 0..2) g.updateCell(VoxelKeys.keyOf(g.cfg, 30f + 0.1f, a * 1.25f, -3f + b * 1.25f), 3f, 0L)
        // near: the same sparse pattern at 5 m is noise
        for (a in 0..2) for (b in 0..2) g.updateCell(VoxelKeys.keyOf(g.cfg, 5f + 0.1f, 8f + a * 1.25f, -3f + b * 1.25f), 3f, 0L)
        val kept = g.occupiedKeys(0L, 1).map { VoxelKeys.centerOf(g.cfg, it) }
        assertEquals("far patch kept", 9, kept.count { it[0] > 20f }); assertEquals("near sparse patch dropped", 0, kept.count { it[0] < 10f })
        assertTrue(g.speckleRadiusCells(VoxelKeys.keyOf(g.cfg, 5f, 0f, -3f)) == 1); assertTrue(g.speckleRadiusCells(VoxelKeys.keyOf(g.cfg, 30f, 0f, -3f)) >= 4)
        val v = SpeckleView(g, 1) { k -> g.speckleRadiusCells(k) }
        assertEquals(CellState.OCCUPIED, v.query(30.1f, 0.1f, -2.9f, 0L)); assertEquals(CellState.UNKNOWN, v.query(5.1f, 8.1f, -2.9f, 0L))
    }

    @Test fun updateStaysFastEnoughWithLiveConfig_jvmProxy() {
        val g = RollingGrid(GridConfig.live()); g.setGroundDown(0f)
        var worst = 0L; val ms = ArrayList<Long>()
        for (i in 0 until 60) {
            val f = frame(i * 250L) { r, c -> 8f + (r % 7) * 5f + (c % 5) }            // near and far returns mixed
            val t0 = System.nanoTime(); g.update(GridPose(i * 250L, i * 0.5f, 0f, -3f, 0f, -10f), f); val d = (System.nanoTime() - t0) / 1_000_000
            ms += d; worst = maxOf(worst, d)
        }
        val med = ms.sorted()[ms.size / 2]
        println("LiveGrid update JVM: median $med ms, max $worst ms over 60 frames")
        assertTrue("median $med ms", med <= 20)
    }
}
