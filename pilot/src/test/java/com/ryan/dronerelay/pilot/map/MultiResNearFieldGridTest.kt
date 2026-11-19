package com.ryan.dronerelay.pilot.map

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * PLAN-3Db step2b (t_2875e54f): the multi-resolution NEAR-FIELD map. A fine 0.10 m RollingGrid
 * rides inside the coarse grid, fed the SAME ray/free evidence within multiResNearM = 6 m of the
 * current pose, retention-pruned beyond ~7.5 m; the legacy keys ("cells") ... fine cells enter the
 * planner through the fused clearance checks (plan/FineFusion — covered by
 * plan/Plan3dMultiResClearanceTest). These tests pin the MAP half: marking, the 6 m cap, rolling
 * retention, the disable flag, and the coarse-store byte-identity.
 *
 * Fixture rig: 8x8 rays (raysX=raysY=8, fx=fy=16 -> +-10.6 deg spread), pose (0,0,-4.7) yaw 0.
 * row 3 (cy=3.5) is the exactly-horizontal optical row; pitch -1 deg keeps every ray ABOVE the
 * drone-altitude row down to ~10 m so a cell at (3.07, 0, -4.7) is only ever touched on purpose.
 */
class MultiResNearFieldGridTest {

    private val cfg = GridConfig(raysX = 8, raysY = 8)          // multi-res ON by the new defaults

    /** Pole footprint = a 3x3 block of pixels around the optical centre (a lone pixel's hit cell
     *  gets washed FREE by the neighbouring 8-ray spread — correct OctoMap behaviour at this rig). */
    private fun frame(centerMeters: Float) = FloatArray(64) { Float.POSITIVE_INFINITY }.also {
        for (r in 2..4) for (c in 2..4) it[r * 8 + c] = centerMeters
    }.let { DepthFrame(0L, 8, 8, 16f, 16f, 3.5f, 3.5f, it) }

    private fun poseDown(t: Long, north: Float = 0f) = GridPose(t, north, 0f, -4.7f, 0f, -1f)

    @Test fun depthHitAt3mMarksFineCells() {
        val g = RollingGrid(cfg)
        assertNotNull(g.fine)
        val t = 10_000L
        g.update(GridPose(t, 0f, 0f, -4.7f, 0f, 0f), frame(3.07f))
        // the 3.07 m return marks the coarse cell AND the fine cell containing the true surface
        assertEquals(CellState.OCCUPIED, g.query(3.07f, 0f, -4.7f, t))
        val f = g.fine!!
        assertEquals("fine cell at the true surface must be OCCUPIED", CellState.OCCUPIED, f.query(3.07f, 0f, -4.7f, t))
        assertTrue(f.occupiedCount(t) > 0)
        // the FREE corridor in front of the hit is written at fine resolution too (3.07-0.25 m band)
        assertEquals(CellState.FREE, f.query(2.9f, 0f, -4.7f, t))
    }

    @Test fun sceneAt8mLeavesFineGridEmpty() {
        val g = RollingGrid(cfg)
        val t = 20_000L
        g.update(GridPose(t, 0f, 0f, -4.7f, 0f, 0f), frame(8.0f))
        assertEquals("coarse still maps the 8 m pole", CellState.OCCUPIED, g.query(8.0f, 0f, -4.7f, t))
        val f = g.fine!!
        // identical scene beyond the 6 m near-field: the fine DDA ray cap is multiResNearM, so it
        // writes NOTHING at 8 m (free walk stops at 6 m, the 8 m hit is out of fine range).
        assertEquals("fine grid must hold zero OCCUPIED cells at > 6 m", 0, f.occupiedCount(t))
        assertTrue(f.occupancySnapshot(t).none {
            val c = VoxelKeys.centerOf(f.cfg, it.first)
            kotlin.math.hypot(kotlin.math.hypot((c[0] - 8f).toDouble(), c[1].toDouble()), (c[2] + 4.7f).toDouble()) < 1.0
        })
    }

    @Test fun fineCellsBeyondRetainRadiusArePruned() {
        val g = RollingGrid(cfg)
        val f = g.fine!!
        val key = VoxelKeys.keyOf(f.cfg, 5.05f, 0f, -5.5f)          // ~5.1 m of pose A, below the -1 deg ray band
        f.updateCell(key, f.cfg.lHit, 30_000L)
        // update at pose A (retention radius 7.5 m): the ~5 m cell survives
        g.update(poseDown(30_100L), frame(Float.POSITIVE_INFINITY))
        assertNotNull("cell inside retention must survive", f.occupancySnapshot(30_100L).firstOrNull { it.first == key })
        // update after the pose MOVED 3 m the other way: the cell now sits ~8.1 m from the pose,
        // beyond multiResNearM + 1.5 m retention — the next update drops it (rolling window).
        g.update(poseDown(30_200L, north = -3.0f), frame(Float.POSITIVE_INFINITY))
        assertTrue("stale fine cell beyond ~7.5 m of the CURRENT pose must be pruned",
            f.occupancySnapshot(30_200L).none { it.first == key })
    }

    @Test fun disableFlagRestoresExactBaseBehavior() {
        val off = GridConfig(raysX = 8, raysY = 8, multiResNearM = 0.0, multiResCellM = 0.0)
        val base = GridConfig(raysX = 8, raysY = 8, multiResNearM = -1.0, multiResCellM = 0.0)
        val gOff = RollingGrid(off); val gBase = RollingGrid(base)
        assertNull(gOff.fine); assertNull(gBase.fine)
        // identical scene sequence through a DISABLED grid and a "base-config" grid: identical
        // coarse stores => byte-identical to the pre-step2b base.
        val ops: (RollingGrid) -> Unit = { g ->
            g.update(GridPose(40_000L, 0f, 0f, -4.7f, 0f, 0f), frame(3.07f))
            g.updateCell(VoxelKeys.keyOf(g.cfg, 1.1f, 0f, -4.7f), g.cfg.lFree, 40_100L)
            g.update(poseDown(40_200L), frame(Float.POSITIVE_INFINITY))
        }
        ops(gOff); ops(gBase)
        val sOff = gOff.occupancySnapshot(40_200L).map { it.first }.sorted()
        val sBase = gBase.occupancySnapshot(40_200L).map { it.first }.sorted()
        assertEquals("disabled multi-res must leave the store exactly as the base", sBase, sOff)
        assertTrue(sOff.isNotEmpty())                     // the scene really did write something
        // and the ENABLED grid changes NOTHING on the coarse store either (step2b is additive):
        val gOn = RollingGrid(cfg)
        ops(gOn)
        val sOn = gOn.occupancySnapshot(40_200L).map { it.first }.sorted()
        assertEquals("enabled fine grid must never touch the coarse store", sBase, sOn)
        // fine store of the enabled grid saw the same free evidence near-field: the own-cell-style
        // direct FREE mark was mirrored (see coarseFreeMarksMirrorIntoFine).
        assertTrue(gOn.fine!!.occupiedCount(40_200L) > 0)  // the 3.07 m hit landed in fine too
    }

    @Test fun coarseFreeMarksMirrorIntoFineHitsAreNot() {
        val g = RollingGrid(cfg)
        g.update(poseDown(49_900L), frame(Float.POSITIVE_INFINITY))   // sets the ring origin (queries answer before this)
        val f = g.fine!!
        // the runner's own-cell / ground-clear API path: a coarse FREE delta covers the coarse
        // cell's whole volume, so every fine cell inside reads FREE.
        g.updateCell(VoxelKeys.keyOf(g.cfg, 3.07f, 0f, -4.7f), g.cfg.lFree, 50_000L)
        assertEquals(CellState.FREE, f.query(3.07f, 0f, -4.7f, 50_000L))
        assertEquals(CellState.FREE, g.query(3.07f, 0f, -4.7f, 50_000L))
        // a coarse OCC delta is deliberately NOT mirrored — the fine grid localizes hits with its
        // own rays, spreading a 0.25 m hit blob would re-smear what the fine grid exists to fix.
        val g2 = RollingGrid(cfg)
        g2.update(poseDown(49_900L), frame(Float.POSITIVE_INFINITY))
        repeat(4) { g2.updateCell(VoxelKeys.keyOf(g2.cfg, 3.07f, 0f, -4.7f), g2.cfg.lHit, 50_000L) }  // the cell was free-walked first, so one hit alone cannot flip it (OctoMap clamp semantics)
        assertEquals(CellState.OCCUPIED, g2.query(3.07f, 0f, -4.7f, 50_000L))
        assertNotEquals("coarse hit must NOT paint the fine cell occupied",
            CellState.OCCUPIED, g2.fine!!.query(3.07f, 0f, -4.7f, 50_000L))
    }
}
