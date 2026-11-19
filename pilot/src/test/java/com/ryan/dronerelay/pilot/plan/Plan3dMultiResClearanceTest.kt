package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * PLAN-3Db step2b (t_2875e54f): the FUSED read path. ThinBlobClearance (thin-blob smear
 * envelope) and CrashEnvelope (crash-contact envelope) treat the occupancy as
 * coarse-OCCUPIED OR fine-OCCUPIED (the fine cell's OWN 0.10 m cube) — so a straight segment
 * threaded through a fine-only pole image is vetoed even when the coarse occupancy ALONE would
 * let it pass (the measured leak: smeared 0.25 m blobs let trajectories slip through adjacent
 * cell centres at a claimed ~0.6 m clearance while true clearance was < 0). The A* lattice stays
 * coarse-only (RyanAstar untouched).
 *
 * Scene: the coarse store holds NOTHING near the pole (its free walks alone leave the coarse cell
 * at 3.07 m non-occupied), while the fine near-field grid holds the 0.10 m pole image there
 * (fed through the public store API — exactly what the fine grid's own near-field DDA writes).
 */
class Plan3dMultiResClearanceTest {

    private val contactM = 0.65f          // live crashContactM (runner default)
    private val cell = 0.25f

    private fun seg(): List<RoutePoint> = (0..12).map { i ->
        RoutePoint(2.3f + 0.14f * i, 0f, -4.7f)     // straight cut through (3.07, 0, -4.7)
    }

    private fun markFinePole(f: RollingGrid, t: Long) {
        for (j in -1..1)
            f.updateCell(VoxelKeys.keyOf(f.cfg, 3.07f, 0f, -4.7f + 0.1f * j), f.cfg.lHit, t)
    }

    @Test fun fineOnlyCubeAt3mVetoesSegmentThatCoarseAlonePasses() {
        val base = RollingGrid(GridConfig(raysX = 8, raysY = 8, multiResNearM = 0.0, multiResCellM = 0.0))
        val fused = RollingGrid(GridConfig(raysX = 8, raysY = 8))                 // multi-res ON
        val tBase = 100_000L; val tFused = 100_500L                                 // distinct clocks per grid cache

        // coarse occupancy alone: empty coarse store => every coarse check passes (UNKNOWN is not
        // an OCC obstacle for these gates), proving the veto below comes from the FINE cells only.
        assertEquals(CellState.UNKNOWN, base.query(3.07f, 0f, -4.7f, tBase))
        assertTrue("coarse-only: crash envelope clear", CrashEnvelope.polylineClear(base, seg(), contactM, tBase, cell))
        assertTrue("coarse-only: thin-blob envelope clear", ThinBlobClearance.polylineClear(base, seg(), contactM, tBase, cell))

        // same scene with the fine near-field grid holding the pole image at 3.07 m:
        markFinePole(fused.fine!!, tFused)
        val f = fused.fine!!
        assertEquals("fine cell at the pole image is OCCUPIED (store-level: the fine grid's ring origin is unset in this synthetic scene)",
            CellState.OCCUPIED, f.queryCell(VoxelKeys.keyOf(f.cfg, 3.07f, 0f, -4.7f), tFused))
        assertEquals("the coarse cell itself stays NOT occupied (fine-only scene)",
            CellState.UNKNOWN, fused.query(3.07f, 0f, -4.7f, tFused))
        assertFalse("crash envelope must reject the segment through the fine-only cube",
            CrashEnvelope.polylineClear(fused, seg(), contactM, tFused, cell))
        assertFalse("thin-blob envelope must reject the segment through the fine-only cube",
            ThinBlobClearance.polylineClear(fused, seg(), contactM, tFused, cell))
    }

    @Test fun fineFusedDistanceUsesOwnCellVolumeAndRespectsTheMargin() {
        val g = RollingGrid(GridConfig(raysX = 8, raysY = 8))
        val t = 101_000L
        markFinePole(g.fine!!, t)
        // a point 0.65 + a clear slice away from the fine cube volume: crash arm passes but the
        // point sits right at the boundary, while the thin arm (0.65 + 0.45 smear margin) still
        // vetoes — the fine cube is measured as its OWN 0.10 m volume, not the coarse 0.25 one.
        val n = 3.07f + 0.05f + 0.70f                    // 0.70 m from the fine cube face
        assertTrue("crash arm: outside the 0.65 envelope of the fine cube",
            CrashEnvelope.pointClear(g, n, 0f, -4.7f, contactM, t, cell))
        assertFalse("thin arm: still inside requiredM(0.65) = 1.10 of a THIN fine obstacle",
            ThinBlobClearance.pointClear(g, n, 0f, -4.7f, contactM, t, cell))
        // well clear of the fine cells both arms pass (frozen behaviour when nothing is near)
        assertTrue(CrashEnvelope.pointClear(g, 6.5f, 0f, -4.7f, contactM, t, cell))
        assertTrue(ThinBlobClearance.pointClear(g, 6.5f, 0f, -4.7f, contactM, t, cell))
    }

    @Test fun envelopeOffKeepsTheFineGridOutOfTheVerdict() {
        val g = RollingGrid(GridConfig(raysX = 8, raysY = 8))
        markFinePole(g.fine!!, 102_000L)
        // crashContactM <= 0 = envelope OFF (frozen convention): BOTH objects answer "clear"
        // without consulting the fine grid — byte-identical envelope-off semantics.
        assertTrue(CrashEnvelope.polylineClear(g, seg(), 0f, 102_000L, cell))
        assertTrue(ThinBlobClearance.polylineClear(g, seg(), 0f, 102_000L, cell))
    }
}
