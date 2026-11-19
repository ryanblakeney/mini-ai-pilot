package com.ryan.dronerelay.live

import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import org.junit.Assert.*
import org.junit.Test

/** The 45-col scan + polar 72 from the live grid: empty grid, a wall at a known range, far cells ignored, vertical band respected. */
class StudentScanTest {
    /** RollingGrid with a ring origin set (query/occupiedKeys semantics) + wall pairs (speckle needs a neighbour per cell). */
    private fun gridAt(down: Float = -3f): RollingGrid {
        val g = RollingGrid(GridConfig.live())
        g.update(GridPose(1000L, 0f, 0f, down, 0f, 0f), DepthFrame(1000L, 4, 4, 4f, 4f, 2f, 2f, FloatArray(16) { Float.NaN }))
        return g
    }

    /** Paint a north-facing wall at cell-north x (with +0.25 m pair cells for the speckle filter), east span [e0,e1], at `down`. */
    private fun wall(g: RollingGrid, x: Float, e0: Float, e1: Float, down: Float) {
        var e = e0
        while (e <= e1 + 1e-4f) {
            g.updateCell(VoxelKeys.keyOf(g.cfg, x, e, down), 3f, 1000L)
            g.updateCell(VoxelKeys.keyOf(g.cfg, x + 0.25f, e, down), 3f, 1000L)
            e += 0.25f
        }
    }

    @Test fun emptyGrid_givesAllClearScanAndAllClearPolar() {
        val g = gridAt(); val keys = StudentScan.occKeys(g, 1000L)
        val sc = StudentScan.scan(g, keys, 0f, 0f, -3f, 0.0)
        val po = StudentScan.polar(g, keys, 0f, 0f, -3f, 0.0)
        assertEquals(45, sc.size); assertEquals(72, po.size)
        assertTrue(sc.all { it == 1.0f }); assertTrue(po.all { it == 1.0f })
    }

    @Test fun wallAt5m_blocksTheFacingColumnsAndPolarBins() {
        val g = gridAt(); wall(g, 5f, -2f, 2f, -3f)
        val keys = StudentScan.occKeys(g, 1000L)
        assertTrue("wall passes speckle", keys.isNotEmpty())
        val sc = StudentScan.scan(g, keys, 0f, 0f, -3f, 0.0)
        assertEquals(5.0f / 8f, sc[22], 0.02f)                              // centre column: wall at 5.0 m (march step 0.05)
        assertTrue("edge column clear: ${sc[0]}", sc[0] == 1.0f)             // 5*tan(33.5deg)=3.3 m > wall half 2 m -> outer columns read past it
        assertTrue(sc[44] == 1.0f)
        assertTrue("facing columns near wall: ${sc[20]} ${sc[24]}", sc[20] < 1.0f && sc[24] < 1.0f)
        val po = StudentScan.polar(g, keys, 0f, 0f, -3f, 0.0)
        val expected = Math.sqrt(25.0 - 1.05 * 1.05) / 6.0                   // nearest blocker along: d*cos(half)/6 with d=5
        assertEquals(expected.toFloat(), po[0], 0.05f)                       // body bin 0 = straight ahead
        assertEquals(1.0f, po[36], 1e-6f)                                    // straight behind is clear
        assertTrue(po.all { it in 1f / 6f..1.0f + 1e-6f })
    }

    @Test fun cellsBeyondScanAndPolarRangeAreIgnored() {
        val g = gridAt(); wall(g, 9f, -2f, 2f, -3f)                          // 9 m: > RMAX 8 and > polar 6
        val keys = StudentScan.occKeys(g, 1000L)
        assertTrue(StudentScan.scan(g, keys, 0f, 0f, -3f, 0.0).all { it == 1.0f })
        assertTrue(StudentScan.polar(g, keys, 0f, 0f, -3f, 0.0).all { it == 1.0f })
    }

    @Test fun verticalBandRespected() {
        val g = gridAt(); wall(g, 5f, -2f, 2f, -5f)                          // wall 2 m below the drone: outside the +-0.5 m band
        val keys = StudentScan.occKeys(g, 1000L)
        assertTrue(StudentScan.scan(g, keys, 0f, 0f, -3f, 0.0).all { it == 1.0f })
        assertTrue(StudentScan.polar(g, keys, 0f, 0f, -3f, 0.0).all { it == 1.0f })
    }

    @Test fun bothViewsFitTheJvmBudget() {
        val g = gridAt()
        for (n in 0..19) wall(g, 3f + 0.25f, n * 0.25f - 2.5f, n * 0.25f - 2.5f, -3f)   // scattered near cells
        val keys = StudentScan.occKeys(g, 1000L)
        val t0 = System.nanoTime()
        repeat(20) { StudentScan.scan(g, keys, 0f, 0f, -3f, 0.7); StudentScan.polar(g, keys, 0f, 0f, -3f, 0.7) }
        val ms = (System.nanoTime() - t0) / 20 / 1_000_000
        assertTrue("scan+polar took $ms ms", ms < 50)                        // generous JVM budget check (< 5 ms target on tiny fixtures)
    }
}
