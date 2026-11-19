package com.ryan.dronerelay.pilot.map

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

/**
 * PLAN-3Db step2d (t_2875e54f): a FINE-grid ray that runs to the range cap (cfg.maxRayM =
 * multiResNearM = 6 m) without a real measured surface must leave the cap cell UNKNOWN — the
 * step2b DDA marked it FREE at the end cell, and the eval occ dumps showed a phantom boundary of
 * marked cells at exactly the cap radius. Traversed cells before the cap keep the FREE treatment;
 * REAL hits at or below the cap are unchanged (occupied at the measured cell, free before it);
 * the COARSE store's behavior (cap-end marked FREE) is byte-identical to the base.
 *
 * Rig: 8x8 rays (fx=fy=16, cx=cy=3.5), pitch 0 -> ray (ri=3, ci=3) is EXACTLY +north at the
 * pose's own down level; a 3x3 centre patch carries the measured distance, every other pixel is
 * sky (POSITIVE_INFINITY: no return -> walk to cap, no hit).
 */
class FineGridRangeCapTest {

    private val cfg = GridConfig(raysX = 8, raysY = 8)

    private fun frame(meters: Float) = FloatArray(64) { Float.POSITIVE_INFINITY }.also {
        for (r in 2..4) for (c in 2..4) it[r * 8 + c] = meters
    }.let { DepthFrame(0L, 8, 8, 16f, 16f, 3.5f, 3.5f, it) }

    private fun pose(t: Long) = GridPose(t, 0f, 0f, -4.7f, 0f, 0f)

    /** The fine cell the exactly-horizontal centre ray runs out of range inside (cell 59 spans [5.9, 6.0) m north). */
    private fun fineCapCellProbe(f: RollingGrid, t: Long) = f.query(5.95f, 0f, -4.7f, t)

    @Test fun measuredSurfaceBeyondCap_leavesNoOccupiedAtCap_freeWalkReachesCap() {
        val g = RollingGrid(cfg)
        val f = g.fine!!
        val t = 10_000L
        g.update(pose(t), frame(8.0f))                                   // every measured surface at 8 m > 6 m cap
        assertEquals("coarse still maps the 8 m surface", CellState.OCCUPIED, g.query(8.0f, 0f, -4.7f, t))
        // (1) ZERO OCCUPIED fine cells anywhere — in particular no shell at/around the 6 m cap.
        assertEquals("fine grid must hold zero OCCUPIED cells when nothing is inside the cap", 0, f.occupiedCount(t))
        assertTrue(f.occupancySnapshot(t).none {
            val c = VoxelKeys.centerOf(f.cfg, it.first)
            hypot(hypot((c[0] - 0f).toDouble(), c[1].toDouble()), (c[2] + 4.7).toDouble()) in 5.75..6.05
        })
        // free marks along the walk up to the cap: mid-walk cell and the cell just inside the cap
        // stay FREE (legitimate coarse free evidence mirrored at coarse granularity to 6.0 m).
        assertEquals(CellState.FREE, f.query(3.0f, 0f, -4.7f, t))
        assertEquals(CellState.FREE, f.query(5.85f, 0f, -4.7f, t))
    }

    @Test fun capTerminationOnTheFineDda_leavesCapCellUnknown() {
        // Drive the fine DDA directly (no coarse mirror interference): all-sky frame -> every ray
        // reaches the 6 m cap with hit == false. step2d: traversed cells FREE, cap cell UNWRITTEN.
        val f = RollingGrid(cfg).fine!!
        val t = 11_000L
        f.update(pose(t), frame(Float.POSITIVE_INFINITY))
        assertEquals("cells traversed before the cap are still FREE", CellState.FREE, f.query(3.0f, 0f, -4.7f, t))
        assertEquals("cell just inside the cap on the walk is FREE", CellState.FREE, f.query(5.85f, 0f, -4.7f, t))
        assertEquals("cap cell must stay UNKNOWN after a range-cap termination",
            CellState.UNKNOWN, fineCapCellProbe(f, t))
        assertEquals(0, f.occupiedCount(t))
    }

    @Test fun realSurfaceAt4m_stillMarksOccupiedInFine() {
        val g = RollingGrid(cfg)
        val f = g.fine!!
        val t = 12_000L
        g.update(pose(t), frame(4.0f))
        // hit at 4.0 m -> end cell = measured cell (4.025 m probe lands behind the surface edge)
        assertEquals("real hit <= cap must stay OCCUPIED at the measured fine cell",
            CellState.OCCUPIED, f.query(4.02f, 0f, -4.7f, t))
        assertEquals("free corridor before the hit unchanged", CellState.FREE, f.query(3.5f, 0f, -4.7f, t))
        assertEquals(CellState.OCCUPIED, g.query(4.02f, 0f, -4.7f, t))
    }

    @Test fun realSurfaceJustInsideCapAt5_9m_stillMarksOccupied() {
        // The sim-room wall at the 6 m boundary returns depth 5.9 m: a REAL hit <= cap, unchanged
        // behavior — occupied at the measured cell (5.925 m probe), not suppressed by step2d.
        val g = RollingGrid(cfg)
        val f = g.fine!!
        val t = 13_000L
        g.update(pose(t), frame(5.9f))
        assertEquals(CellState.OCCUPIED, f.query(5.92f, 0f, -4.7f, t))
    }

    @Test fun coarseGridBehaviorUnchanged_onIdenticalInputs() {
        // (3) parity: the COARSE store of a fine-enabled grid equals a fine-disabled grid on the
        // same op sequence (existing byte-identity idiom), AND the coarse cap-end keeps its base
        // FREE mark at the FULL 15 m cap (the sky frame free-walks every ray to cfg.maxRayM).
        val t0 = 14_000L
        val ops: (RollingGrid) -> Unit = { g ->
            g.update(pose(t0), frame(3.07f))
            g.updateCell(VoxelKeys.keyOf(g.cfg, 1.1f, 0f, -4.7f), g.cfg.lFree, t0 + 100L)
            g.update(pose(t0 + 200L), frame(Float.POSITIVE_INFINITY))
        }
        val gOff = RollingGrid(GridConfig(raysX = 8, raysY = 8, multiResNearM = 0.0, multiResCellM = 0.0))
        val gOn = RollingGrid(cfg)
        ops(gOff); ops(gOn)
        val sOff = gOff.occupancySnapshot(t0 + 200L).map { it.first }.sorted()
        val sOn = gOn.occupancySnapshot(t0 + 200L).map { it.first }.sorted()
        assertEquals("fine-enabled coarse store must stay byte-identical to the base", sOff, sOn)
        assertTrue("the scene must really have written something", sOn.isNotEmpty())
        // coarse cap-end treatment UNCHANGED by step2d: the 15 m cap cell of the horizontal ray is
        // still marked FREE by the coarse walk (cell 60 spans [15.0, 15.25)).
        assertEquals(CellState.FREE, gOn.query(15.0f, 0f, -4.7f, t0 + 200L))
        assertEquals(CellState.FREE, gOff.query(15.0f, 0f, -4.7f, t0 + 200L))
    }
}
