package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 4 (docs/MAP1_GUIDE.md): time and forgetting — decay through the fake clock, the world
 * point query, radius pruning and the |l_eff| < 0.05 fully-faded drop.
 * NOTE: occupiedCount(nowMs) counts voxels whose EFFECTIVE state at nowMs is OCCUPIED only.
 */
class Map1Step4RollingTest {
    private val cfg = GridConfig()

    @Test fun occupiedDecaysToUnknownAfterOneTau() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 1f, 1f, 1f)
        repeat(3) { g.updateCell(k, cfg.lHit, 0L) } // stored 2.55 at t=0
        assertEquals(CellState.OCCUPIED, g.queryCell(k, 0L))
        assertEquals("2.55 * e^-0.5 = 1.55 still OCCUPIED", CellState.OCCUPIED, g.queryCell(k, 12_500L))
        assertEquals("2.55 * e^-1 = 0.938 after a full tau -> UNKNOWN", CellState.UNKNOWN, g.queryCell(k, 25_000L))
    }

    @Test fun worldQueryAgreesWithCellQuery() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 2f, 2f, -1f)
        repeat(3) { g.updateCell(k, cfg.lHit, 0L) }
        val c = VoxelKeys.centerOf(cfg, k)
        assertEquals(g.queryCell(k, 0L), g.query(c[0], c[1], c[2], 0L))
        assertEquals("a never-seen point is UNKNOWN", CellState.UNKNOWN, g.query(17.3f, -11.2f, 5.5f, 0L))
    }

    @Test fun pruneDropsTheCellBeyondTheRadius() {
        val g = RollingGrid()
        val keep = VoxelKeys.keyOf(cfg, 25.125f, 0.125f, 0.125f) // centre 25.1 m from pose -> kept
        val drop = VoxelKeys.keyOf(cfg, 31.125f, 0.125f, 0.125f) // centre 31.1 m from pose -> dropped
        repeat(3) { g.updateCell(keep, cfg.lHit, 0L); g.updateCell(drop, cfg.lHit, 0L) } // both OCCUPIED at t=0
        assertEquals(2, g.occupiedCount(0L))
        assertEquals("exactly the 31.1 m cell is outside the 30 m radius", 1, g.prune(GridPose(0L, 0f, 0f, 0f, 0f, 0f)))
        assertEquals(1, g.occupiedCount(0L))
        assertEquals(CellState.OCCUPIED, g.queryCell(keep, 0L))
    }

    @Test fun pruneDropsFullyFadedVoxels() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 1f, 1f, 1f)
        g.updateCell(k, cfg.lHit, 0L) // single hit: 0.85 * e^-8 ≈ 0.0003 after 200 s -> |l_eff| < 0.05
        assertEquals(1, g.prune(GridPose(200_000L, 0f, 0f, 0f, 0f, 0f)))
    }
}
