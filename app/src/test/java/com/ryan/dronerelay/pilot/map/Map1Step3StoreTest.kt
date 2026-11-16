package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 3 (docs/MAP1_GUIDE.md): the log-odds store — thresholds, clamps and time-decay
 * behaviour distinguishable through the two clamp tests (guide §Step 3 + M5_DESIGN §5).
 */
class Map1Step3StoreTest {
    private val cfg = GridConfig()

    @Test fun threeHitsCrossOccupied() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 1f, 1f, 1f)
        g.updateCell(k, cfg.lHit, 0L)
        assertEquals("one hit sits in UNKNOWN", CellState.UNKNOWN, g.queryCell(k, 0L))
        g.updateCell(k, cfg.lHit, 0L)
        g.updateCell(k, cfg.lHit, 0L)
        assertEquals("three hits at the same clock cross OCCUPIED", CellState.OCCUPIED, g.queryCell(k, 0L))
    }

    @Test fun twoFreesCrossFree() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 2f, 2f, 2f)
        g.updateCell(k, cfg.lFree, 0L)
        g.updateCell(k, cfg.lFree, 0L)
        assertEquals(CellState.FREE, g.queryCell(k, 0L))
    }

    @Test fun absentAndInBetweenAreUnknown() {
        val g = RollingGrid()
        assertEquals("never seen is UNKNOWN, never FREE", CellState.UNKNOWN, g.queryCell(VoxelKeys.keyOf(cfg, 9f, 9f, 9f), 0L))
        val k = VoxelKeys.keyOf(cfg, 3f, 3f, 3f)
        g.updateCell(k, cfg.lHit, 0L) // 0.85: observed but undecided is UNKNOWN, not free, not occupied
        assertEquals(CellState.UNKNOWN, g.queryCell(k, 0L))
    }

    @Test fun upperClampIsDecayDistinguishable() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 4f, 4f, 4f)
        repeat(10) { g.updateCell(k, cfg.lHit, 0L) } // clamps to lMax=3; unclamped would be 8.5
        // clamped:   3   * e^(-46050/25000) = 0.48  -> UNKNOWN
        // unclamped: 8.5 * e^(-46050/25000) = 1.35  -> OCCUPIED (wrong)
        assertEquals(CellState.UNKNOWN, g.queryCell(k, 46_050L))
    }

    @Test fun lowerClampIsDecayDistinguishable() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 5f, 5f, 5f)
        repeat(10) { g.updateCell(k, cfg.lFree, 0L) } // clamps to lMin=-2; unclamped would be -3.5
        g.updateCell(k, cfg.lHit, 17_329L)
        // clamped:   -2   * e^(-17329/25000) + 0.85 = -0.15 -> UNKNOWN
        // unclamped: -3.5 * e^(-17329/25000) + 0.85 = -0.90 -> FREE (wrong)
        assertNotEquals(CellState.FREE, g.queryCell(k, 17_329L))
    }

    @Test fun oneTauDecaysMoreThanItLooks() {
        val g = RollingGrid()
        val k1 = VoxelKeys.keyOf(cfg, 6f, 6f, 6f)
        g.updateCell(k1, cfg.lHit, 0L)
        g.updateCell(k1, cfg.lHit, 25_000L) // 0.85*e^-1 + 0.85 ≈ 1.16
        assertEquals(CellState.OCCUPIED, g.queryCell(k1, 25_000L))
        val k2 = VoxelKeys.keyOf(cfg, 7f, 7f, 7f)
        g.updateCell(k2, cfg.lHit, 0L)
        g.updateCell(k2, cfg.lHit, 50_000L) // 0.85*e^-2 + 0.85 ≈ 0.965 < 1.0
        assertEquals(CellState.UNKNOWN, g.queryCell(k2, 50_000L))
    }
}
