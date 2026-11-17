package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 3 (docs/MAP1_GUIDE.md): the OctoMap sensor store (guide §Step 3 + M5_DESIGN §5).
 * lHit = +0.8473 (P 0.7) > occAt 0 makes one hit OCCUPIED; lFree = -0.4055 (P 0.4) equals
 * freeAt exactly (same constant) so one miss reads FREE; repeats push toward the clamps;
 * |eff| < decayCutoff (0.35) reads UNKNOWN. The clamp tests time the decay so a clamped and
 * an unclamped store would DISAGREE at the queried clock.
 */
class Map1Step3StoreTest {
    private val cfg = GridConfig()

    @Test fun oneHitMakesOccupied() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 1f, 1f, 1f)
        g.updateCell(k, cfg.lHit, 0L) // stored +0.8473 > occAt(0) and |0.8473| > cutoff 0.35
        assertEquals("one observation of a surface (P 0.7 > 0.5) is OCCUPIED", CellState.OCCUPIED, g.queryCell(k, 0L))
    }

    @Test fun oneMissMakesFree() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 2f, 2f, 2f)
        g.updateCell(k, cfg.lFree, 0L) // stored -0.4055 == freeAt exactly (same constant); |eff| 0.4055 > cutoff
        assertEquals("one observation of emptiness (P 0.4) sits exactly on the FREE line", CellState.FREE, g.queryCell(k, 0L))
    }

    @Test fun hitAfterMissIsOccupied() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 3f, 3f, 3f)
        g.updateCell(k, cfg.lFree, 0L) // -0.4055
        g.updateCell(k, cfg.lHit, 0L)  // -0.4055 + 0.8473 = +0.4418
        assertEquals("0.4418 > cutoff 0.35 and > occAt 0 -> OCCUPIED", CellState.OCCUPIED, g.queryCell(k, 0L))
    }

    @Test fun absentCellsAreUnknownAtAnyTime() {
        val g = RollingGrid()
        val k = VoxelKeys.keyOf(cfg, 9f, 9f, 9f)
        assertEquals("never seen is UNKNOWN, never FREE", CellState.UNKNOWN, g.queryCell(k, 0L))
        assertEquals(CellState.UNKNOWN, g.queryCell(k, 60_000L))
        assertEquals("an hour later it is still UNKNOWN", CellState.UNKNOWN, g.queryCell(k, 3_600_000L))
    }

    @Test fun queryCellIsReadOnly() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 8f, 8f, 8f)
        g.updateCell(k, cfg.lHit, 0L) // stored 0.8473 at t=0
        assertEquals(CellState.OCCUPIED, g.queryCell(k, 0L))
        // age it far out through a read: 0.8473 * e^(-40000/25000) = 0.171 < cutoff 0.35 -> UNKNOWN
        assertEquals(CellState.UNKNOWN, g.queryCell(k, 40_000L))
        assertEquals("the aged read must not mutate the store — re-query at t0 is OCCUPIED again",
            CellState.OCCUPIED, g.queryCell(k, 0L))
    }

    @Test fun upperClampIsDecayDistinguishable() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 4f, 4f, 4f)
        repeat(20) { g.updateCell(k, cfg.lHit, 0L) } // clamps to lMax=3.51; unclamped would be 16.946
        g.updateCell(k, cfg.lFree, 74_783L)
        // decayed at age 74783 ms: e^(-2.991) = 0.0503
        // clamped:   3.51  * 0.0503 - 0.4055 = -0.229 -> |eff| < cutoff -> UNKNOWN
        // unclamped: 16.946* 0.0503 - 0.4055 = +0.445 -> would read OCCUPIED (wrong)
        assertEquals(CellState.UNKNOWN, g.queryCell(k, 74_783L))
    }

    @Test fun lowerClampIsDecayDistinguishable() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 5f, 5f, 5f)
        repeat(20) { g.updateCell(k, cfg.lFree, 0L) } // clamps to lMin=-2.0; unclamped would be -8.11
        g.updateCell(k, cfg.lHit, 30_091L)
        // decayed at age 30091 ms: e^(-1.2036) = 0.3001
        // clamped:   -2.0  * 0.3001 + 0.8473 = +0.247 -> |eff| < cutoff -> UNKNOWN
        // unclamped: -8.11 * 0.3001 + 0.8473 = -1.587 -> would read FREE (wrong)
        val s = g.queryCell(k, 30_091L)
        assertEquals(CellState.UNKNOWN, s)
        assertNotEquals("an unclamped store would have decayed deep enough to read FREE", CellState.FREE, s)
    }
}
