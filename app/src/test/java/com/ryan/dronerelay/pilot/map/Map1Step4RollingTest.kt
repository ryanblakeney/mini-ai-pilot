package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 4 (docs/MAP1_GUIDE.md): time and forgetting through the fake clock — multiplicative
 * decay toward UNKNOWN (never across the line toward the opposite state), the decayCutoff
 * fade-reset prune, and occupiedCount as a read-only view through the decay.
 * query()/world-point consistency moves to Map1Step6RayCastTest (step 4b ring origin).
 * NOTE: occupiedCount(nowMs) counts cells whose EFFECTIVE state at nowMs is OCCUPIED only.
 */
class Map1Step4RollingTest {
    private val cfg = GridConfig()

    @Test fun singleHitDecaysOccupiedToUnknownAfterOneTau() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 1f, 1f, 1f)
        g.updateCell(k, cfg.lHit, 0L) // stored 0.8473 at t=0
        assertEquals(CellState.OCCUPIED, g.queryCell(k, 0L))
        assertEquals("0.8473 * e^-0.5 = 0.514 > cutoff 0.35 -> still OCCUPIED", CellState.OCCUPIED, g.queryCell(k, 12_500L))
        assertEquals("0.8473 * e^-1  = 0.312 < cutoff 0.35 -> UNKNOWN", CellState.UNKNOWN, g.queryCell(k, 25_000L))
    }

    @Test fun fadingOccupiedNeverReadsFree() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 2f, 2f, 2f)
        g.updateCell(k, cfg.lHit, 0L)
        // decay crosses zero only asymptotically: every sampled eff stays >= 0, so the state
        // sequence goes OCCUPIED -> UNKNOWN and never contains FREE (decay never crosses toward free).
        for (t in longArrayOf(0L, 6_250L, 12_500L, 18_750L, 25_000L, 50_000L, 100_000L))
            assertNotEquals("a fading OCCUPIED cell at t=$t must never read FREE", CellState.FREE, g.queryCell(k, t))
    }

    @Test fun fadingFreeNeverReadsOccupied() {
        val g = RollingGrid(); val k = VoxelKeys.keyOf(cfg, 3f, 3f, 3f)
        g.updateCell(k, cfg.lFree, 0L) // stored -0.4055: FREE at t0, fades through UNKNOWN
        for (t in longArrayOf(0L, 6_250L, 12_500L, 18_750L, 25_000L, 50_000L, 100_000L))
            assertNotEquals("a fading FREE cell at t=$t must never read OCCUPIED", CellState.OCCUPIED, g.queryCell(k, t))
    }

    @Test fun pruneFadeResetsTheCellBelowTheCutoff() {
        val g = RollingGrid()
        val a = VoxelKeys.keyOf(cfg, 1f, 1f, 1f)
        val b = VoxelKeys.keyOf(cfg, 2f, 1f, 1f)
        g.updateCell(a, cfg.lHit, 0L)                    // cellA: one hit  = +0.8473
        repeat(3) { g.updateCell(b, cfg.lHit, 0L) }      // cellB: three hits = +2.5419
        assertEquals("both live at the write clock", 2, g.occupiedCount(0L))
        // at t=26000 (age 26 s, factor e^-1.04 = 0.3534):
        // cellA eff = 0.8473 * 0.3534 = 0.299 < cutoff 0.35 -> UNKNOWN (faded)
        // cellB eff = 2.5419 * 0.3534 = 0.898 -> still OCCUPIED
        assertEquals(1, g.occupiedCount(26_000L))
        assertEquals("prune resets exactly the faded cellA and counts it", 1, g.prune(GridPose(26_000L, 0f, 0f, 0f, 0f, 0f)))
        assertEquals("cellA is gone (reset frees its ring slot)", CellState.UNKNOWN, g.queryCell(a, 26_000L))
        assertEquals("cellB survived", CellState.OCCUPIED, g.queryCell(b, 26_000L))
        assertEquals(1, g.occupiedCount(26_000L))
    }
}
