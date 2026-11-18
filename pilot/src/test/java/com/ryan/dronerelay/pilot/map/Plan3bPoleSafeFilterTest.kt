package com.ryan.dronerelay.pilot.map

import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * PLAN-3Db step2a: pole-safe speckle filter.
 *
 * In this grid the anti-phantom filter IS the decay/evidence cutoff: a singly-sighted occupied
 * cell (one lHit) decays below `decayCutoff` after ~22 s, [RollingGrid.stateOf] reads it as
 * UNKNOWN and [RollingGrid.prune] drops it from the store — that is what erased the thin 5-12 cm
 * pole columns to 1-3 surviving z-levels. The step2a keep rule: a fading occupied-direction cell
 * whose cell DIRECTLY ABOVE or BELOW in the same xy column still carries occupied-direction
 * evidence is pole evidence, not speckle, and is kept (queried OCCUPIED, not pruned).
 *
 * Decay math used throughout: lHit = 0.8473, decayTauMs = 25 000 -> at age 30 000 ms the
 * effective log-odds are 0.8473 * exp(-1.2) = 0.2552: positive (occupied direction) but below
 * decayCutoff 0.35, i.e. exactly what the cutoff erases. At age 0 the same hit is OCCUPIED.
 */
class Plan3bPoleSafeFilterTest {

    private val hitAt = 0L
    private val faded = 30_000L   // lHit decays to 0.2552 < decayCutoff 0.35 here

    private fun key(n: Int, e: Int, d: Int) = VoxelKeys.packIdx(n, e, d)

    private fun poseAt(t: Long) = GridPose(t, 0f, 0f, 0f, 0f, 0f)

    // ---- (a) isolated single occupied cell: filtered EXACTLY as before ----

    @Test fun freshIsolatedOccupiedCellIsOccupiedBaseline() {
        val g = RollingGrid()
        g.updateCell(key(0, 0, 0), g.cfg.lHit, hitAt)
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 0), hitAt))
    }

    @Test fun isolatedSingleHitStillDecaysToUnknownAndIsPruned() {
        val g = RollingGrid()
        g.updateCell(key(0, 0, 0), g.cfg.lHit, hitAt)
        // below the cutoff with no vertical neighbour: UNKNOWN exactly as before step2a
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 0, 0), faded))
        assertEquals(0, g.occupiedCount(faded))
        // and prune still drops it from the store
        assertEquals(1, g.prune(poseAt(faded)))
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 0, 0), hitAt)) // absent from store now
    }

    // ---- (b) vertical pair in the same xy column: BOTH kept where they used to be deleted ----

    @Test fun fadingCellWithFreshOccupiedVerticalNeighbourIsKept() {
        val g = RollingGrid()
        g.updateCell(key(0, 0, 0), g.cfg.lHit, hitAt)          // fading pole cell
        g.updateCell(key(0, 0, 1), g.cfg.lHit, faded)          // neighbour directly below, fresh
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 0), faded))  // kept, not speckle
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 1), faded))
        assertEquals(2, g.occupiedCount(faded))
        // prune must NOT drop the kept cell either: nothing is removed at the faded clock
        assertEquals(0, g.prune(poseAt(faded)))
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 0), faded))
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 1), faded))
        assertEquals(2, g.occupancySnapshot(faded).size)
    }

    @Test fun synchronizedFadingVerticalPairIsMutuallyKept() {
        // The measured pole case: the whole thin column is sighted at one tick and decays as a
        // unit — each fading cell is the other's vertical evidence, so the pair survives the cutoff.
        val g = RollingGrid()
        g.updateCell(key(0, 0, 0), g.cfg.lHit, hitAt)
        g.updateCell(key(0, 0, 1), g.cfg.lHit, hitAt)
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 0), faded))
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 1), faded))
        assertEquals(0, g.prune(poseAt(faded)))
        assertEquals(2, g.occupancySnapshot(faded).size)
    }

    @Test fun tallerPoleColumnKeepsEveryLevelWhileAnAdjacentPairHolds() {
        // 3-level pole, all sighted at one tick: the middle cell keeps the top and the bottom keeps
        // the middle, so the whole column stays occupied instead of collapsing to 1-3 levels.
        val g = RollingGrid()
        for (d in 0..2) g.updateCell(key(0, 0, d), g.cfg.lHit, hitAt)
        for (d in 0..2) assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, d), faded))
        assertEquals(0, g.prune(poseAt(faded)))
        assertEquals(3, g.occupiedCount(faded))
    }

    // ---- (c) horizontal-only neighbours: behavior UNCHANGED ----

    @Test fun horizontalNeighbourDoesNotTriggerTheKeep() {
        val g = RollingGrid()
        g.updateCell(key(0, 0, 0), g.cfg.lHit, hitAt)
        g.updateCell(key(0, 1, 0), g.cfg.lHit, hitAt)          // same z, east neighbour only
        // both faded below the cutoff with no vertical evidence: UNKNOWN, pruned — as before
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 0, 0), faded))
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 1, 0), faded))
        assertEquals(0, g.occupiedCount(faded))
        assertEquals(2, g.prune(poseAt(faded)))
        assertEquals(0, g.occupancySnapshot(faded).size)
    }

    // ---- flag OFF: exact pre-step2a parity (cfg gate per GridConfig.poleSafeVerticalKeep) ----

    @Test fun flagOffRestoresPreStep2aCutoffBehavior() {
        val g = RollingGrid(GridConfig(poleSafeVerticalKeep = false))
        g.updateCell(key(0, 0, 0), g.cfg.lHit, hitAt)
        g.updateCell(key(0, 0, 1), g.cfg.lHit, hitAt)
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 0, 0), faded))
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 0, 1), faded))
        assertEquals(2, g.prune(poseAt(faded)))
    }
}
