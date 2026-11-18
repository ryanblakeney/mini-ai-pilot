package com.ryan.dronerelay.pilot.map

import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * PLAN-3Db step2a / step2a2: pole-safe speckle filter.
 *
 * In this grid the anti-phantom filter IS the decay/evidence cutoff: a singly-sighted occupied
 * cell (one lHit) decays below `decayCutoff` after ~22 s, [RollingGrid.stateOf] reads it as
 * UNKNOWN and [RollingGrid.prune] drops it from the store — that is what erased the thin 5-12 cm
 * pole columns to 1-3 surviving z-levels.
 *
 * step2a keep rule (vertical pair = pole evidence) was measured TOO permissive in the 32-seed sim
 * eval: two independent single-sighting specks stacked vertically kept each other alive as phantom
 * walls. step2a2 refines it: a fading occupied-direction cell is kept ONLY when THIS cell carries
 * >= 2 hit confirmations AND the cell directly above or below it in the same xy column still
 * carries occupied-direction evidence (eff > occAt). Single-hit speckle pairs die again.
 *
 * Decay math used throughout (lHit = 0.8473, decayTauMs = 25 000):
 * - one hit at age 30 000 ms: 0.8473 * exp(-1.2) = 0.2552 — positive but below cutoff 0.35.
 * - two hits at age 60 000 ms: 2 * 0.8473 * exp(-2.4) = 0.1528 — the same fading band, so a
 *   double-hit cell can sit in the erased zone exactly like a single-hit one at 30 s.
 * At age 0 a hit is OCCUPIED.
 */
class Plan3bPoleSafeFilterTest {

    private val hitAt = 0L
    private val faded = 30_000L     // single hit decays to 0.2552 < decayCutoff 0.35 here
    private val fadedSlow = 60_000L // double hit decays to 0.1528 < decayCutoff 0.35 here

    private fun key(n: Int, e: Int, d: Int) = VoxelKeys.packIdx(n, e, d)

    private fun poseAt(t: Long) = GridPose(t, 0f, 0f, 0f, 0f, 0f)

    private fun RollingGrid.doubleHit(n: Int, e: Int, d: Int) {
        updateCell(key(n, e, d), cfg.lHit, hitAt)
        updateCell(key(n, e, d), cfg.lHit, hitAt)   // 2 hit confirmations, both at t = 0
    }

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

    @Test fun isolatedDoubleHitCellWithNoNeighbourStillDecaysToUnknownAndIsPruned() {
        // step2a2: hit confirmations alone are NOT enough — the vertical neighbour is required too.
        val g = RollingGrid()
        g.doubleHit(0, 0, 0)
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 0, 0), fadedSlow))
        assertEquals(1, g.prune(poseAt(fadedSlow)))
    }

    // ---- (b) step2a2 flip: vertically-adjacent SINGLE-hit fading pair is PRUNED, not kept ----

    @Test fun fadingSingleHitVerticalPairIsNoLongerMutuallyKept() {
        // The phantom-wall case the 32-seed eval caught: two independent single-sighting specks,
        // stacked in one column, sighted at the same tick. Under step2a they kept each other alive;
        // under step2a2 neither clears the >= 2 confirmations bar, so BOTH die at the cutoff.
        val g = RollingGrid()
        g.updateCell(key(0, 0, 0), g.cfg.lHit, hitAt)
        g.updateCell(key(0, 0, 1), g.cfg.lHit, hitAt)
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 0, 0), faded))
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 0, 1), faded))
        assertEquals(0, g.occupiedCount(faded))
        assertEquals(2, g.prune(poseAt(faded)))
        assertEquals(0, g.occupancySnapshot(faded).size)
    }

    // ---- (c) step2a2 keep: >= 2 confirmations + occupied vertical neighbour ----

    @Test fun fadingDoubleHitCellWithFreshOccupiedVerticalNeighbourIsKept() {
        val g = RollingGrid()
        g.doubleHit(0, 0, 0)                                    // confirmed pole cell, fading
        g.updateCell(key(0, 0, 1), g.cfg.lHit, fadedSlow)       // neighbour directly below, fresh
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 0), fadedSlow))  // kept, not speckle
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 1), fadedSlow))
        assertEquals(2, g.occupiedCount(fadedSlow))
        // prune must NOT drop the kept cell either: nothing is removed at the fadedSlow clock
        assertEquals(0, g.prune(poseAt(fadedSlow)))
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 0), fadedSlow))
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 1), fadedSlow))
        assertEquals(2, g.occupancySnapshot(fadedSlow).size)
    }

    @Test fun synchronizedFadingConfirmedVerticalPairIsMutuallyKept() {
        // The measured pole case: the whole thin column is sighted repeatedly (>= 2 hits per cell)
        // and decays as a unit — each fading cell is the other's vertical evidence, so the pair
        // survives the cutoff that erases the single-hit speckle pair above.
        val g = RollingGrid()
        g.doubleHit(0, 0, 0)
        g.doubleHit(0, 0, 1)
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 0), fadedSlow))
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, 1), fadedSlow))
        assertEquals(0, g.prune(poseAt(fadedSlow)))
        assertEquals(2, g.occupancySnapshot(fadedSlow).size)
    }

    @Test fun tallerConfirmedPoleColumnKeepsEveryLevelWhileAnAdjacentPairHolds() {
        // 3-level pole, every level confirmed (2 hits), all decaying together: the middle cell
        // keeps the top and the bottom keeps the middle, so the whole column stays occupied.
        val g = RollingGrid()
        for (d in 0..2) g.doubleHit(0, 0, d)
        for (d in 0..2) assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 0, d), fadedSlow))
        assertEquals(0, g.prune(poseAt(fadedSlow)))
        assertEquals(3, g.occupiedCount(fadedSlow))
    }

    // ---- (d) horizontal-only neighbours: never trigger the keep ----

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

    @Test fun confirmedFadingCellWithFreshHorizontalNeighbourOnlyIsStillPruned() {
        // step2a2: even with >= 2 confirmations, an east/west neighbour never substitutes for the
        // vertical neighbour — the keep is vertical-only.
        val g = RollingGrid()
        g.doubleHit(0, 0, 0)                                   // confirmed, fading at fadedSlow
        g.updateCell(key(0, 1, 0), g.cfg.lHit, fadedSlow)      // fresh east neighbour, same z
        assertEquals(CellState.OCCUPIED, g.queryCell(key(0, 1, 0), fadedSlow))
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 0, 0), fadedSlow))
        assertEquals(1, g.prune(poseAt(fadedSlow)))            // only the fading cell is dropped
        assertEquals(1, g.occupancySnapshot(fadedSlow).size)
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

    @Test fun flagOffEvenConfirmedFadingCellWithOccupiedNeighbourDecays() {
        // flag-off parity on the step2a2 keep case: hit counters are tracked but never consulted.
        val g = RollingGrid(GridConfig(poleSafeVerticalKeep = false))
        g.doubleHit(0, 0, 0)
        g.updateCell(key(0, 0, 1), g.cfg.lHit, fadedSlow)
        assertEquals(CellState.UNKNOWN, g.queryCell(key(0, 0, 0), fadedSlow))
        assertEquals(1, g.prune(poseAt(fadedSlow)))
    }
}
