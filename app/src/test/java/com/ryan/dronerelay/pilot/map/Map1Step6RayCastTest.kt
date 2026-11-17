package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 6 (docs/MAP1_GUIDE.md, v2): one frame + one pose -> update() with the Amanatides-Woo
 * DDA walk, the 15 m ray cap and the confidence gate (conf < minConf or masked pixels insert
 * NOTHING, not even free). Sky marks FREE only to the 15 m cap; sub-minRay junk and invalid
 * (NaN) poses write nothing; a nearer person blob ghosts unless masked (or low-confidence);
 * world query() agrees with queryCell, refuses before any update and outside the ±15 m window.
 */
class Map1Step6RayCastTest {
    private val fx = 42.7f
    private val pose = GridPose(0L, 0f, 0f, -1.5f, 0f, 0f)
    private val corridor = CenterBox(1.5f, 3.0f, -0.25f, 0.25f, -1.75f, -1.25f)

    private fun frame(v: Float, conf: FloatArray? = null) =
        DepthFrame(0L, 64, 36, fx, fx, 32f, 18f, FloatArray(64 * 36) { v }, conf)

    private fun gridWith(v: Float): RollingGrid = RollingGrid().apply { update(pose, frame(v)) }

    /** The person blob: centre patch (rows 13..22, cols 26..37 inclusive) at 5.0 m in a 6.5 m wall scene. */
    private val personRow0 = 13; private val personRow1 = 22
    private val personCol0 = 26; private val personCol1 = 37
    private fun blobFrame(): DepthFrame =
        frame(6.5f).apply { for (r in personRow0..personRow1) for (c in personCol0..personCol1) meters[r * 64 + c] = 5.0f }
    private val ghost = CenterBox(4.75f, 5.5f, -0.5f, 0.5f, -2.0f, -1.0f)
    private val wallBand = CenterBox(6.0f, 6.75f, -1.75f, 1.75f, -2.0f, -1.0f) // wider e: the masked centre columns cannot hit the wall

    @Test fun wallFrameMarksOccupiedAtTheRightRangeWithFreeBeforeIt() {
        val g = gridWith(6.5f)
        val hit = Map1Fixtures.countStates(g, CenterBox(6.0f, 6.75f, -0.25f, 0.25f, -1.75f, -1.25f), 0L)
        assertTrue("the 6.5 m hit must land in the n[6.0,6.75) band (saw ${hit.occupied})", hit.occupied >= 1)
        val before = Map1Fixtures.countStates(g, corridor, 0L)
        assertTrue("corridor before the wall: >=80% FREE (saw ${before.free}/${before.total})", before.free >= 0.8 * before.total)
        val behind = Map1Fixtures.countStates(g, CenterBox(7.5f, 9.0f, -0.5f, 0.5f, -2.0f, -1.0f), 0L)
        assertEquals("nothing may be written behind the wall", 0, behind.occupied)
    }

    @Test fun freeRunAheadOfTheHitIsContiguousNoGaps() {
        // all-3 m frame: the DDA is face-connected, so the whole run of cell centres the walk
        // passes through the corridor (n 1.0..2.75 step 0.25 band, e and down around the
        // camera line) must be FREE — no corner skips, no UNKNOWN gaps.
        val g = gridWith(3.0f)
        val box = CenterBox(1.0f, 3.0f, -0.25f, 0.25f, -1.75f, -1.25f)
        val c = Map1Fixtures.countStates(g, box, 0L)
        assertEquals("every centre in the pre-hit corridor is FREE: saw occ=${c.occupied} unk=${c.unknown} of ${c.total}", c.total, c.free)
    }

    @Test fun skyFrameMarksFreeOnlyUpToThe15mCap() {
        val g = gridWith(Float.POSITIVE_INFINITY)
        val nearMax = Map1Fixtures.countStates(g, CenterBox(14.0f, 15.0f, -0.25f, 0.25f, -1.75f, -1.25f), 0L)
        assertTrue("FREE cells must exist near the 15 m cap on the centre line (n 14.375/14.875 band)", nearMax.free >= 1)
        assertEquals("sky never marks OCCUPIED", 0, g.occupiedCount(0L))
        val beyond = Map1Fixtures.countStates(g, CenterBox(15.5f, 17.0f, -0.5f, 0.5f, -1.75f, -1.25f), 0L)
        assertEquals("memory ends at the 15 m cap: no FREE with a centre at n 15.5..17", 0, beyond.free)
    }

    @Test fun personBlobGhostsUnmaskedAndVanishesWhenMasked() {
        val gA = RollingGrid().apply { update(pose, blobFrame()) }
        val ghostA = Map1Fixtures.countStates(gA, ghost, 0L)
        assertTrue("an unmasked nearer person (5 m in a 6.5 m scene) must map as a ghost wall (saw ${ghostA.occupied})", ghostA.occupied >= 1)

        val gB = RollingGrid()
        val f2 = blobFrame()
        f2.maskBox(personRow0, personCol0, personRow1, personCol1) // inclusive person bbox
        gB.update(pose, f2)
        val ghostB = Map1Fixtures.countStates(gB, ghost, 0L)
        assertEquals("masked person rays insert NOTHING — no ghost, not even free behind", 0, ghostB.occupied)
        assertEquals("and nothing free appeared where the person was", 0, ghostB.free)
        val wall = Map1Fixtures.countStates(gB, wallBand, 0L)
        assertTrue("the wall behind must still map through the unmasked rays (saw ${wall.occupied})", wall.occupied >= 1)
    }

    @Test fun lowConfidencePatchBehavesLikeMasking() {
        // same 5.0-patch frame, but conf = 0.05 inside the person rect (below minConf 0.3), 1 elsewhere
        val conf = FloatArray(64 * 36) { 1f }
        for (r in personRow0..personRow1) for (c in personCol0..personCol1) conf[r * 64 + c] = 0.05f
        val g = RollingGrid()
        g.update(pose, DepthFrame(0L, 64, 36, fx, fx, 32f, 18f, blobFrame().meters, conf))
        val ghostC = Map1Fixtures.countStates(g, ghost, 0L)
        assertEquals("conf < minConf -> the ray inserts nothing at all (identical to maskBox)", 0, ghostC.occupied)
        assertEquals("and nothing free appeared below the person", 0, ghostC.free)
        val wall = Map1Fixtures.countStates(g, wallBand, 0L)
        assertTrue("wall intact through the trusted rays (saw ${wall.occupied})", wall.occupied >= 1)
    }

    @Test fun subMinRayJunkTrustsNothing() {
        val g = gridWith(0.1f) // below cfg.minRayM -> every ray is skipped
        assertEquals(0, g.occupiedCount(0L))
        val near = Map1Fixtures.countStates(g, CenterBox(1.0f, 3.0f, -0.25f, 0.25f, -1.75f, -1.25f), 0L)
        assertEquals("nothing written for near-plane junk", 0, near.free)
        assertEquals(0, near.occupied)
    }

    @Test fun invalidPoseLeavesTheGridUntouched() {
        val g = RollingGrid()
        g.update(GridPose(0L, Float.NaN, 0f, -1.5f, 0f, 0f), frame(6.5f))
        assertEquals(0, g.occupiedCount(0L))
        assertEquals("corridor stays UNKNOWN after a NaN-pose update", CellState.UNKNOWN, g.query(2.125f, -0.125f, -1.375f, 0L))
    }

    @Test fun worldQueryTracksTheRingOrigin() {
        val g = RollingGrid()
        // before ANY update there is no ring origin -> even a store-seeded cell is UNKNOWN via query()
        val seeded = VoxelKeys.keyOf(GridConfig(), 40.125f, 0.125f, -1.375f)
        g.updateCell(seeded, GridConfig().lHit, 0L) // direct store write does not set the origin
        assertEquals("query refuses before the first update (no origin yet)", CellState.UNKNOWN, g.query(40.125f, 0.125f, -1.375f, 0L))

        g.update(pose, frame(6.5f)) // origin <- cell of (0, 0, -1.5)
        val occC = floatArrayOf(6.625f, 0.125f, -1.375f)   // hit cell centre on the centre line: the 6.5 m range ends in cell n[6.5,6.75) (was 6.125 — an arithmetic slip in the red-wall spec: that cell is 0.375 m in FRONT of the hit)
        val freeC = floatArrayOf(2.125f, 0.125f, -1.375f)   // corridor cell the walk marked FREE
        for (c in listOf(occC, freeC)) {
            val k = VoxelKeys.keyOf(g.cfg, c[0], c[1], c[2])
            assertEquals("query must match queryCell at cell centre ${c.toList()}", g.queryCell(k, 0L), g.query(c[0], c[1], c[2], 0L))
        }
        assertEquals("the hit really reads OCCUPIED", CellState.OCCUPIED, g.query(occC[0], occC[1], occC[2], 0L))
        assertEquals("the corridor really reads FREE", CellState.FREE, g.query(freeC[0], freeC[1], freeC[2], 0L))
        assertEquals("n=30.25 is outside the ±15 m window / alias guard -> UNKNOWN",
            CellState.UNKNOWN, g.query(30.25f, 0f, -1.5f, 0L))
    }
}
