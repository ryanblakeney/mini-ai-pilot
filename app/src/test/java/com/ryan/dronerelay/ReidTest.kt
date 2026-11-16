package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.VelCmd

import org.junit.Assert.*
import org.junit.Test

/**
 * Synthetic ReID check: two "people" are flat-coloured rectangles (head strip + shirt + trousers) on a common ground colour;
 * the SAME person is re-rendered shifted +3 px with an 8% brightness jitter. Thresholds are >= 0.90 same, < 0.75 different
 * on the CENTRED scale [ReID.similarity] uses.
 * NOTE (measured 2026-11-11, after the f[49..51] global-RGB fix): mean-centring removes the shared background/brightness
 * component, so on the centred scale same-person = 0.998 and A-B = 0.004 - the discriminating part remains the
 * hue x saturation histogram around the mean.
 */
class ReidTest {
    private val W = 128; private val H = 96
    private val bg = 0xFF707A62.toInt()                                   // olive ground
    private val skin = 0xFFD8A878.toInt()
    private val shirtA = 0xFFD23A2A.toInt(); private val pantsA = 0xFF2A42C8.toInt()   // person A: red shirt, blue trousers
    private val shirtB = 0xFF2FA040.toInt(); private val pantsB = 0xFF18181C.toInt()   // person B: green shirt, black trousers

    private fun blank() = IntArray(W * H) { bg }
    private fun fill(px: IntArray, x1: Int, y1: Int, x2: Int, y2: Int, c: Int) { for (y in y1 until y2) for (x in x1 until x2) px[y * W + x] = c }
    private fun person(px: IntArray, x0: Int, y0: Int, shirt: Int, pants: Int) {       // 40 x 80 px
        fill(px, x0 + 12, y0, x0 + 28, y0 + 10, skin)
        fill(px, x0, y0 + 10, x0 + 40, y0 + 40, shirt)
        fill(px, x0, y0 + 40, x0 + 40, y0 + 80, pants)
    }
    private fun jch(v: Int, k: Float) = (v * k).toInt().coerceIn(0, 255)
    private fun frameWith(px: IntArray, k: Float = 1f) =
        RgbFrame(W, H, IntArray(px.size) { (0xFF shl 24) or (jch((px[it] shr 16) and 0xFF, k) shl 16) or (jch((px[it] shr 8) and 0xFF, k) shl 8) or jch(px[it] and 0xFF, k) }, 0L)
    private fun det(x1: Int, y1: Int, x2: Int, y2: Int) = Det(0, 0.9f, x1.toFloat() / W, y1.toFloat() / H, x2.toFloat() / W, y2.toFloat() / H)

    private val boxA = det(20, 8, 60, 88)

    /** The two synthetic persons' fingerprints — ReidEvalTest folds them into the mean for ReID.center. */
    fun syntheticPersonEmbeddings(): List<FloatArray> = listOf(
        ReID.embed(frameWith(blank().also { person(it, 20, 8, shirtA, pantsA) }), boxA)!!,
        ReID.embed(frameWith(blank().also { person(it, 20, 8, shirtB, pantsB) }), boxA)!!)

    private val embA get() = ReID.embed(frameWith(blank().also { person(it, 20, 8, shirtA, pantsA) }), boxA)!!

    @Test fun samePersonSurvivesShiftAndBrightness() {
        val eA = ReID.embed(frameWith(blank().also { person(it, 20, 8, shirtA, pantsA) }), boxA)!!
        val eA2 = ReID.embed(frameWith(blank().also { person(it, 23, 8, shirtA, pantsA) }, 1.08f), det(23, 8, 63, 88))!!
        assertEquals(54, eA.size)
        val s = ReID.similarity(eA, eA2)
        println("ReidTest same-person centred sim = $s")
        assertTrue("same-person sim too low: $s", s >= 0.90f)   // measured on the centred scale: see print
    }
    @Test fun differentPeopleAreDistinct() {
        val eB = ReID.embed(frameWith(blank().also { person(it, 20, 8, shirtB, pantsB) }), boxA)!!
        val s = ReID.similarity(embA, eB)
        println("ReidTest different-person centred sim = $s")
        assertTrue("different-person sim too high: $s", s < 0.75f)   // measured on the centred scale: see print
    }
    @Test fun bigEnoughAndUndersized() {
        assertFalse(ReID.bigEnough(frameWith(blank()), det(0, 0, 10, 80)))          // 10 px wide < 12
        assertFalse(ReID.bigEnough(frameWith(blank()), det(0, 0, 40, 16)))          // 16 px tall < 24
        assertFalse(ReID.bigEnough(frameWith(blank()), det(20, 8, 23, 88)))         // 3 px wide, 2.3% of frame
        assertTrue(ReID.bigEnough(frameWith(blank()), boxA))
        assertNull(ReID.embed(frameWith(blank()), det(0, 0, 10, 80)))               // undersized -> null fingerprint
    }
    @Test fun identicalIsOneAndPlainOrthogonalIsWrongPersonBand() {
        // Mean-centring shares the mean component between every pair, so two plain basis vectors are NOT
        // orthogonal any more: their centred cosine sits at ||m||^2/(1+||m||^2) ~ 0.428 (measured). What
        // matters is where that lands: below swapBelow, i.e. a non-matching fingerprint reads as wrong person.
        val a = FloatArray(54).also { it[0] = 1f }; val b = FloatArray(54).also { it[1] = 1f }
        assertEquals(1f, ReID.similarity(a, a), 1e-6f)
        assertEquals(0.4277f, ReID.similarity(a, b), 0.001f)
        assertTrue(ReID.similarity(a, b) < ReID.swapBelow)
    }
}

/** The lost-person plan: HOLD -> EXIT (toward the exit side) -> SCAN, appearance-only re-lock, wrong-person drop, budget give-up. */
class SearchFollowTest {
    private fun track(id: Int, cx: Float, h: Float = 0.5f, emb: FloatArray? = null, hits: Int = 3, seen: Long = 1000): Track {
        val tr = Track(id, 0, Det(0, 1f, cx - 0.1f, 0.5f - h / 2, cx + 0.1f, 0.5f + h / 2), 0, seen)
        tr.hits = hits; tr.embedding = emb; return tr
    }
    private fun obs(t: Track?, now: Long, all: List<Track> = emptyList()) = Observation(null, now, t, null, 0f, 0f, 0f, all)
    /**
     * A synthetic "look": mean embedding shifted by a +/- bin pair. PLAIN one-hots no longer read as different
     * people after mean-centering (any raw-orthogonal pair lands at ~0.43, the cos-baseline of the centred
     * scale); opposite bin pairs are decorrelated around the mean like real different outfits (measured:
     * sim(look(3), look(4)) = -0.032 < swapBelow < matchMin, sim(look(3), look(5)) = 0.317 < matchMin).
     */
    private fun look(i: Int) = FloatArray(54) { k -> when (k) { i -> 1f; (i + 1) % 54 -> -1f; else -> 0f } }

    @Test fun holdThenSweepTowardExitSideYawOnly() {
        val b = FollowBehavior({ 5f }, holdMs = 100, exitTurnDeg = 60f, searchYawDegS = 20f)
        b.step(obs(track(1, cx = 0.8f), 1000))                       // following a person on the RIGHT of frame
        assertEquals(VelCmd.ZERO, b.step(obs(null, 1200)))            // HOLD: they may walk back
        assertEquals(VelCmd.ZERO, b.step(obs(null, 1400)))            // HOLD -> EXIT switch tick
        val c = b.step(obs(null, 1500))                               // sweep back toward the side they left (right = +)
        assertTrue("yaw should be > 0, got $c", c.yawRate > 0f)
        assertEquals(0f, c.fwd, 1e-6f); assertEquals(0f, c.right, 1e-6f); assertEquals(0f, c.down, 1e-6f)  // yaw-only
    }
    @Test fun exitTurnsIntoScanAtExitDeg() {
        val b = FollowBehavior({ 5f }, holdMs = 0, exitTurnDeg = 5f, searchYawDegS = 20f)   // 2 deg per 100 ms step
        b.step(obs(track(1, cx = 0.8f), 1000))
        b.step(obs(null, 1200))                                       // HOLD flips straight to EXIT (holdMs = 0)
        b.step(obs(null, 1300)); assertEquals(FollowBehavior.Phase.EXIT, b.phase)   // 2 deg
        b.step(obs(null, 1400)); assertEquals(FollowBehavior.Phase.EXIT, b.phase)   // 4 deg
        b.step(obs(null, 1500)); assertEquals(FollowBehavior.Phase.SCAN, b.phase)   // 6 deg >= 5 -> SCAN
    }
    @Test fun givesUpOnlyAfterSearchBudget() {
        val b = FollowBehavior({ 5f }, holdMs = 100, searchBudgetMs = 500)
        b.step(obs(track(1, cx = 0.5f), 1000))
        b.step(obs(null, 1200)); assertFalse(b.finished)
        b.step(obs(null, 2000)); assertTrue(b.finished)               // 800 ms of searching > 500 ms budget
        assertEquals(VelCmd.ZERO, b.step(obs(null, 2100)))
    }
    @Test fun relockOnAppearanceMatchThenChasing() {
        val b = FollowBehavior({ 5f }, holdMs = 100)
        val mine = look(3)
        b.step(obs(track(1, cx = 0.5f, emb = mine), 1000))            // lock captures the fingerprint
        b.step(obs(null, 1200))                                       // lost
        val found = track(7, cx = 0.3f, emb = look(3))                // same LOOKS, fresh track id
        b.step(obs(null, 1250, listOf(found))); assertNull(b.consumeReLock())   // match 1 of 3: one frame is never enough
        b.step(obs(null, 1275, listOf(found))); assertNull(b.consumeReLock())   // 2 of 3
        assertEquals(VelCmd.ZERO, b.step(obs(null, 1300, listOf(found))))  // stand still on the re-lock tick
        assertEquals(7, b.consumeReLock() ?: -1)
        assertNull(b.consumeReLock())                                 // consumed exactly once
        assertEquals(FollowBehavior.Phase.CHASING, b.phase)
    }
    @Test fun twoSimilarLooksIsNoGuess() {
        val b = FollowBehavior({ 5f }, holdMs = 100)
        b.step(obs(track(1, cx = 0.5f, emb = look(3)), 1000))
        b.step(obs(null, 1200))
        val c1 = track(7, cx = 0.3f, emb = look(3)); val c2 = track(8, cx = 0.7f, emb = look(3))
        b.step(obs(null, 1250, listOf(c1, c2)))                       // best == second: no clear winner -> keep searching
        assertNull(b.consumeReLock())
        assertEquals(FollowBehavior.Phase.HOLD, b.phase)
    }
    @Test fun wrongPersonDropKeepsFingerprintAndSearches() {
        val b = FollowBehavior({ 5f }, holdMs = 100, swapAfter = 5)
        val mine = look(3)
        val tr = track(1, cx = 0.5f, emb = mine)
        b.step(obs(tr, 1000))                                         // wantEmb = mine
        for (i in 0 until 5) { tr.embedding = look(4); b.step(obs(tr, 2000L + i * 100)) }  // tracker swapped identity 5 steps
        assertEquals(FollowBehavior.Phase.HOLD, b.phase)              // dropped into the search plan
        assertFalse(b.finished)
        b.step(obs(null, 3000, listOf(track(9, cx = 0.5f, emb = look(5)))))  // a different person must NOT be re-locked
        assertNull(b.consumeReLock())
        assertEquals(FollowBehavior.Phase.EXIT, b.phase)              // still searching (hold expired)
    }
    @Test fun retargetResetDropsOldIdentity() {
        val b = FollowBehavior({ 5f }, holdMs = 100, swapAfter = 2)
        b.step(obs(track(1, cx = 0.5f, emb = look(3)), 1000))          // locked onto person A (wantEmb = look(3))
        b.resetIdentity()                                              // tap-retarget onto a different person
        assertNull(b.consumeReLock())                                  // no re-lock of A pending
        val fresh = track(2, cx = 0.5f, emb = look(9))                 // person B, dissimilar look
        repeat(5) { i -> b.step(obs(fresh, 2000L + i * 100)) }         // without the reset the old wantEmb would read B as a wrong person and drop to search
        assertEquals(FollowBehavior.Phase.CHASING, b.phase)            // with the reset B is adopted as the new identity
    }
}
