package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/**
 * Pre-engage re-find ([PreEngageReFinder]): the tap-selected person walks out of frame and back BEFORE Engage — the
 * selection must follow their appearance, not the (dead) track id. Fixtures follow SearchFollowTest: `look(i)` pairs are
 * decorrelated around the ReID mean — sim(look(i), look(i)) = 1.0, sim(look(3), look(4)) ~ -0.03 and
 * sim(look(3), look(5)) ~ 0.317, both < ReID.matchMin (see ReidTest/SearchFollowTest for the measurements).
 */
class PreEngageReFinderTest {
    private fun track(id: Int, h: Float = 0.5f, emb: FloatArray? = null, hits: Int = 3, embMs: Long = 0L): Track {
        val tr = Track(id, 0, Det(0, 1f, 0.4f, 0.5f - h / 2, 0.6f, 0.5f + h / 2), 0, 1000)
        tr.hits = hits; tr.embedding = emb; tr.embMs = embMs; return tr
    }
    private fun look(i: Int) = FloatArray(54) { k -> when (k) { i -> 1f; (i + 1) % 54 -> -1f; else -> 0f } }

    @Test fun selectedPersonVisibleEveryFrameNeverReFires() {
        val f = PreEngageReFinder()
        repeat(4) { assertNull(f.observe(listOf(track(1, emb = look(3))), 1)) }   // following: nothing to re-find
    }

    @Test fun lostPersonReturningUnderANewIdIsFoundOnceThenAdopted() {
        val f = PreEngageReFinder()
        assertNull(f.observe(listOf(track(1, emb = look(3))), 1))    // capture the identity
        assertNull(f.observe(emptyList(), 1))                        // lost, nobody on screen
        assertNull(f.observe(listOf(track(7, emb = look(3), embMs = 1000)), 1))   // same LOOK, new track id: match 1 of 3 (never on a single frame)
        assertNull(f.observe(listOf(track(7, emb = look(3), embMs = 1300)), 1))   // 2 of 3
        assertEquals(7, f.observe(listOf(track(7, emb = look(3), embMs = 1600)), 1))  // 3 in a row -> re-found
        assertNull(f.observe(listOf(track(7, emb = look(3))), 7))    // caller applied id 7: adopted, fires exactly once
        assertNull(f.observe(listOf(track(7, emb = look(3))), 7))
    }

    @Test fun returningDifferentPersonNeverTakesTheSelection() {
        val f = PreEngageReFinder()
        assertNull(f.observe(listOf(track(1, emb = look(3))), 1))
        assertNull(f.observe(emptyList(), 1))
        assertNull(f.observe(listOf(track(7, emb = look(4))), 1))    // sim ~ -0.03: a stranger passes by
        assertNull(f.observe(listOf(track(8, emb = look(5))), 1))    // sim ~ 0.317: still below matchMin
    }

    @Test fun tooShortOrUnstableLookAlikeIsNotACandidate() {
        val f = PreEngageReFinder()
        assertNull(f.observe(listOf(track(1, emb = look(3))), 1))
        assertNull(f.observe(emptyList(), 1))
        assertNull(f.observe(listOf(track(7, h = 0.05f, emb = look(3))), 1))   // box.h < 0.08: too small to trust
        assertNull(f.observe(listOf(track(8, hits = 1, emb = look(3))), 1))    // hits < 2: a blip, not a person
    }

    @Test fun twoIdenticalLookAlikesIsNoGuess() {
        val f = PreEngageReFinder()
        assertNull(f.observe(listOf(track(1, emb = look(3))), 1))
        assertNull(f.observe(emptyList(), 1))
        assertNull(f.observe(listOf(track(7, emb = look(3)), track(8, emb = look(3))), 1))  // best == second: keep waiting
    }

    @Test fun freshTapAdoptsNewIdentityAndTheOldPersonCannotStealItBack() {
        val f = PreEngageReFinder()
        assertNull(f.observe(listOf(track(1, emb = look(3))), 1))                                  // tap A
        assertNull(f.observe(listOf(track(1, emb = look(3)), track(2, emb = look(4))), 2))         // re-tap onto B
        assertNull(f.observe(listOf(track(1, emb = look(3))), 2))                                  // A on screen, B lost: A does not match B's look
        assertNull(f.observe(listOf(track(5, emb = look(3)), track(2, emb = look(4))), 2))         // A returns under a new id: not B, no steal
    }

    @Test fun noSelectionNeverFiresAndClearsMemory() {
        val f = PreEngageReFinder()
        assertNull(f.observe(listOf(track(1, emb = look(3))), 1))
        assertNull(f.observe(emptyList(), -1))                              // deselected
        assertNull(f.observe(listOf(track(7, emb = look(3))), -1))           // a look-alike alone must not be picked without a selection
        assertNull(f.observe(listOf(track(9, emb = look(5))), 9))            // fresh selection behaves like a fresh capture
        assertNull(f.observe(listOf(track(11, emb = look(5), embMs = 1000)), 9)); assertNull(f.observe(listOf(track(11, emb = look(5), embMs = 1300)), 9))
        assertEquals(11, f.observe(listOf(track(11, emb = look(5), embMs = 1600)), 9))  // ... and the re-find works for the new identity
    }
}
