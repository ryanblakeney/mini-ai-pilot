package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/**
 * [TargetIdentity] with 512-d (deep) embeddings: unit vectors built so the cosine between two "people" is exact.
 * person(i) = basis vector i; blend(i, j, c) has cosine c to person(i) (and sqrt(1-c^2) to person(j)).
 * Thresholds under test: ReID.deepMatchMin 0.72, margin 0.05, bystander margin 0.03, 3 distinct embeddings in a row.
 */
class TargetIdentityTest {
    private fun person(i: Int) = FloatArray(ReID.DEEP_DIM).also { it[i] = 1f }
    private fun blend(i: Int, j: Int, c: Float) = FloatArray(ReID.DEEP_DIM).also { it[i] = c; it[j] = kotlin.math.sqrt(1f - c * c) }
    private fun track(id: Int, emb: FloatArray?, embMs: Long, x: Float = 0.5f, h: Float = 0.5f, hits: Int = 5): Track {
        val tr = Track(id, 0, Det(0, 1f, x - 0.08f, 0.5f - h / 2, x + 0.08f, 0.5f + h / 2), 0, 1000)
        tr.hits = hits; tr.embedding = emb; tr.embMs = embMs; return tr
    }
    private fun learned(): TargetIdentity {
        val id = TargetIdentity()
        id.observeTarget(track(1, person(0), 100), emptyList(), 100)            // anchor look
        id.observeTarget(track(1, blend(0, 1, 0.9f), 600), emptyList(), 600)    // a second, slightly different look of the same person
        return id
    }

    @Test fun similarityOfDeepEmbeddingsIsPlainCosine() {
        assertEquals(1f, ReID.similarity(person(3), person(3)), 1e-6f)
        assertEquals(0f, ReID.similarity(person(3), person(4)), 1e-6f)
        assertEquals(0.8f, ReID.similarity(person(3), blend(3, 9, 0.8f)), 1e-5f)
        assertEquals(-1f, ReID.similarity(person(3), FloatArray(54)), 0f)        // never compare a deep look with a colour one
    }

    @Test fun oneGoodFrameIsNeverEnoughThreeInARowIs() {
        val id = learned()
        assertNull(id.pick(listOf(track(7, blend(0, 5, 0.85f), 1000))))
        assertNull(id.pick(listOf(track(7, blend(0, 5, 0.85f), 1000))))          // same embedding seen again (pilot ticks faster): still 1 of 3
        assertNull(id.pick(listOf(track(7, blend(0, 5, 0.84f), 1300))))          // 2 of 3
        assertEquals(7, id.pick(listOf(track(7, blend(0, 5, 0.86f), 1600)))?.id) // 3 distinct embeddings in a row
        assertTrue(id.lastReport.contains("SAME PERSON"))
    }

    @Test fun strangerBelowTheMatchLineNeverLocksHoweverLongHeStays() {
        val id = learned()
        repeat(30) { k -> assertNull(id.pick(listOf(track(7, blend(0, 5, 0.65f), 1000L + 300 * k)))) }   // 0.65 < 0.72
        assertTrue(id.lastReport.contains("below match"))
    }

    @Test fun aDipBelowTheLineRestartsTheCount() {
        val id = learned()
        assertNull(id.pick(listOf(track(7, blend(0, 5, 0.85f), 1000))))
        assertNull(id.pick(listOf(track(7, blend(0, 5, 0.85f), 1300))))
        assertNull(id.pick(listOf(track(7, blend(0, 5, 0.50f), 1600))))          // looked wrong for one frame: start over
        assertNull(id.pick(listOf(track(7, blend(0, 5, 0.85f), 1900))))
        assertNull(id.pick(listOf(track(7, blend(0, 5, 0.85f), 2200))))
        assertEquals(7, id.pick(listOf(track(7, blend(0, 5, 0.85f), 2500)))?.id)
    }

    @Test fun twoPeopleWhoBothLookRightIsNoGuess() {
        val id = learned()
        repeat(6) { k ->
            val a = track(7, blend(0, 5, 0.85f), 1000L + 300 * k, x = 0.3f); val b = track(8, blend(0, 6, 0.83f), 1000L + 300 * k, x = 0.7f)
            assertNull(id.pick(listOf(a, b)))                                     // 0.85 vs 0.83: inside the 0.05 margin
        }
        assertTrue(id.lastReport.contains("too close to another person"))
    }

    @Test fun aBystanderSeenNextToTheTargetCannotBecomeTheTarget() {
        val id = TargetIdentity()
        val bystander = blend(0, 7, 0.55f)                                        // resembles the target a bit, was standing next to them
        id.observeTarget(track(1, person(0), 100, x = 0.3f), listOf(track(2, bystander, 100, x = 0.7f)), 100)
        id.observeTarget(track(1, person(0), 600, x = 0.3f), listOf(track(2, bystander, 600, x = 0.7f)), 600)
        assertEquals(1, id.negativeCount)
        // later a person appears who scores 0.74 on the target gallery but is the bystander's twin (0.99 to the bystander look)
        val twin = FloatArray(ReID.DEEP_DIM).also { val s = 0.74f; it[0] = s; it[7] = kotlin.math.sqrt(1f - s * s) }
        assertTrue(ReID.similarity(twin, bystander) > 0.74f)
        repeat(6) { k -> assertNull(id.pick(listOf(track(9, twin, 2000L + 300 * k)))) }
        assertTrue(id.lastReport.contains("known bystander"))
    }

    @Test fun aLookAlikeNextToTheTargetIsNotLearnedAsABystander() {
        val id = TargetIdentity()
        id.observeTarget(track(1, person(0), 100, x = 0.3f), listOf(track(2, blend(0, 7, 0.9f), 100, x = 0.7f)), 100)   // could be the target itself (tracker split)
        id.observeTarget(track(1, person(0), 600, x = 0.3f), listOf(track(2, blend(0, 7, 0.9f), 600, x = 0.7f)), 600)
        assertEquals(0, id.negativeCount)
    }

    @Test fun aSwappedTrackCannotPoisonTheGallery() {
        val id = learned(); val n = id.gallerySize
        val s = id.observeTarget(track(1, person(40), 5000), emptyList(), 5000)   // the tracker slid onto someone else
        assertEquals(0f, s!!, 1e-6f)
        assertEquals(n, id.gallerySize)                                           // not added
        assertNull(id.pick(listOf(track(1, person(40), 5300))))                   // and that person never re-locks
    }

    @Test fun tooSmallOrBlipCandidatesAreIgnored() {
        val id = learned()
        repeat(4) { k -> assertNull(id.pick(listOf(track(7, person(0), 1000L + 300 * k, h = 0.05f)))) }
        repeat(4) { k -> assertNull(id.pick(listOf(track(8, person(0), 1000L + 300 * k, hits = 1)))) }
    }

    @Test fun followDoesNotTrustTheOldTrackIdComingBackWithADifferentPerson() {
        val b = FollowBehavior({ 5f }, holdMs = 100)
        fun obs(t: Track?, now: Long, all: List<Track> = emptyList()) = Observation(null, now, t, null, 0f, 0f, 0f, all)
        fun tk(id: Int, e: FloatArray, seen: Long, embMs: Long) = Track(id, 0, Det(0, 1f, 0.42f, 0.25f, 0.58f, 0.75f), 0, seen).also { it.hits = 9; it.embedding = e; it.embMs = embMs }
        b.step(obs(tk(1, person(0), 1000, 1000), 1000))                           // following person 0 on track 1
        b.step(obs(tk(1, person(0), 1000, 1000), 3000))                           // not seen for 2 s -> lost, searching
        assertNotEquals(FollowBehavior.Phase.CHASING, b.phase)
        // the tracker re-uses id 1 for a DIFFERENT person who walked into the same spot
        for (k in 0 until 10) { val t = tk(1, person(40), 3100L + 300 * k, 3100L + 300 * k); b.step(obs(t, 3100L + 300 * k, listOf(t))); assertNull(b.consumeReLock()) }
        assertNotEquals(FollowBehavior.Phase.CHASING, b.phase)                    // still searching: never resumed on the stranger
        // the real person returns on a new id and is confirmed after three embeddings
        var got: Int? = null
        for (k in 0 until 3) { val t = tk(5, blend(0, 3, 0.9f), 7000L + 300 * k, 7000L + 300 * k); b.step(obs(null, 7000L + 300 * k, listOf(t))); got = b.consumeReLock() ?: got }
        assertEquals(5, got)
        assertEquals(FollowBehavior.Phase.CHASING, b.phase)
    }

    @Test fun cropPreprocessingMatchesTheTrainingRecipe() {
        val w = 64; val h = 48
        val f = RgbFrame(w, h, IntArray(w * h) { (0xFF shl 24) or (200 shl 16) or (100 shl 8) or 50 }, 0)
        val x = ReIdPre.cropChw(f, Det(0, 1f, 0.2f, 0.1f, 0.6f, 0.9f))!!
        assertEquals(3 * ReIdPre.W * ReIdPre.H, x.size)
        val plane = ReIdPre.W * ReIdPre.H
        assertEquals((200 / 255f - 0.485f) / 0.229f, x[plane / 2], 1e-4f)                // R plane first
        assertEquals((100 / 255f - 0.456f) / 0.224f, x[plane + plane / 2], 1e-4f)
        assertEquals((50 / 255f - 0.406f) / 0.225f, x[2 * plane + plane / 2], 1e-4f)
        assertNull(ReIdPre.cropChw(f, Det(0, 1f, 0.5f, 0.5f, 0.52f, 0.6f)))              // too small to fingerprint
    }
}
