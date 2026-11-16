package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Long-gap re-acquisition: after longGapMs (700 ms) IoU may not re-associate at all; only an AppearanceGate that
 * vouches for the detection continues the SAME track id. The oracle gate below is keyed on FAKE embeddings: it
 * says "same person" only for the vector the real target carries — a distractor wearing the target's last box
 * must get a fresh id, and the target keeps its id when it returns.
 */
class TrackerReidGateTest {
    private val targetEmb = floatArrayOf(1f, 0f, 0f, 0f)
    private val otherEmb = floatArrayOf(0f, 1f, 0f, 0f)

    /** Oracle: a det is the target iff the test encodes it with score 0.6f (target dets) vs 0.9f (distractors). */
    private fun oracleGate() = object : AppearanceGate {
        var calls = 0
        override fun sameAsLost(trackEmb: FloatArray?, det: Det): Boolean {
            calls++
            val emb = if (det.score <= 0.6f + 1e-6f) targetEmb else otherEmb
            return trackEmb != null && trackEmb.contentEquals(emb)
        }
    }

    private fun detAt(cx: Float, score: Float) = Det(0, score, cx - 0.05f, 0.4f, cx + 0.05f, 0.7f)

    private fun establish(tracker: Tracker): Int {
        val id = tracker.update(listOf(detAt(0.5f, 0.6f)), 0)[0].id
        tracker.byId(id)!!.embedding = targetEmb
        tracker.update(listOf(detAt(0.5f, 0.6f)), 40); tracker.update(listOf(detAt(0.5f, 0.6f)), 80)
        return id
    }

    @Test fun distractorNeverStealsIdAndTargetKeepsItsId() {
        val t = Tracker()
        val id = establish(t)
        // dets stop for 5 s (occlusion, >> longGapMs); a distractor appears AT the person's last box for a while
        for (s in 1..50) t.update(emptyList(), s * 100L)
        val gate = oracleGate()
        var distractId = -1
        for (s in 51..70) {
            val r = t.update(listOf(detAt(0.5f, 0.9f)), s * 100L, CamMotion.NONE, gate)
            distractId = r[0].id
        }
        assertNotEquals("distractor at the target's box must NOT get the target's id", id, distractId)
        // the real target returns at its old spot: the gate vouches -> SAME id continues
        val back = t.update(listOf(detAt(0.5f, 0.6f)), 8000L, CamMotion.NONE, gate)
        val resumed = back.firstOrNull { it.id == id }
        assertTrue("target's id must resume after the 5 s gap", resumed != null && resumed.lastSeenMs == 8000L)
        assertEquals("track must still be alive in the 25 s buffer", 2, t.tracks.size)
    }

    @Test fun iouAloneMustNotReacquirePastLongGap() {
        val t = Tracker()
        val id = establish(t)
        for (s in 1..50) t.update(emptyList(), s * 100L)
        // same scenario, gate = null: the returning det gets a FRESH id, the old id stays lost
        val back = t.update(listOf(detAt(0.5f, 0.6f)), 8000L)
        assertNotEquals(id, back[0].id)
        assertEquals(2, t.tracks.size)
        val lost = t.byId(id)!!
        assertEquals(8000L - 80L, lost.lostMs)
    }

    @Test fun shortGapStillReacquiresByIou() {
        val t = Tracker()
        val id = establish(t)
        t.update(emptyList(), 300)
        val back = t.update(listOf(detAt(0.5f, 0.6f)), 650)      // lost 570 ms < longGapMs 700: IoU bridges
        assertEquals(id, back[0].id)
    }
}
