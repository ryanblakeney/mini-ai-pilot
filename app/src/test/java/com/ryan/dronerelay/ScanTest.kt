package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test
import java.util.Locale
import kotlin.math.abs

class ScanRosterTest {
    private fun person(cx: Float, emb: FloatArray? = null, range: Float = Float.NaN, id: Int = 1): Track =
        Track(id, 0, Det(0, 0.9f, cx - 0.05f, 0.4f, cx + 0.05f, 0.7f), 0, 0).apply { embedding = emb; rangeM = range }
    // simple 54-float stand-ins: same vector -> centred cos = 1 (merge); axis pair -> 0.42 < matchMin (distinct). Verified numerically.
    private val embA = FloatArray(54).apply { this[0] = 1f }
    private val embB = FloatArray(54).apply { this[1] = 1f }

    @Test fun sameTrackAcrossTicksIsOneEntry() {
        val r = ScanRoster()
        val p = person(0.5f)
        assertEquals(1, r.update(listOf(p), 0f, 0L).size)
        val es = r.update(listOf(p), 0f, 100L)
        assertEquals(1, es.size); assertEquals(2, es[0].hits)
    }

    @Test fun sweepKeepsPeopleNinetyDegreesApartDistinct() {
        val r = ScanRoster()
        r.update(listOf(person(0.5f)), 0f, 0L)                         // dead ahead at heading 0 -> bearing 0
        val es = r.update(listOf(person(0.5f, id = 2)), 90f, 100L)      // same image spot after a 90 deg yaw -> bearing 90
        assertEquals(2, es.size)
        assertTrue(abs(es[0].bearingDeg - 90f) < 1f)                    // sorted most-recent first
    }

    @Test fun reappearTwentyDegreesAwayWithMatchingEmbeddingMerges() {
        val r = ScanRoster()
        r.update(listOf(person(0.5f, embA)), 0f, 0L)                    // bearing 0
        val cx20 = 0.5f + (Math.tan(Math.toRadians(20.0)) / (2.0 * Math.tan(Math.toRadians(35.5)))).toFloat()  // ~20 deg off-axis
        val es = r.update(listOf(person(cx20, embA, id = 2)), 0f, 100L)
        assertEquals(1, es.size); assertEquals(2, es[0].hits)
    }

    @Test fun sameBearingWithDifferentEmbeddingStaysDistinct() {
        val r = ScanRoster()
        r.update(listOf(person(0.5f, embA)), 0f, 0L)
        val es = r.update(listOf(person(0.53f, embB, id = 2)), 0f, 100L)  // 2 deg away but a different person by fingerprint
        assertEquals(2, es.size)
    }

    @Test fun noEmbeddingMergeNeedsAngleAndRangeAgreement() {
        val r = ScanRoster()
        r.update(listOf(person(0.5f, range = 10f)), 0f, 0L)
        assertEquals(1, r.update(listOf(person(0.54f, range = 11f, id = 2)), 0f, 100L).size)   // ~5 deg, ranges within 40% -> merge
        val r2 = ScanRoster()
        r2.update(listOf(person(0.5f, range = 10f)), 0f, 0L)
        assertEquals(2, r2.update(listOf(person(0.51f, range = 30f, id = 2)), 0f, 100L).size)  // angle fine, range off -> distinct
    }

    @Test fun mergeSmoothsBearingAndRangeByEma() {
        val r = ScanRoster()
        r.update(listOf(person(0.5f, embA, range = 10f)), 0f, 0L)
        val cx20 = 0.5f + (Math.tan(Math.toRadians(20.0)) / (2.0 * Math.tan(Math.toRadians(35.5)))).toFloat()
        val es = r.update(listOf(person(cx20, embA, range = 20f, id = 2)), 0f, 100L)
        assertEquals(1, es.size)
        assertEquals(6f, es[0].bearingDeg, 0.2f)      // 0.7*0 + 0.3*20
        assertEquals(13f, es[0].rangeM, 0.01f)        // 0.7*10 + 0.3*20
        val again = r.update(listOf(person(cx20, embA, range = 20f, id = 2)), 0f, 200L)
        assertTrue(again[0].bearingDeg > 6f && again[0].bearingDeg < 20f)   // converges toward the new bearing
    }

    @Test fun entriesExpire() {
        val r = ScanRoster()
        r.update(listOf(person(0.5f)), 0f, 0L)
        assertEquals(1, r.update(emptyList(), 0f, 19000L).size)
        assertTrue(r.update(emptyList(), 0f, 20001L).isEmpty())
    }

    @Test fun bearingOfCentredMatchesHeadingAndWraps() {
        val r = ScanRoster()
        assertEquals(47f, r.bearingOf(Det(0, 1f, 0.4f, 0.4f, 0.6f, 0.7f), 47f), 1e-4f)          // cx = 0.5 -> exactly the heading
        assertEquals(35.5f, r.bearingOf(Det(0, 1f, 0.9f, 0.4f, 1.1f, 0.7f), 0f), 0.15f)         // right edge ~ +35.5 deg (hFOV 71)
        assertEquals(30.5f, r.bearingOf(Det(0, 1f, 0.9f, 0.4f, 1.1f, 0.7f), 355f), 0.15f)       // 390.5 wraps to 30.5
        assertEquals(9f, norm360(369f), 1e-5f); assertEquals(350f, norm360(-10f), 1e-5f)
        assertEquals(20f, bearingGap(350f, 10f), 1e-4f)
    }

    @Test fun resetClearsAndRestartsKeys() {
        val r = ScanRoster()
        r.update(listOf(person(0.5f)), 0f, 0L)
        r.reset()
        assertTrue(r.update(emptyList(), 0f, 100L).isEmpty())
        val es = r.update(listOf(person(0.5f)), 0f, 200L)
        assertEquals(1, es.size); assertEquals(1, es[0].key); assertEquals(1, es[0].hits)
    }

    @Test fun summaryFormatsTopEntries() {
        val r = ScanRoster()
        r.update(listOf(person(0.5f, range = 8.2f)), 34f, 0L)          // bearing 034, known range
        val es = r.update(listOf(person(0.5f, id = 2)), 121f, 50L)     // most recent first, range unknown -> '?'
        assertEquals("121° ?ft  034° 27 ft", ScanRoster.summary(es))
    }

    @Test fun summaryIsLocaleIndependent() {
        val r = ScanRoster()
        r.update(listOf(person(0.5f, range = 8.2f)), 34f, 0L)          // bearing 034, known range 8.2 m
        val es = r.update(listOf(person(0.5f, id = 2)), 121f, 50L)
        val old = Locale.getDefault()
        Locale.setDefault(Locale.GERMANY)                               // German locale would print "8,2m" without Locale.US
        try {
            val s = ScanRoster.summary(es)
            assertTrue("expected '27 ft' in \"$s\"", s.contains("27 ft"))
            assertFalse("decimal comma leaked: \"$s\"", s.contains("8,2m"))
        } finally { Locale.setDefault(old) }
    }

    @Test fun updateReturnsSnapshots() {
        val r = ScanRoster()
        val es1 = r.update(listOf(person(0.5f, range = 10f)), 0f, 0L)
        val es2 = r.update(listOf(person(0.5f, range = 11f, id = 2)), 0f, 100L)  // merges: same bearing, ranges within 40 %
        assertNotSame(es1, es2)
        assertNotSame(es1[0], es2[0])                                   // per-entry copies, not the live internal object
        assertEquals(10f, es1[0].rangeM, 1e-6f)                        // snapshot NOT mutated by the later EMA merge
        assertEquals(10.3f, es2[0].rangeM, 0.01f)                      // merged value 0.7*10 + 0.3*11
    }
}

class ScanBehaviorTest {
    private val o = Observation(null, 1000L, null, null, 0f, 0f, 0f)
    @Test fun yawOnlyNeverTranslation() {
        val c = ScanBehavior.step(o)
        assertEquals(0f, c.fwd, 1e-6f); assertEquals(0f, c.right, 1e-6f); assertEquals(0f, c.down, 1e-6f)
        assertEquals(15f, c.yawRate, 1e-6f)
    }
    @Test fun neverFinishesOnItsOwn() {
        for (i in 0 until 100) ScanBehavior.step(o)
        assertFalse(ScanBehavior.finished)
    }
}
