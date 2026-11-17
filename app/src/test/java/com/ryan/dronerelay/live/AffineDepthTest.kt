package com.ryan.dronerelay.live

import org.junit.Assert.*
import org.junit.Test
import java.util.Random

class AffineDepthTest {
    private fun pairs(n: Int, a: Float, b: Float, noise: Float, outliers: Int = 0, seed: Long = 3): List<DispPair> {
        val r = Random(seed)
        val p = ArrayList<DispPair>()
        for (i in 0 until n) { val d = 0.2f + 2.5f * r.nextFloat(); val inv = (a * d + b) * (1f + noise * (r.nextFloat() - 0.5f) * 2f); p += DispPair(d, inv) }
        repeat(outliers) { p += DispPair(0.5f + r.nextFloat() * 2f, 0.01f + r.nextFloat() * 0.8f) }
        return p
    }

    @Test fun fitRecoversAffineParameters() {
        val f = AffineDepth.fit(pairs(120, 0.4f, 0.03f, 0.05f), 1000L)!!
        assertEquals(0.4f, f.a, 0.04f); assertEquals(0.03f, f.b, 0.02f); assertTrue(f.relResid < 0.1f)
    }
    @Test fun fitSurvivesTwentyPercentOutliers() {
        val f = AffineDepth.fit(pairs(100, 0.4f, 0.03f, 0.04f, outliers = 25), 1000L)!!
        assertEquals(0.4f, f.a, 0.08f)
    }
    @Test fun tooFewPairs_tooNoisy_wrongSign_areRejected() {
        assertNull(AffineDepth.fit(pairs(10, 0.4f, 0.03f, 0.02f), 0L))
        assertNull(AffineDepth.fit(pairs(100, 0.4f, 0.03f, 1.8f), 0L))                                   // noise beyond the residual gate
        assertNull(AffineDepth.fit(pairs(100, -0.4f, 1.2f, 0.01f).filter { it.invZ > 0 }, 0L))              // inverse depth falling with disparity: not a depth model
        assertNull(AffineDepth.fit(List(50) { DispPair(1f, 0.2f) }, 0L))                                  // no disparity spread
    }
    @Test fun zOfIsInverseAndInfinityBelowFloor() {
        val f = AffineFit(0.5f, 0.02f, 50, 0.05f, 0L)
        assertEquals(1f / (0.5f * 1f + 0.02f), f.zOf(1f), 1e-4f)
        assertTrue(f.zOf(-1f).isInfinite()); assertTrue(f.zOf(0f).isFinite())                              // b alone = 50 m
        assertTrue(AffineFit(0.5f, 0f, 50, 0.05f, 0L).zOf(0f).isInfinite())
    }
    @Test fun trackerSmoothsRejectsOneOffsAndExpires() {
        val t = ScaleTracker(alpha = 0.5f, maxAgeMs = 5000L)
        val base = AffineFit(0.4f, 0.03f, 80, 0.05f, 0L)
        assertEquals(0.4f, t.update(base, 0L)!!.a, 1e-6f)
        assertEquals(0.42f, t.update(base.copy(a = 0.44f, tMs = 1000L), 1000L)!!.a, 1e-4f)               // smoothed
        val afterOutlier = t.update(base.copy(a = 1.5f, tMs = 2000L), 2000L)!!.a
        assertEquals(0.42f, afterOutlier, 1e-4f); assertEquals(1, t.rejected)                              // a single 3.5x jump is not believed
        assertEquals(1.5f, t.update(base.copy(a = 1.5f, tMs = 3000L), 3000L)!!.a, 1e-4f)                  // seen twice: believed
        assertNull(t.update(null, 9000L))                                                                  // stale fit expires
    }
}
