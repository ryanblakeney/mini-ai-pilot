package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * ENV-2-R2 CALL-SITE GATE: DepthCloudMapper applies the mask ONLY with a fresh tracker estimate
 * (tss <= 0.5 s) and only when the enable flag (Pilot.subjectMaskEnabled) allows it — the sim call-site
 * rule. Driven through the REAL onDepthFlat (relative disparity in, remapMetric -> mask -> backproject
 * -> OccMap), on the ghost fixture with the person frozen at 2.5 m true (12 frames so the whole-frame
 * 6 m background stays inside OccMap's 4000-point capacity).
 */
class SubjectMaskStalenessGateTest {

    /** metric -> relative disparity inverse of remapMetric (lo=0, hi=1): metric = 6 - rel * 5.7. */
    private fun toRel(metric: FloatArray): FloatArray {
        val f = DepthCloudMath.FAR_M; val n = DepthCloudMath.NEAR_M
        return FloatArray(metric.size) { i -> (f - metric[i]) / (f - n) }
    }

    private fun drive(tssS: Double, maskEnabled: Boolean): DepthCloudMapper {
        val occ = OccMap()
        val grid = SubjectMaskScenes.depthGrid(2.5)
        val rel = toRel(grid)
        val mapper = DepthCloudMapper(occ,
            tReference = { Triple(SubjectMaskScenes.GIMBAL_DEG, 0.0, SubjectMaskScenes.ALT) },
            posReference = { Pair(0f, 0f) },
            enabled = { true },
            subjectRef = { SubjectEst(0.0, 1.5, tssS) },          // estimate of the 2.5 m person pulled to 1.5 m
            maskEnabled = { maskEnabled })
        for (frame in 0 until 12) mapper.onDepthFlat(rel, SubjectMaskScenes.W, SubjectMaskScenes.H, 0f, 1f, 1000L + frame * 250L)
        return mapper
    }

    @Test
    fun staleEstimateDoesNotMaskGhostSurvives() {
        val mapper = drive(tssS = 0.6, maskEnabled = true)
        assertEquals("stale estimate must apply no mask", 0, mapper.lastMaskedPx)
        // the ghost is still there: forward ray_clear pinned by the 1.5 m drifted points (<= 1.6 m)
        assertTrue("ghost must survive the stale gate: ${mapper.occ.rayClear(0f, 0f, 0.0)}",
            mapper.occ.rayClear(0f, 0f, 0.0) <= 1.6)
    }

    @Test
    fun freshEstimateMasksGhostCleared() {
        val mapper = drive(tssS = 0.1, maskEnabled = true)
        assertTrue("fresh estimate must mask person pixels: ${mapper.lastMaskedPx}", mapper.lastMaskedPx > 0)
        assertTrue("ghost must be gone: ${mapper.occ.rayClear(0f, 0f, 0.0)}",
            mapper.occ.rayClear(0f, 0f, 0.0) >= 4.0)
    }

    @Test
    fun disabledFlagNeverMasks() {
        val mapper = drive(tssS = 0.1, maskEnabled = false)      // Pilot.subjectMaskEnabled = false
        assertEquals(0, mapper.lastMaskedPx)
        assertTrue(mapper.occ.rayClear(0f, 0f, 0.0) <= 1.6)
    }
}
