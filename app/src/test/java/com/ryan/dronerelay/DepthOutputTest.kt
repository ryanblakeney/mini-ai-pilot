package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** 0.16.1 D2-7 prep: metric (metres) model output -> disparity-like (1/z) so the existing consumers work unchanged. */
class DepthOutputTest {
    @Test fun metresBecomeInverseMetres() {
        val a = floatArrayOf(2f, 4f, 20f); DepthOutput.metresToDisparity(a)
        assertEquals(0.5f, a[0], 1e-6f); assertEquals(0.25f, a[1], 1e-6f); assertEquals(0.05f, a[2], 1e-6f)
    }
    @Test fun nearerIsLarger() { val a = floatArrayOf(1f, 10f); DepthOutput.metresToDisparity(a); assertTrue(a[0] > a[1]) }
    @Test fun badValuesAreClampedNotInfinite() {
        val a = floatArrayOf(0f, -3f, Float.NaN, Float.POSITIVE_INFINITY); DepthOutput.metresToDisparity(a)
        a.forEach { assertEquals(1f / DepthOutput.MIN_Z, it, 1e-4f) }
    }
}
