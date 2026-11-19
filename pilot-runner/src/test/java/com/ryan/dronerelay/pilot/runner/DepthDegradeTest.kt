package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.plan3d.Box
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.exp
import kotlin.math.ln
import kotlin.math.sqrt

/**
 * DEGRADE-1: the injected measured-depth-error model must reproduce the D1 band table exactly
 * (planner2.py CurveSensor numbers, MEASUREMENTS), stay deterministic per (routeSeed, k), keep
 * the k=0 arm byte-identical, and encode dropouts as conf=0 (UNKNOWN representation), never inf.
 */
class DepthDegradeTest {

    private fun constFrame(w: Int, h: Int, d: Float, tMs: Long = 0L, pitch: Float = 0f, f: Float = w.toFloat()): DepthFrame =
        DepthFrame(tMs, w, h, f, f, w / 2f, h / 2f, FloatArray(w * h) { d }, null, pitch)

    // ---- (a) band interpolation: exact anchor values, midpoints and clamps (np.interp port) ----

    @Test fun bandInterpExactAnchorsMidpointsAndClamps() {
        assertEquals(0.15f, bandBias(0.5f), 1e-6f)
        assertEquals(0.06f, bandBias(1.5f), 1e-6f)
        assertEquals(-0.06f, bandBias(3.5f), 1e-6f)
        assertEquals(-0.10f, bandBias(6.5f), 1e-6f)
        assertEquals(0.15f, bandBias(0.1f), 0f)                 // clamp low
        assertEquals(0.15f, bandBias(0.0f), 0f)
        assertEquals(-0.10f, bandBias(99f), 0f)                 // clamp high
        assertEquals(0.105f, bandBias(1.0f), 1e-6f)             // midpoint of +0.15/+0.06
        assertEquals(0.0f, bandBias(2.5f), 1e-6f)               // midpoint of +0.06/-0.06
        assertEquals(0.14f, bandSigma(0.5f), 0f)
        assertEquals(0.10f, bandSigma(1.5f), 1e-6f)
        assertEquals(0.08f, bandSigma(3.5f), 1e-6f)
        assertEquals(0.06f, bandSigma(6.5f), 1e-6f)
        assertEquals(0.14f, bandSigma(0.01f), 0f)               // clamp low
        assertEquals(0.06f, bandSigma(10f), 0f)                 // clamp high
        assertEquals(0.09f, bandSigma(2.5f), 1e-6f)
    }

    // ---- (b) empirical: 100 constant-depth frames per band anchor, k=1 ----

    @Test fun empiricalMedianAndStdMatchBandTable() {
        // (d, bias, sigma) — the band table at its own anchors. A wrong SIGN of bias shifts the
        // pooled median by 0.12..0.30 — far outside the 0.03 tolerance below.
        val cases = listOf(Triple(0.5f, 0.15f, 0.14f), Triple(1.5f, 0.06f, 0.10f),
            Triple(3.5f, -0.06f, 0.08f), Triple(6.5f, -0.10f, 0.06f))
        for ((idx, c) in cases.withIndex()) {
            val (d, bias, sig) = c
            val inj = DepthDegrade(1f, emptyList(), 777L + idx)
            val w = 128; val h = 128
            val frameMedians = DoubleArray(100); val frameStds = DoubleArray(100)
            val logs = DoubleArray(w * h)
            for (f in 0 until 100) {
                val out = inj.apply(constFrame(w, h, d, tMs = f.toLong()))
                for (i in logs.indices) logs[i] = ln((out.meters[i] / d).toDouble())
                logs.sort()
                frameMedians[f] = logs[logs.size / 2]
                var s = 0.0; var ss = 0.0
                for (x in logs) { s += x; ss += x * x }
                val m = s / logs.size
                frameStds[f] = sqrt(ss / logs.size - m * m)   // within-frame std = per-pixel jitter sigma
            }
            frameMedians.sort()
            val medianFactor = exp(frameMedians[frameMedians.size / 2])
            val expBias = exp(bias.toDouble())
            assertTrue("d=$d: median multiplicative factor $medianFactor vs exp(bias) $expBias",
                Math.abs(medianFactor - expBias) <= 0.03)
            val meanStd = frameStds.average()
            assertTrue("d=$d: mean within-frame log-std $meanStd vs sigma $sig",
                Math.abs(meanStd - sig) <= 0.2 * sig)
        }
    }

    // ---- (c) k = 0 is an identity pass-through ----

    @Test fun kZeroIsIdentityPassThrough() {
        val inj = DepthDegrade(0f, listOf(Box(2f, 0f, -4.7f, 0.15f, 0.15f, 3f)), 5L)
        inj.setPose(GridPose(0L, 0f, 0f, -4.7f, 0f, 0f))
        val f = constFrame(40, 30, 3.25f, tMs = 7L)
        val out = inj.apply(f)
        assertTrue(out.meters.contentEquals(f.meters))
        assertEquals(f.conf, out.conf)                          // both null: nothing allocated
        assertEquals(0L, inj.droppedPixels)
        assertEquals(f.fx, out.fx, 0f)                          // same tMs/w/h/intrinsics identity
        assertEquals(f.camPitchDeg, out.camPitchDeg, 0f)
    }

    // ---- (d) blank far smooth field: dropout prob 0.15 (k=1), ~0 (k=0); conf=0 never inf ----

    @Test fun blankFarSmoothFieldDropRateMatchesProbe() {
        val w = 64; val h = 48; val s = BLANK_SMOOTH_PX
        val candPerFrame = (h - 2 * s).toDouble() * (w - 2 * s)
        val inj = DepthDegrade(1f, emptyList(), 99L)
        var last: DepthFrame? = null
        repeat(100) { last = inj.apply(constFrame(w, h, 8.0f, tMs = it.toLong())) }
        val rate = inj.droppedPixels.toDouble() / (100.0 * candPerFrame)   // only interior pixels are candidates
        assertTrue("blank dropout rate $rate vs 0.15", Math.abs(rate - 0.15) <= 0.03)
        val conf = last!!.conf
        assertNotNull(conf)                                     // dropouts materialise as conf zeros...
        assertTrue(conf!!.any { it == 0f })
        assertTrue(last!!.meters.all { it.isFinite() && it > 0f })   // ...and NEVER as inf/0/negative
        // smooth near field (d < 5 m) never drops
        val inj2 = DepthDegrade(1f, emptyList(), 99L)
        repeat(20) { inj2.apply(constFrame(w, h, 3.0f, tMs = it.toLong())) }
        assertEquals(0L, inj2.droppedPixels)
        // k = 0 => zero dropouts
        val inj0 = DepthDegrade(0f, emptyList(), 99L)
        repeat(20) { inj0.apply(constFrame(w, h, 8.0f, tMs = it.toLong())) }
        assertEquals(0L, inj0.droppedPixels)
    }

    // ---- (e) thin-box ray classification (slab test from the camera origin) ----

    @Test fun thinRayClassificationPoleVsWall() {
        val pole = Box(2f, 0f, -4.7f, 0.15f, 0.15f, 3f)          // both horizontal dims < 0.25 => thin
        val wall = Box(4f, 1.5f, -4.7f, 2f, 2f, 2f)              // 2 m wall: NOT thin
        assertTrue(isThinBox(pole))
        assertFalse(isThinBox(wall))
        assertFalse(isThinBox(Box(2f, 0f, -4.7f, 0.2f, 0.3f, 3f)))   // BOTH dims must be thin
        val inj = DepthDegrade(1f, listOf(pole, wall), 42L)
        assertEquals(1, inj.thinBoxes.size)
        val w = 64; val h = 36
        val f = constFrame(w, h, 6f, f = 100f)                   // fx = fy = 100, cx = 32, cy = 18
        assertNull(inj.thinMask(f))                              // no pose yet -> no classification
        inj.setPose(GridPose(0L, 0f, 0f, -4.7f, 0f, 0f))         // camera at origin facing north, level
        val mask = inj.thinMask(f)!!
        assertTrue("pole dead ahead: center pixel must be thin", mask[18 * w + 31] && mask[18 * w + 32])
        assertFalse("2 m wall pixel must not be thin", mask[18 * w + 62])
        assertFalse("corner pixel (no thin box on ray) must not be thin", mask[18 * w])
    }

    // ---- (f) determinism: same (seed, k) -> byte-identical streams, AR state advances identically ----

    @Test fun sameSeedProducesIdenticalDegradedFrames() {
        val boxes = listOf(Box(2f, 0f, -4.7f, 0.15f, 0.15f, 3f))
        val seed = deriveDegradeSeed(5001, 1f)
        val a = DepthDegrade(1f, boxes, seed)
        val b = DepthDegrade(1f, boxes, seed)
        val pose = GridPose(0L, 0f, 0f, -4.7f, 0f, 0f)
        a.setPose(pose); b.setPose(pose)
        val f1 = constFrame(48, 36, 2.0f, tMs = 1L, pitch = -15f)
        val f2 = constFrame(48, 36, 7.5f, tMs = 2L, pitch = -15f)   // far field: exercises dropout draws too
        val a1 = a.apply(f1); val b1 = b.apply(f1)                  // frame 1 advances AR(1) in both
        val a2 = a.apply(f2); val b2 = b.apply(f2)
        assertTrue(a1.meters.contentEquals(b1.meters))
        assertTrue("second frame identical after AR state advanced", a2.meters.contentEquals(b2.meters))
        if (a2.conf == null) assertNull(b2.conf) else assertTrue(a2.conf!!.contentEquals(b2.conf!!))
        assertEquals(a.droppedPixels, b.droppedPixels)
        // different (seed, k) -> different stream (the seed is not ignored)
        val c = DepthDegrade(1f, boxes, deriveDegradeSeed(5002, 1f))
        c.setPose(pose)
        c.apply(f1)
        assertFalse(c.apply(f2).meters.contentEquals(a2.meters))
    }

    // ---- invalid pixels pass through untouched and consume no draws ----

    @Test fun invalidPixelsPassThrough() {
        val inj = DepthDegrade(1f, emptyList(), 3L)
        val w = 16; val h = 8
        val meters = FloatArray(w * h) { 6.0f }
        meters[0] = Float.NaN; meters[5] = -1f; meters[20] = Float.POSITIVE_INFINITY
        val out = inj.apply(DepthFrame(0L, w, h, w.toFloat(), w.toFloat(), w / 2f, h / 2f, meters))
        assertTrue(out.meters[0].isNaN())
        assertEquals(-1f, out.meters[5], 0f)
        assertTrue(out.meters[20].isInfinite())
        assertTrue(out.meters[9].isFinite() && out.meters[9] != 6.0f)   // valid pixels degraded
        assertEquals(out.tMs, 0L); assertEquals(w, out.width); assertEquals(h, out.height)
    }
}
