package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.abs
import kotlin.math.tan
import kotlin.math.PI

/**
 * CameraMotion estimator tests on synthetic frames: known global pans recovered from a pseudo-random textured
 * canvas, low-texture fallback to the telemetry prior, and the perf bound (measured and printed on sable).
 */
class CamMotionTest {
    /** Pseudo-random noise + solid shapes with borders, so every grid point has real local contrast. */
    private fun canvas(w: Int, h: Int, seed: Long): IntArray {
        val rnd = Random(seed)
        val px = IntArray(w * h)
        for (i in px.indices) {
            val v = 96 + rnd.nextInt(64)                       // mottled grey base
            px[i] = (0xFF shl 24) or (v shl 16) or (v shl 8) or v
        }
        for (r in 0 until 40) {
            val x0 = rnd.nextInt(w - 30); val y0 = rnd.nextInt(h - 30)
            val rw = 12 + rnd.nextInt(20); val rh = 12 + rnd.nextInt(20)
            val col = rnd.nextInt(0xFFFFFF)
            for (y in y0 until (y0 + rh).coerceAtMost(h)) for (x in x0 until (x0 + rw).coerceAtMost(w)) {
                val edge = x == x0 || y == y0 || x == (x0 + rw - 1) || y == (y0 + rh - 1)
                val c = if (edge) col / 3 else col              // darker border: hard local gradient
                px[y * w + x] = (0xFF shl 24) or (((c shr 16) and 0xFF) shl 16) or (((c shr 8) and 0xFF) shl 8) or (c and 0xFF)
            }
        }
        return px
    }

    /** Extract a w x h window at (ox, oy) from the canvas as a frame (content shift between windows = known ground truth). */
    private fun window(big: IntArray, bw: Int, w: Int, h: Int, ox: Int, oy: Int, tMs: Long): RgbFrame {
        val px = IntArray(w * h)
        for (y in 0 until h) for (x in 0 until w) px[y * w + x] = big[(y + oy) * bw + (x + ox)]
        return RgbFrame(w, h, px, tMs)
    }

    private val W = 480; private val H = 270

    @Test fun recoversKnownPanAndInliers() {
        val cw = W + 80; val ch = H + 40
        val big = canvas(cw, ch, 7L)
        // content moves RIGHT by 24 px (window origin moves LEFT): expected dx = +24/480 = +0.05, dy = 0
        val prev = window(big, cw, W, H, 60, 20, 1000L)
        val cur = window(big, cw, W, H, 36, 20, 1033L)
        val cam = CameraMotion.estimate(prev, cur)
        assertEquals(CamMotion.Source.Flow, cam.source)
        assertEquals(0.05, cam.dx, 0.005)
        assertEquals(0.0, cam.dy, 0.005)
        assertTrue("inliers ${cam.inliers} > 20", cam.inliers > 20)
        assertTrue("scale ~1: ${cam.scale}", abs(cam.scale - 1.0) < 0.02)
        assertTrue("rot ~0: ${cam.sinRot}", abs(cam.sinRot) < 0.02)
    }

    @Test fun verticalPanRecovered() {
        val cw = W + 40; val ch = H + 60
        val big = canvas(cw, ch, 11L)
        // content moves DOWN by 15 px: window origin moves UP: expected dy = +15/270
        val prev = window(big, cw, W, H, 20, 45, 0L)
        val cur = window(big, cw, W, H, 20, 30, 33L)
        val cam = CameraMotion.estimate(prev, cur)
        assertEquals(CamMotion.Source.Flow, cam.source)
        assertEquals(15.0 / 270.0, cam.dy, 0.005)
        assertEquals(0.0, cam.dx, 0.005)
    }

    @Test fun lowTextureFallsBackToTelemetry() {
        val flat = IntArray(W * H) { 0xFF808080.toInt() }
        val prev = RgbFrame(W, H, flat.copyOf(), 1000L)
        val cur = RgbFrame(W, H, flat.copyOf(), 1100L)
        val cam = CameraMotion.estimate(prev, cur, yawRateDegS = 20.0, gimbalPitchRateDegS = 0.0)
        assertEquals(CamMotion.Source.Telemetry, cam.source)
        // right pan (+20 deg/s): content slides LEFT; magnitude = 2 deg / (2*tan(36 deg))
        val expect = -Math.toRadians(2.0) / (2 * tan(72.0 * PI / 180.0 / 2))
        assertEquals(expect, cam.dx, 1e-6)
        assertEquals(0.0, cam.dy, 1e-9)
    }

    @Test fun fromRatesMatchesPinholeModel() {
        val m = CamMotion.fromRates(yawRateDegS = 10.0, gimbalPitchRateDegS = -5.0, dtMs = 200)
        val twoTanH = 2 * tan(72.0 * PI / 180.0 / 2); val twoTanV = 2 * tan(44.0 * PI / 180.0 / 2)
        assertEquals(-Math.toRadians(2.0) / twoTanH, m.dx, 1e-9)
        assertEquals(Math.toRadians(-1.0) / twoTanV, m.dy, 1e-9)
        assertEquals(CamMotion.Source.Telemetry, m.source)
        assertEquals(CamMotion.NONE, CamMotion.fromRates(10.0, 0.0, 0L))
    }

    @Test fun perfUnder150msOn480x270() {
        val cw = W + 80; val ch = H + 40
        val big = canvas(cw, ch, 5L)
        var total = 0L; var n = 0; var src = CamMotion.Source.None
        for (i in 0 until 10) {
            val prev = window(big, cw, W, H, 60 + (i % 3), 20, 1000L + i * 33)
            val cur = window(big, cw, W, H, 58 + (i % 3), 20, 1033L + i * 33)
            val t0 = System.nanoTime()
            val cam = CameraMotion.estimate(prev, cur)
            total += System.nanoTime() - t0; n++; src = cam.source
        }
        val ms = total / n / 1_000_000.0
        println("CamMotionTest perf: %.2f ms per estimate on %dx%d (source=%s, %d CPU threads)".format(
            ms, W, H, src, Runtime.getRuntime().availableProcessors()))
        assertTrue("mean ${ms}ms must stay under the 150 ms bound", ms < 150.0)
    }
}
