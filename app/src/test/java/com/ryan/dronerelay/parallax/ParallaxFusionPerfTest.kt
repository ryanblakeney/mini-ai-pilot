package com.ryan.dronerelay.parallax

import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.floor
import kotlin.math.sin
import kotlin.math.cos
import kotlin.random.Random

/**
 * PARALLAX-2 step 6 budget check (house style: Map1Step8PerfTest). JVM proxy for the
 * 20 ms Fold-7 grid budget: a realistic ~40-point parallax cloud spanning the 1-8 m
 * estimator bands is fused into a real RollingGrid (default GridConfig) over 240
 * sequential updates; tMs advances one frame-interval per update so decay is exercised.
 *
 * Both paths are timed on every update: ingestRays alone, and the full fuse path
 * (scale pairs -> robustScale -> correctedFrame -> ingestRays). The bar is asserted on
 * the MEAN per-update time of the full fuse path, the worst case of the two (it contains
 * ingestRays plus the per-frame rescale allocation). Warm-up replay before timing so a
 * slow CI box cannot trip the bar on JIT noise.
 */
class ParallaxFusionPerfTest {

    @Test fun fuseMeanPerUpdateStaysUnderTheFold7JvmProxyBar() {
        val cfg = GridConfig()
        val fusion = ParallaxFusion()
        val cloud = parallaxCloud()
        val frame = frameFor(cloud)

        fun step(g: RollingGrid, i: Int): Pair<Long, Long> { // (ingestRays ns, fuse ns)
            val pose = poseAt(i)
            val t0 = System.nanoTime()
            fusion.ingestRays(g, pose, frame, cloud)
            val t1 = System.nanoTime()
            fusion.fuse(g, pose, frame, cloud)
            return (t1 - t0) to (System.nanoTime() - t1)
        }

        RollingGrid(cfg).let { warm -> // JIT warm-up with a full replay, same workload
            for (i in 0 until 60) step(warm, i)
        }

        val g = RollingGrid(cfg)
        val n = 240
        val ingestNs = LongArray(n)
        val fuseNs = LongArray(n)
        var lastResult: ParallaxFusion.FusionResult? = null
        for (i in 0 until n) {
            val pose = poseAt(i)
            val t0 = System.nanoTime()
            fusion.ingestRays(g, pose, frame, cloud)
            val t1 = System.nanoTime()
            lastResult = fusion.fuse(g, pose, frame, cloud)
            ingestNs[i] = t1 - t0
            fuseNs[i] = System.nanoTime() - t1
        }

        val res = lastResult!!
        assertNotNull("scale correction must engage with >= 8 full-confidence pairs", res.scale.scale)
        assertEquals("every point in the 1-8 m band ingests", cloud.size, res.pointsIngested)
        val occ = g.occupiedCount(poseAt(n - 1).tMs)
        val (ingMean, ingWorst) = meanWorst(ingestNs)
        val (fuseMean, fuseWorst) = meanWorst(fuseNs)
        println(("PARALLAX-2 perf: %d pts/update x %d updates — ingestRays mean=%.2f ms worst=%.2f ms; " +
            "fuse(+scale) mean=%.2f ms worst=%.2f ms; occupied=%d voxels").format(
                cloud.size, n, ingMean / 1e6, ingWorst / 1e6, fuseMean / 1e6, fuseWorst / 1e6, occ))
        assertTrue("need > 100 occupied voxels for a meaningful timing, got $occ", occ > 100)
        assertTrue("ingestRays mean ${ingMean / 1e6} ms must be under 20 ms", ingMean < 20_000_000L)
        assertTrue("fuse mean ${fuseMean / 1e6} ms must be under 20 ms", fuseMean < 20_000_000L)
    }

    // ------------------------------------------------------------------ fixtures

    /** ~40 confident points scattered over the image, distances spread across every
     *  band the estimator actually produces (NEAR_1_2 / MID_2_4 / FAR_4_8, none >= 8 m);
     *  half at confidence 1.0 so DepthScalerV2 always has its 8-pair minimum. */
    private fun parallaxCloud(): List<ParallaxPoint> {
        val rng = Random(42L)
        return List(40) { i ->
            val dist = 1.05 + rng.nextDouble() * 6.9 // 1.05 .. 7.95 m
            val u = 160.0 + rng.nextDouble() * 960.0
            val v = 180.0 + rng.nextDouble() * 360.0
            val conf = if (i % 2 == 0) 1.0 else 0.4 + rng.nextDouble() * 0.5
            ParallaxPoint(u, v, dist, conf, bandOf(dist))
        }
    }

    /** 1280x720 frame (same intrinsics as ParallaxFusionTest) whose depth at each
     *  point's own pixel is dist/1.17, so the scale correction always lands on ~1.17. */
    private fun frameFor(cloud: List<ParallaxPoint>): DepthFrame {
        val f = DepthFrame(0L, 1280, 720, 1108f, 1108f, 640f, 360f, FloatArray(1280 * 720) { 2f })
        for (p in cloud) {
            val row = floor(p.v).toInt().coerceIn(0, 719)
            val col = floor(p.u).toInt().coerceIn(0, 1279)
            f.meters[row * 1280 + col] = (p.distM / 1.17).toFloat()
        }
        return f
    }

    /** Oscillating forward flight, ~10 fps clock (decayTau is 25 s so decay bites),
     *  gentle yaw, camera 1.5 m down with a slight downward pitch. */
    private fun poseAt(i: Int) = GridPose(
        tMs = i * 100L,
        north = (6.0 + 4.0 * sin(i * 0.05)).toFloat(),
        east = (3.0 * cos(i * 0.07)).toFloat(),
        down = 1.5f,
        yawDeg = (15f * sin(i * 0.03)).toFloat(),
        camPitchDeg = -12f,
    )

    private fun meanWorst(ns: LongArray): Pair<Long, Long> {
        var sum = 0L
        var worst = 0L
        for (v in ns) { sum += v; if (v > worst) worst = v }
        return (sum / ns.size) to worst
    }
}
