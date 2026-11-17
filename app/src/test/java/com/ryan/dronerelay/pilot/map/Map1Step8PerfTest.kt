package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 8 (docs/MAP1_GUIDE.md): budget check. JVM proxy bar median < 25 ms per update (the real
 * <= 20 ms bar is measured on the Fold 7 later). Warm up with a full replay, then time 100
 * updates cycling the synthetic frames; tMs advances one cycle per full lap so decay is exercised.
 */
class Map1Step8PerfTest {
    @Test fun medianUpdateStaysUnderTheJvmProxyBar() {
        val fx = Map1Fixtures.loadSynthetic()
        RollingGrid().let { warm -> // JIT warm-up with one full replay
            for (i in fx.frames.indices) warm.update(fx.frames[i], fx.depthFrame(i))
        }
        val g = RollingGrid()
        val ns = LongArray(100)
        var lastT = 0L
        var cycle = 0
        for (done in 0 until 100) {
            val i = done % fx.frames.size
            if (i == 0) cycle++
            val pose = fx.frames[i].copy(tMs = fx.frames[i].tMs + cycle * 12_000L)
            lastT = pose.tMs
            val t0 = System.nanoTime()
            g.update(pose, fx.depthFrame(i))
            ns[done] = System.nanoTime() - t0
        }
        val sorted = ns.sorted()
        val median = sorted[50]
        val p95 = sorted[94]
        val occ = g.occupiedCount(lastT)
        println("MAP-1 perf: median=%.1f ms p95=%.1f ms occupied=%d voxels".format(median / 1e6, p95 / 1e6, occ))
        assertTrue("need > 100 occupied voxels for a meaningful timing, got $occ", occ > 100)
        assertTrue("median update $median ns must be under 25 ms", median < 25_000_000L)
    }
}
