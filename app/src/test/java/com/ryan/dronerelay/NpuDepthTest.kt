package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test
import java.io.File

class NpuDepthTest {
    @Test fun npuOnlyWhenEverythingHolds() {
        assertEquals(NpuDepth.Choice.NPU, NpuDepth.choose(fp32Present = true, metricBundled = false, npuStarted = true, sanityR = 0.9998))
        assertEquals(NpuDepth.Choice.CPU, NpuDepth.choose(false, false, true, 0.9998))           // fp32 model not bundled
        assertEquals(NpuDepth.Choice.CPU, NpuDepth.choose(true, true, true, 0.9998))             // metric fine-tune keeps its CPU path
        assertEquals(NpuDepth.Choice.CPU, NpuDepth.choose(true, false, false, Double.NaN))       // NPU failed to start
        assertEquals(NpuDepth.Choice.CPU, NpuDepth.choose(true, false, true, 0.95))              // started but disagrees with the CPU
        assertEquals(NpuDepth.Choice.CPU, NpuDepth.choose(true, false, true, Double.NaN))
        assertEquals(NpuDepth.Choice.NPU, NpuDepth.choose(true, false, true, NpuDepth.MIN_SANITY_R))
    }

    @Test fun cpuFallbackIsAlwaysForbiddenInsideTheNpuSession_andTheCacheIsWrittenOnlyWhenAsked() {
        val plain = NpuDepth.sessionConfig(null)
        assertEquals("1", plain["session.disable_cpu_ep_fallback"]); assertFalse(plain.containsKey("ep.context_enable"))
        val w = NpuDepth.sessionConfig(File("/tmp/x_ctx.onnx"))
        assertEquals("1", w["session.disable_cpu_ep_fallback"]); assertEquals("1", w["ep.context_enable"]); assertEquals("/tmp/x_ctx.onnx", w["ep.context_file_path"])
        assertEquals("libQnnHtp.so", NpuDepth.qnnOptions["backend_path"]); assertEquals("1", NpuDepth.qnnOptions["enable_htp_fp16_precision"])
    }

    @Test fun cacheFileChangesWithTheModelOrTheRuntime() {
        val d = File("/tmp"); val a = NpuDepth.cacheFile(d, byteArrayOf(1, 2, 3), "1.29.0")
        assertEquals(a, NpuDepth.cacheFile(d, byteArrayOf(1, 2, 3), "1.29.0"))
        assertNotEquals(a, NpuDepth.cacheFile(d, byteArrayOf(1, 2, 4), "1.29.0"))
        assertNotEquals(a, NpuDepth.cacheFile(d, byteArrayOf(1, 2, 3), "1.30.0"))
        assertTrue(a.name.startsWith("depth_qnn_ctx_") && a.name.endsWith(".onnx"))
    }

    @Test fun pearsonAndSanityInput() {
        val x = NpuDepth.sanityInput(1000); assertTrue(x.all { it in -1f..1f }); assertTrue(x.toSet().size > 100)
        assertEquals(1.0, NpuDepth.pearson(x, x.map { 2 * it + 3 }.toFloatArray()), 1e-9)
        assertEquals(-1.0, NpuDepth.pearson(x, x.map { -it }.toFloatArray()), 1e-9)
        assertTrue(NpuDepth.pearson(x, FloatArray(1000) { 1f }).isNaN())
        assertTrue(NpuDepth.pearson(x, FloatArray(10)).isNaN())
    }

    @Test fun adspPathStartsWithOurOwnLibraryDir() {
        val p = NpuDepth.adspLibraryPath("/data/app/x/lib/arm64")
        assertTrue(p.startsWith("/data/app/x/lib/arm64;")); assertTrue(p.contains("/vendor/lib/rfsa/adsp"))
    }
}
