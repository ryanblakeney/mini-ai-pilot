package com.ryan.dronerelay

import java.io.File
import java.util.zip.CRC32

/**
 * 0.17.0 (PIVOT Phase 1 Task 1.2, 2026-11-19): run the frozen RELATIVE depth model on the Snapdragon NPU (Qualcomm QNN HTP, fp16) instead of the
 * CPU. Measured on Ryan's Fold 7 (SM8750) with DepthBench 0.4: fp32 448x252 model on QNN HTP fp16 = 7.8 ms median (CPU int8 = 138-260 ms),
 * output Pearson r = 0.9998 vs CPU fp32. Pure logic here (JVM-tested); the Android/ORT glue is in DepthEstimator.
 *
 * Start-up rules that made QNN work on this phone (DepthBench 0.4; github itsallgoody/onnxruntime-qnn-snapdragon-8-elite-gen5):
 *  manifest <uses-native-library> libcdsprpc.so + libOpenCL.so, native libs extracted, ADSP_LIBRARY_PATH = our native lib dir + vendor DSP dirs
 *  set BEFORE the first QNN session, onnxruntime-android-qnn 1.29.0 (its own qnn-runtime 2.42.0).
 */
object NpuDepth {
    const val FP32_ASSET = "models/dav2s_rel_448x252_fp32.onnx"
    /** A started NPU session must agree with the CPU model on a fixed input at least this well, else the app stays on the CPU. */
    const val MIN_SANITY_R = 0.98

    fun adspLibraryPath(nativeLibDir: String) = "$nativeLibDir;/odm/lib/rfsa/adsp;/vendor/lib/rfsa/adsp/;/system/lib/rfsa/adsp;/system/vendor/lib/rfsa/adsp;/dsp"

    /** QNN HTP options; CPU fallback is FORBIDDEN so a model the NPU cannot fully run fails loudly (DepthBench 0.1: a silent fallback looked like the NPU). */
    fun sessionConfig(cacheWrite: File?): Map<String, String> = buildMap {
        put("session.disable_cpu_ep_fallback", "1")
        if (cacheWrite != null) { put("ep.context_enable", "1"); put("ep.context_file_path", cacheWrite.absolutePath); put("ep.context_embed_mode", "1") }
    }
    val qnnOptions: Map<String, String> = mapOf("backend_path" to "libQnnHtp.so", "enable_htp_fp16_precision" to "1", "htp_performance_mode" to "burst")

    /** Compiled-graph cache file: tied to the exact model bytes and runtime version, so a new model or ORT never loads a stale graph. */
    fun cacheFile(dir: File, modelBytes: ByteArray, ortVersion: String): File {
        val crc = CRC32().apply { update(modelBytes) }.value
        return File(dir, "depth_qnn_ctx_${java.lang.Long.toHexString(crc)}_${ortVersion.replace(Regex("[^0-9A-Za-z.]"), "_")}.onnx")
    }

    fun pearson(a: FloatArray, b: FloatArray): Double {
        if (a.size != b.size || a.isEmpty()) return Double.NaN
        var ma = 0.0; var mb = 0.0; for (i in a.indices) { ma += a[i]; mb += b[i] }; ma /= a.size; mb /= b.size
        var sab = 0.0; var saa = 0.0; var sbb = 0.0
        for (i in a.indices) { val x = a[i] - ma; val y = b[i] - mb; sab += x * y; saa += x * x; sbb += y * y }
        return if (saa <= 0 || sbb <= 0) Double.NaN else sab / Math.sqrt(saa * sbb)
    }

    /** Deterministic test input (normalised-image range) for the start-up sanity check. */
    fun sanityInput(n: Int): FloatArray = FloatArray(n) { ((it * 7919L) % 1000L) / 500f - 1f }

    enum class Choice { NPU, CPU }
    /** The decision: NPU only when the fp32 model is bundled, the metric model is NOT (it keeps its proven CPU path), the session started, and it agrees with the CPU. */
    fun choose(fp32Present: Boolean, metricBundled: Boolean, npuStarted: Boolean, sanityR: Double): Choice =
        if (fp32Present && !metricBundled && npuStarted && sanityR.isFinite() && sanityR >= MIN_SANITY_R) Choice.NPU else Choice.CPU
}
