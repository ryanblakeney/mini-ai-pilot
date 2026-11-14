package com.ryan.dronerelay

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import java.nio.FloatBuffer

/**
 * Picks the faster ONNX Runtime backend for one model ON THIS PHONE, at load time (app review 2026-11-13).
 * Builds the plain CPU session and an XNNPACK session, runs both on the same fixed input, and keeps XNNPACK only if it
 * (a) loads, (b) gives the same answer (max difference <= 2 % of the output range) and (c) is at least 15 % faster.
 * Anything else -> CPU, exactly as before. Costs a few timed runs per model on the perception thread at start-up.
 */
object OrtPick {
    class Picked(val session: OrtSession, val backend: String, val cpuMs: Float, val xnnMs: Float)

    private fun bench(env: OrtEnvironment, s: OrtSession, input: String, shape: LongArray, data: FloatArray): Pair<Float, FloatArray> {
        var out = FloatArray(0); val times = ArrayList<Long>()
        repeat(4) { k ->
            val t0 = System.nanoTime()
            OnnxTensor.createTensor(env, FloatBuffer.wrap(data), shape).use { t ->
                s.run(mapOf(input to t)).use { r ->
                    val fb = (r[0] as OnnxTensor).floatBuffer
                    if (k == 3) { out = FloatArray(fb.remaining()); fb.get(out) }
                }
            }
            if (k > 0) times += System.nanoTime() - t0          // first run is warm-up
        }
        times.sort()
        return Pair(times[times.size / 2] / 1e6f, out)
    }

    fun create(env: OrtEnvironment, bytes: ByteArray, input: String, shape: LongArray, threads: Int = 4, lo: Float = -1f, hi: Float = 1f): Picked {
        val cpu = env.createSession(bytes, OrtSession.SessionOptions().apply { setIntraOpNumThreads(threads) })
        var cpuMs = -1f; var xnnMs = -1f
        try {
            val n = shape.fold(1L) { a, b -> a * b }.toInt()
            val rnd = java.util.Random(1)
            val data = FloatArray(n) { lo + rnd.nextFloat() * (hi - lo) }
            val (tc, oc) = bench(env, cpu, input, shape, data); cpuMs = tc
            val xs = env.createSession(bytes, OrtSession.SessionOptions().apply {
                setIntraOpNumThreads(1)
                addXnnpack(mapOf("intra_op_num_threads" to threads.toString()))
            })
            var keep = false
            try {
                val (tx, ox) = bench(env, xs, input, shape, data); xnnMs = tx
                var range = 1e-3f; var diff = 0f
                if (ox.size == oc.size) {
                    for (i in oc.indices) { val a = kotlin.math.abs(oc[i]); if (a > range) range = a; val d = kotlin.math.abs(oc[i] - ox[i]); if (d > diff) diff = d }
                    keep = diff <= 0.02f * range && tx < tc * 0.85f
                }
            } finally { if (!keep) runCatching { xs.close() } }
            if (keep) { runCatching { cpu.close() }; return Picked(xs, "xnnpack", cpuMs, xnnMs) }
        } catch (_: Throwable) { /* XNNPACK unavailable or failed on this model: stay on CPU */ }
        return Picked(cpu, "cpu", cpuMs, xnnMs)
    }
}
