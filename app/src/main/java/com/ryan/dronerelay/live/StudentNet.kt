package com.ryan.dronerelay.live

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import android.content.Context
import com.ryan.dronerelay.OrtPick
import java.nio.FloatBuffer

/**
 * The compiled IMIT-2b student on the phone: assets/models/student.onnx (imit2 run_seed2, seed2
 * 726 KB; input (1,465) float32 -> output (1,2) in -1..1, tanh included in the graph). The asset
 * dir is gitignored — tools/fetch_models.sh copies it from the local training dir.
 *
 * Same ONNX Runtime asset-loading pattern as Perception.kt (OrtPick picks XNNPACK only when it is
 * loaded, agrees within 2 % and is 15 % faster; else CPU). A missing/failed model never crashes:
 * tryCreate returns null, LiveMapper then logs one "model-unavailable" su line and disables itself.
 */
class StudentNet private constructor(private val env: OrtEnvironment, private val session: OrtSession) : StudentInfer, AutoCloseable {
    companion object {
        const val ASSET = "models/student.onnx"
        const val INPUT = "obs"
        fun tryCreate(ctx: Context): StudentNet? = runCatching {
            val env = OrtEnvironment.getEnvironment()
            val bytes = ctx.assets.open(ASSET).readBytes()
            val picked = OrtPick.create(env, bytes, INPUT, longArrayOf(1L, StudentViewObs.OBS_DIM.toLong()), lo = 0f, hi = 2f)
            StudentNet(env, picked.session)
        }.getOrNull()
    }

    override fun infer(obs: FloatArray): FloatArray =
        OnnxTensor.createTensor(env, FloatBuffer.wrap(obs), longArrayOf(1L, obs.size.toLong())).use { t ->
            session.run(mapOf(INPUT to t)).use { r ->
                val fb = (r[0] as OnnxTensor).floatBuffer
                FloatArray(fb.remaining()).also { fb.get(it) }
            }
        }

    override fun close() { runCatching { session.close() } }
}
