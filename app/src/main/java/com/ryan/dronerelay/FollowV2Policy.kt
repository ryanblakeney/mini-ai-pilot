package com.ryan.dronerelay

import android.content.Context
import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import java.nio.FloatBuffer
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/** The decode seam the pipeline integrator uses (tests inject a stub; the phone uses [FollowV2Policy]). */
interface ActionPolicy {
    val available: Boolean
    /** x93 (3 stacked obs, oldest first) -> physical [vx_body m/s, vy_body m/s, yaw_rate rad/s]. */
    fun infer(x93: FloatArray): FloatArray
}

/**
 * The trained V2 follower policy on the phone (assets/models/follow_v2_policy.onnx, K-17 export):
 * input float32[1,93] named "obs" (RAW physical stacked obs), output float32[1,3] named "action"
 * (physical, vx >= 0 clamp already INSIDE the graph — see export_v2_onnx.py). Load pattern identical to
 * ReIdNet/DepthNet: XNNPACK vs CPU bake-off via [OrtPick], CPU fallback.
 */
class FollowV2Policy(ctx: Context, onLog: (String) -> Unit) : ActionPolicy {
    private val env = OrtEnvironment.getEnvironment()
    private var session: OrtSession? = null
    override var available = false; private set
    var backend = "-"; private set

    init {
        try {
            val bytes = ctx.assets.open("models/follow_v2_policy.onnx").readBytes()
            val p = OrtPick.create(env, bytes, "obs", longArrayOf(1, 93), lo = -4f, hi = 4f)
            session = p.session; available = true; backend = p.backend
            onLog("follow_v2 policy loaded (${bytes.size / 1024} KB, $backend)")
        } catch (e: Throwable) { available = false; backend = "-"; onLog("follow_v2 policy load FAILED: ${e.message}") }
    }

    override fun infer(x93: FloatArray): FloatArray {
        val s = session ?: return FloatArray(3)
        OnnxTensor.createTensor(env, FloatBuffer.wrap(x93), longArrayOf(1, 93)).use { t ->
            s.run(mapOf("obs" to t)).use { r ->
                val a = (r[0].value as Array<FloatArray>)[0]
                return FloatArray(3) { i -> if (i < a.size) a[i] else 0f }
            }
        }
    }

    fun close() { try { session?.close() } catch (_: Throwable) {} }

    companion object {
        const val YAW_CAP_RAD_S = 0.8f          // follow_pilot.py L82 (command cap, rad/s)
        const val V_MAX = 1.6f                   // twin V_MAX (v1 twin; v2 vx ceiling for vy clip)

        /**
         * The FULL decode of a raw physical policy action into a command proposal, per the deployed runtime
         * contract: vx hard-clamped >= 0 OUTSIDE the graph too (belt-and-braces, [StopShield.hardForwardOnly]),
         * vy clipped to +-V_MAX, yaw clipped to +-YAW_CAP (0.8 rad/s). Body frame straight into VelCmd
         * (forward+/right+), down = -vz from the supervisor, yaw converted rad/s -> deg/s.
         */
        fun decode(act: FloatArray, down: Float, yawRateRadS: Float): VelCmd = VelCmd(
            StopShield.hardForwardOnly(act[0]),
            act.getOrElse(1) { 0f }.coerceIn(-V_MAX, V_MAX),
            down,
            (Math.toDegrees(yawRateRadS.coerceIn(-YAW_CAP_RAD_S, YAW_CAP_RAD_S).toDouble())).toFloat(),
        )

        /** NaN/Inf hygiene: anything not finite on any axis becomes 0 (a stale plan beats a poison pill). */
        fun sanitize(cmd: VelCmd): VelCmd = VelCmd(
            if (cmd.fwd.isFinite()) cmd.fwd else 0f, if (cmd.right.isFinite()) cmd.right else 0f,
            if (cmd.down.isFinite()) cmd.down else 0f, if (cmd.yawRate.isFinite()) cmd.yawRate else 0f)

        /** Camera-pinhole horizontal offset of a normalised box centre (0..1 -> rad). */
        fun bearingOffRad(cx: Float, hfovRad: Double): Double =
            kotlin.math.tan((cx - 0.5).toDouble() * 2.0 * kotlin.math.tan(hfovRad / 2.0))
    }
}
