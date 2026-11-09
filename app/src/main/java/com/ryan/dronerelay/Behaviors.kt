package com.ryan.dronerelay

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import java.io.File
import java.nio.FloatBuffer
import kotlin.math.abs

/** Everything a behaviour may look at in one pilot tick. */
class Observation(
    val tele: Telemetry?, val nowMs: Long,
    val target: Track?,            // the track being followed (null if none selected / lost)
    val obstacle: ObstacleInfo?,
    val northM: Float, val eastM: Float, val headingDeg: Float,   // position relative to the home/engage point
)

/** A behaviour proposes a body-frame velocity command; it may not touch the aircraft. The safety layer sits after it. */
interface Behavior {
    val name: String
    fun step(o: Observation): VelCmd
    /** True when this behaviour has given up (e.g. target lost too long) and the pilot should fall back to hover. */
    val finished: Boolean get() = false
}

object HoldBehavior : Behavior {
    override val name = "hold"
    override fun step(o: Observation) = VelCmd.ZERO   // the aircraft's own stabilisation holds position
}

/**
 * Follow at a chosen distance (no learning): yaw to keep the target centred in the image, move forward/back to hold the estimated range
 * [desiredM] (from apparent size, see [Range]). Never closer than [minM]; no forward motion without a usable range estimate.
 * Hovers when the target is lost; gives up after [giveUpMs].
 */
class FollowBehavior(
    private val desiredM: () -> Float = { 4.5f },
    private val kYaw: Float = 35f,      // deg/s of yaw per unit of horizontal image error (-1..1)
    private val kRange: Float = 0.35f,  // m/s per metre of range error
    private val deadband: Float = 0.06f, private val rangeBand: Float = 0.4f,
    private val minM: Float = 1.5f,
    private val loseMs: Long = 1500, private val giveUpMs: Long = 8000,
) : Behavior {
    override val name = "follow"
    private var lostSince = 0L
    private var gaveUp = false
    override val finished get() = gaveUp

    override fun step(o: Observation): VelCmd {
        val t = o.target
        if (t == null || o.nowMs - t.lastSeenMs > loseMs) {
            if (lostSince == 0L) lostSince = o.nowMs
            if (o.nowMs - lostSince > giveUpMs) gaveUp = true
            return VelCmd.ZERO
        }
        lostSince = 0L
        val ex = (t.box.cx - 0.5f) * 2f                       // + = target right of centre
        val yaw = if (kotlin.math.abs(ex) < deadband) 0f else (kYaw * ex)
        val centred = (1f - kotlin.math.abs(ex)).coerceIn(0f, 1f)   // don't drive toward a target at the edge of view
        val r = t.rangeM
        var fwd = 0f
        if (!r.isNaN()) {
            val err = r - desiredM().coerceAtLeast(minM)      // + = too far -> forward
            if (kotlin.math.abs(err) > rangeBand) fwd = (kRange * err).coerceIn(-0.5f, 1.0f) * centred
            if (r < minM + 0.5f) fwd = minOf(fwd, 0f)         // inside the minimum range: never advance
        }
        return VelCmd(fwd, 0f, 0f, yaw)
    }
}

/** Optional avoidance layer: turns away from the clearer side when something is close ahead. Applied BEFORE the safety layer. */
object AvoidModifier {
    fun apply(cmd: VelCmd, ob: ObstacleInfo?, nowMs: Long, cfg: SafetyConfig): VelCmd {
        if (ob == null || nowMs - ob.tMs > cfg.obstacleMaxAgeMs) return cmd
        if (ob.front < cfg.obstacleSlow) return cmd
        val turnRight = ob.right < ob.left                    // yaw toward the clearer side
        val yaw = if (turnRight) 20f else -20f
        return VelCmd(minOf(cmd.fwd, 0f), cmd.right, cmd.down, if (abs(cmd.yawRate) > abs(yaw)) cmd.yawRate else yaw)
    }
}

/**
 * The trained pilot (SAC actor exported to ONNX) running ON THE PHONE. File: filesDir/policy.onnx (+ optional policy.json).
 * Observation (same 15 numbers as the simulator): [position error NED(3), velocity NED(3), roll/pitch/yaw rad(3), angular velocity rad/s(3), last action(3)].
 * hover_v7 outputs a direct velocity setpoint; waypoint_v2 is residual-P (action = correction on top of the scripted P term).
 * HONEST: the real aircraft gives no angular rate, so it is estimated from attitude differences; the policy has only ever seen simulator noise.
 */
class PolicyBehavior(private val dir: File, private val onLog: (String) -> Unit) : Behavior {
    override val name = "policy"
    private val env = OrtEnvironment.getEnvironment()
    private var session: OrtSession? = null
    private var residual = false
    private var last = FloatArray(3)
    private var prevRpy: FloatArray? = null; private var prevMs = 0L
    private var holdN = Float.NaN; private var holdE = Float.NaN; private var holdD = Float.NaN
    val available get() = session != null

    init {
        try {
            val f = File(dir, "policy.onnx")
            if (f.exists()) { session = env.createSession(f.readBytes(), OrtSession.SessionOptions()); onLog("policy loaded (${f.length() / 1024} KB)") }
            else onLog("no policy.onnx on the phone yet (export from the trained SAC model)")
            val j = File(dir, "policy.json"); if (j.exists()) residual = j.readText().contains("\"residual\": true") || j.readText().contains("\"residual\":true")
        } catch (e: Throwable) { onLog("policy load failed: ${e.message}") }
    }

    fun setHold(n: Float, e: Float, altUpM: Float) { holdN = n; holdE = e; holdD = -altUpM; last = FloatArray(3) }

    override fun step(o: Observation): VelCmd {
        val s = session ?: return VelCmd.ZERO
        val t = o.tele ?: return VelCmd.ZERO
        if (holdN.isNaN()) setHold(o.northM, o.eastM, t.altM.toFloat())
        val rpy = floatArrayOf(Math.toRadians(t.roll).toFloat(), Math.toRadians(t.pitch).toFloat(), Math.toRadians(t.yaw).toFloat())
        val ang = FloatArray(3)
        prevRpy?.let { p -> val dt = (o.nowMs - prevMs) / 1000f; if (dt > 0.001f) for (i in 0..2) ang[i] = (rpy[i] - p[i]) / dt }
        prevRpy = rpy; prevMs = o.nowMs
        val err = floatArrayOf(o.northM - holdN, o.eastM - holdE, (-t.altM.toFloat()) - holdD)
        val vel = floatArrayOf(t.velN.toFloat(), t.velE.toFloat(), t.velD.toFloat())
        val obs = FloatArray(15)
        System.arraycopy(err, 0, obs, 0, 3); System.arraycopy(vel, 0, obs, 3, 3); System.arraycopy(rpy, 0, obs, 6, 3)
        System.arraycopy(ang, 0, obs, 9, 3); System.arraycopy(last, 0, obs, 12, 3)
        val a = try {
            OnnxTensor.createTensor(env, FloatBuffer.wrap(obs), longArrayOf(1, 15)).use { inp ->
                s.run(mapOf(s.inputNames.first() to inp)).use { r -> (r[0].value as Array<FloatArray>)[0] }
            }
        } catch (e: Throwable) { onLog("policy run failed: ${e.message}"); return VelCmd.ZERO }
        val act = FloatArray(3) { a[it].coerceIn(-1f, 1f) }
        val cmdNed = if (residual) FloatArray(3) { (-0.8f * obs[it]).coerceIn(-1f, 1f) + 0.5f * act[it] } else act
        val c = FloatArray(3) { cmdNed[it].coerceIn(-1f, 1f) }
        last = c
        val (fwd, right, down) = Geo.nedToBody(c[0], c[1], c[2], o.headingDeg)
        return VelCmd(fwd, right, down, 0f)
    }
}
