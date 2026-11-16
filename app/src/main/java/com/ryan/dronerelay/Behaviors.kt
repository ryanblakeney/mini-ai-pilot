package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.Telemetry
import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.safety.ObstacleInfo
import com.ryan.dronerelay.pilot.safety.SafetyConfig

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
    val allTracks: List<Track> = emptyList(),   // every FRESH track this frame (re-lock candidates for [FollowBehavior])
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
 * 7b look-around: hover and turn slowly in place while the [ScanRoster] builds the "who is here" list (wired in [Pilot]).
 * HARD SAFETY RULE from Ryan: yaw ONLY — this behaviour never proposes translation, in any branch. It never finishes on its own:
 * Ryan leaves by tapping a person (-> FOLLOW), pressing STOP, or the battery/safety layer ending the flight.
 */
object ScanBehavior : Behavior {
    override val name = "scan"
    override fun step(o: Observation) = VelCmd(0f, 0f, 0f, 15f)   // 15 deg/s clockwise, no fwd/right/down — ever
}

/**
 * Follow at a chosen distance (no learning): yaw to keep the target centred in the image, move forward/back to hold the estimated range
 * [desiredM] (from apparent size, see [Range]). Never closer than [minM]; no forward motion without a usable range estimate.
 * LOST-TARGET PLAN (yaw-only, no flight until re-found): hold still for [holdMs] (the person may step back into view), then TURN back
 * toward the side they left on ([exitSide], [exitTurnDeg] deg = EXIT), then sweep the rest of the view (SCAN) while
 * re-locking on an APPEARANCE match only ([ReID], >= matchMin and clearly best). After [searchBudgetMs] of searching the behaviour
 * gives up (finished -> pilot hovers). [scanDeg] and [giveUpMs] are IGNORED (deprecated, kept only for API compatibility): the
 * sweep runs until the search budget expires, and the budget replaces the old give-up timeout.
 * WRONG PERSON: while chasing, if the target's fingerprint stops matching the one captured at lock ([ReID.swapBelow] for [swapAfter]
 * consecutive steps — the byte-tracker swapped identity on a crossing) the behaviour drops into the search plan with the same look.
 * Once tracks carry timestamped embeddings (every real frame from Perception), the stricter [swapAfterNewEmb] applies instead: each
 * counted step is then a fresh distinct embedding, so fewer consecutive mismatches already prove the swap.
 */
class FollowBehavior(
    private val desiredM: () -> Float = { 4.5f },
    private val kYaw: Float = 35f,      // deg/s of yaw per unit of horizontal image error (-1..1)
    private val kRange: Float = 0.35f,  // m/s per metre of range error
    private val deadband: Float = 0.06f, private val rangeBand: Float = 0.4f,
    private val minM: Float = 1.5f,
    private val loseMs: Long = 1500,
    @Deprecated("ignored, kept for API compat; superseded by searchBudgetMs") private val giveUpMs: Long = 8000,
    private val searchYawDegS: Float = 15f, private val holdMs: Long = 1200,
    private val exitTurnDeg: Float = 60f,
    @Deprecated("ignored, kept for API compat; SCAN sweeps until searchBudgetMs expires") private val scanDeg: Float = 360f,
    private val searchBudgetMs: Long = 30000,
    private val swapAfter: Int = 5,
    private val swapAfterNewEmb: Int = 3,
) : Behavior {
    override val name = "follow"

    enum class Phase { CHASING, HOLD, EXIT, SCAN, DONE }

    @Volatile private var lostSince = 0L
    @Volatile private var gaveUp = false
    override val finished get() = gaveUp

    @Volatile private var wantCls = -1                 // class of the person we locked onto
    /** Who the target is: gallery of looks + known bystanders + the multi-frame re-lock decision ([TargetIdentity]). */
    val identity = TargetIdentity()
    @Volatile private var lastSwapEmbMs = -1L   // step() writes (pilot thread), resetIdentity() resets (UI thread)
    @Volatile private var lastTarget: Track? = null    // last followed Track object (lives in the tracker, keeps exitSide/vx after loss)
    @Volatile internal var phase = Phase.CHASING; private set
    @Volatile private var phaseStartMs = 0L
    @Volatile private var accTurnDeg = 0f
    private var prevMs = 0L
    @Volatile private var lowSimStreak = 0
    @Volatile private var reLockId: Int? = null

    /** Tap-retarget (UI thread): drop the captured identity so a fresh tap starts clean; the pilot thread reads these fields in step(). */
    fun resetIdentity() { wantCls = -1; identity.reset(); lastSwapEmbMs = -1L; lastTarget = null; lowSimStreak = 0; phase = Phase.CHASING; phaseStartMs = 0L; accTurnDeg = 0f; lostSince = 0L; gaveUp = false; reLockId = null }

    /** The pilot calls this once per tick: non-null = re-lock this track id (then the behaviour resumes CHASING). */
    fun consumeReLock(): Int? = reLockId.also { reLockId = null }

    override fun step(o: Observation): VelCmd {
        val now = o.nowMs
        val dt = (now - prevMs).coerceIn(0L, 500L) / 1000f
        prevMs = now
        if (phase == Phase.DONE) return VelCmd.ZERO
        val t = o.target
        var seen = t != null && now - t.lastSeenMs <= loseMs
        // A lost target that reappears under its OLD track id (the tracker re-associates by position for up to 25 s) gets no
        // free pass: it must pass the appearance decision like any other candidate (bench 2026-11-13: wrong-person re-locks).
        if (seen && phase != Phase.CHASING && identity.hasIdentity && t!!.embedding != null) seen = false
        if (seen) {
            lastTarget = t
            if (wantCls < 0) wantCls = t!!.cls
            if (phase == Phase.CHASING) {
                val sc = identity.observeTarget(t!!, o.allTracks, now)
                val te = t.embedding
                if (sc != null && te != null) {
                    if (t.embMs == 0L || t.embMs != lastSwapEmbMs) {       // count each NEW embedding once (the pilot ticks faster than re-ID)
                        lastSwapEmbMs = t.embMs
                        lowSimStreak = if (sc < ReID.swapBelowFor(te)) lowSimStreak + 1 else 0
                    }
                    if (lowSimStreak >= (if (t.embMs == 0L) swapAfter else swapAfterNewEmb)) seen = false   // identity swap: treat as lost, the gallery stays
                }
            }
        }
        if (seen) {
            if (phase != Phase.CHASING) { phase = Phase.CHASING; lostSince = 0L; accTurnDeg = 0f; lowSimStreak = 0 }  // same id alive again -> resume
            val ex = (t!!.box.cx - 0.5f) * 2f                       // + = target right of centre
            val yaw = if (abs(ex) < deadband) 0f else (kYaw * ex)
            val centred = (1f - abs(ex)).coerceIn(0f, 1f)   // don't drive toward a target at the edge of view
            val r = t.rangeM
            var fwd = 0f
            if (!r.isNaN()) {
                val err = r - desiredM().coerceAtLeast(minM)      // + = too far -> forward
                if (abs(err) > rangeBand) fwd = (kRange * err).coerceIn(-0.5f, 1.0f) * centred
                if (r < minM + 0.5f) fwd = minOf(fwd, 0f)         // inside the minimum range: never advance
            }
            return VelCmd(fwd, 0f, 0f, yaw)
        }
        // ---- searching ----
        if (phase == Phase.CHASING) {   // just lost (or swapped): remember which side they left on
            lostSince = now; phaseStartMs = now; phase = Phase.HOLD
        }
        if (now - lostSince > searchBudgetMs) { phase = Phase.DONE; gaveUp = true; return VelCmd.ZERO }
        val rl = reLockCandidate(o)
        if (rl != null) {
            reLockId = rl.id
            phase = Phase.CHASING; accTurnDeg = 0f; lostSince = 0L; lowSimStreak = 0
            return VelCmd.ZERO   // the pilot applies the id on this tick; don't move yet
        }
        return when (phase) {
            Phase.HOLD -> {
                if (now - phaseStartMs >= holdMs) { phase = Phase.EXIT; phaseStartMs = now }
                VelCmd.ZERO
            }
            Phase.EXIT, Phase.SCAN -> {
                val yaw = sideOf(lastTarget) * searchYawDegS
                accTurnDeg += abs(yaw) * dt   // keep sweeping until the budget expires
                if (phase == Phase.EXIT && accTurnDeg >= exitTurnDeg) { phase = Phase.SCAN; phaseStartMs = now }
                VelCmd(0f, 0f, 0f, yaw)
            }
            Phase.DONE -> VelCmd.ZERO
            Phase.CHASING -> VelCmd.ZERO
        }
    }

    /** Which way to sweep: the tracker's exitSide if set, else infer from the last box (vx first, then which half of the image). */
    private fun sideOf(tk: Track?): Float = when {
        tk == null -> 1f
        tk.exitSide != 0f -> tk.exitSide
        tk.vx > 0.1f -> 1f
        tk.vx < -0.1f -> -1f
        tk.box.cx > 0.5f -> 1f
        tk.box.cx < 0.5f -> -1f
        else -> 1f
    }

    /** Appearance decision among the fresh tracks: see [TargetIdentity.pick] (threshold + margins + 3 embeddings in a row). */
    private fun reLockCandidate(o: Observation): Track? {
        if (wantCls >= 0 && identity.cls < 0) return null
        return identity.pick(o.allTracks)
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
