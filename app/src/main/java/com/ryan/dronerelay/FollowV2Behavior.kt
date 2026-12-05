package com.ryan.dronerelay

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * K-18 pipeline integrator: the Mode.POLICY behaviour running the V2 follower end-to-end on the phone.
 *
 * Every 250 ms policy tick (the V2 DT contract; between ticks the last command is simply re-sent by the
 * pilot loop): OccMap polar proximity + walker feature + body velocity + AGL -> [FollowV2Obs] 31-dim ->
 * [FrameStack] x93 -> [ActionPolicy] (follow_v2_policy.onnx, physical [vx,vy,yaw_rate] with the in-graph
 * vx>=0 clamp) -> hard decode clamp -> [FollowSupervisorV2] vz + gimbal (the deterministic truth_act pair:
 * the LEARNED policy owns vx/vy/yaw, the DETERMINISTIC supervisor owns vz/gimbal, ppo_follow_v2.step_policy)
 * -> [StopShield] clone shield against the OccMap -> command. The DriftGuard boundary check stays behind it
 * (Pilot.boundary = the same OccMap), safety layer keeps final authority.
 *
 * Walker feature state mirrors WalkerDetector (follow_pilot.py L622) SIMPLIFIED for the phone: a Track this
 * tick means the app tracker already passed identity (TargetIdentity owns re-acquisition — this behaviour
 * never grabs a guessed person); the world estimate is HELD in the home frame while unseen, so own-motion
 * odometry comes free from telemetry, exactly like the detector's last-seen hold.
 *
 * Lost-person: tss > 20 s of no sighting -> finished=true -> the Pilot drops to HOLD (documented choice,
 * card K-18; the 10 s tss obs cap trains amnesia well before that). A never-acquired target times out on
 * the same 20 s window (tss measured from engage), added by K18-REV-C.
 */
class FollowV2Behavior(
    private val occ: OccMap,
    private val supervisor: FollowSupervisorV2,
    private val policy: ActionPolicy,
    private val link: () -> FlightLink?,
    private val onLog: (String) -> Unit = {},
    private val voxels: RollingVoxelMap? = null,
    private val calibrator: MetricDepthCalibrator? = null,
) : Behavior {
    override val name = "follow-v2"

    /** Used by Pilot to gate Mode.POLICY: a dead (zero-output) follower — model failed to load — can never engage. */
    val available: Boolean get() = policy.available

    private val frames = FrameStack()
    private val detour = LocalDetourPlanner()
    private var prevMs = 0L
    private var lastPolicyMs = 0L
    private var engagedMs = 0L

    // walker feature memory (WalkerDetector-style hold; home frame => odometry is free)
    private var estN = Float.NaN; private var estE = Float.NaN
    private var tssS = 0f
    private var lastSeenDir = 1f           // +1 = spin right, -1 = spin left during lost-target 360° search
    @Volatile var searching = false; private set

    @Volatile private var gaveUp = false
    override val finished get() = gaveUp

    @Volatile var lastCmd = VelCmd.ZERO; private set
    @Volatile var lastGimbalPitchDeg = Float.NaN; private set
    private var lastSentGimbal = Float.NaN
    @Volatile var lastInferMs = 0L; private set
    @Volatile var lastOccMs = 0L; private set
    @Volatile var lastState = FollowSupervisorV2.State.FOLLOW; private set
    private var logTick = 0

    /**
     * ENV-2-R2: the CURRENT walker estimate the obs is built from, exposed for the depth thread's
     * [SubjectMask] gate (same estimate, not ground truth: bearing rel nose == obs 24, range == obs 25
     * raw, tss == obs 27 raw). Null until the first track; staleness is the caller's [SubjectEst.tssSec] check.
     */
    @Volatile var subjectEst: SubjectEst? = null; private set

    /** Pilot calls this on mode entry (and reset between policy runs): episode semantics restart, zero-pad. */
    fun onEngage(nowMs: Long) {
        frames.reset(); supervisor.reset(); occ.reset(); voxels?.reset(); calibrator?.reset(); detour.reset()
        estN = Float.NaN; estE = Float.NaN; tssS = 0f; lastSeenDir = 1f; searching = false; subjectEst = null
        prevMs = 0L; lastPolicyMs = 0L; engagedMs = nowMs; gaveUp = false
        lastCmd = VelCmd.ZERO; lastSentGimbal = Float.NaN; lastGimbalPitchDeg = Float.NaN
    }

    override fun step(o: Observation): VelCmd {
        val t = o.tele ?: return lastCmd
        val now = o.nowMs
        val dt = if (prevMs == 0L) 0.25f else ((now - prevMs).coerceIn(1L, 500L) / 1000f)
        prevMs = now
        val headingRad = Math.toRadians(o.headingDeg.toDouble())
        val hfovRad = Math.toRadians(HFOV_DEG)

        // ---- walker feature state ----
        val tg = o.target
        if (tg != null) {
            val r = if (!tg.rangeM.isNaN()) tg.rangeM else if (!estN.isNaN()) hypot(estN - o.northM, estE - o.eastM) else FALLBACK_RANGE
            val off = FollowV2Policy.bearingOffRad(tg.box.cx, hfovRad)
            if (abs(off) > 0.05) lastSeenDir = if (off >= 0.0) 1f else -1f
            val brg = headingRad + off
            estN = o.northM + (r * cos(brg)).toFloat()
            estE = o.eastM + (r * sin(brg)).toFloat()
            tssS = 0f
        } else if (estN.isNaN()) {
            tssS = ((now - engagedMs).coerceAtLeast(0L) / 1000f)      // never seen: honest zero feature, tss grows (python: [0,0,0,t])
        } else {
            tssS += dt                                                 // hold the estimate; range/bearing change via own motion only
        }
        // K18-REV-C: no `!estN.isNaN()` condition — in the never-seen branch tssS grows from engage time,
        // so the same 20 s cap also times out a target that was NEVER acquired: the behaviour finishes and
        // the Pilot falls back to HOLD instead of running the follow loop forever on zero sightings.
        if (tssS > GIVEUP_TSS_S) { gaveUp = true; return VelCmd.ZERO }
        val seen = !estN.isNaN() && tssS <= 0.01f
        val range = if (estN.isNaN()) 0f else hypot(estN - o.northM, estE - o.eastM)
        val bErr = if (estN.isNaN()) 0f else OccMap.wrap(atan2((estE - o.eastM).toDouble(), (estN - o.northM).toDouble()) - headingRad).toFloat()
        // ENV-2-R2: publish THIS tick's estimate for the depth-thread subject mask (same numbers as obs 24/25/27).
        subjectEst = if (estN.isNaN()) null else SubjectEst(bErr.toDouble(), range.toDouble(), tssS.toDouble())

        // ---- 4 Hz policy tick ----
        val zAgl = (if (t.ultrasonicM.isFinite() && t.ultrasonicM > 0.2) t.ultrasonicM else t.altM).toFloat()
        voxels?.lastZ = zAgl
        if (now - lastPolicyMs >= POLICY_PERIOD_MS) {
            lastPolicyMs = now
            val t0 = System.nanoTime()
            val prox = voxels?.polarProximity(o.northM, o.eastM, headingRad, zAgl)
                ?: occ.polarProximity(o.northM, o.eastM, headingRad)
            lastOccMs = (System.nanoTime() - t0) / 1_000_000
            // body velocity from telemetry ground velocity (world NED) — the obs was built from exactly this rotation
            val (vb, vs, _) = Geo.nedToBody(t.velN.toFloat(), t.velE.toFloat(), 0f, o.headingDeg)
            val obs = FollowV2Obs.build(prox, bErr, range, seen, tssS, vb, vs, zAgl)
            val x93 = frames.stackAndPush(obs)
            val t1 = System.nanoTime()
            var inferOk = true
            val act = try { policy.infer(x93) } catch (e: Throwable) { inferOk = false; FloatArray(3) }
            lastInferMs = (System.nanoTime() - t1) / 1_000_000
            if (!inferOk) lastInferMs = -1L   // K18-REV-C: failure sentinel set AFTER timing so it reaches the perf log
            val searchActive = !estN.isNaN() && !seen && tssS >= FollowSupervisorV2.SEARCH_START_S
            searching = searchActive
            val out = supervisor.step(if (estN.isNaN()) 99f else range, zAgl, POLICY_PERIOD_MS / 1000f, if (searchActive) tssS else 0f)
            lastState = out.state
            var cmd4 = if (searchActive) {
                // Active 360° lost-target search: hover safely in place while yawing toward last-seen side
                // and sweeping gimbal up/down until OSNet re-locks on the target.
                VelCmd(0f, 0f, -out.vz, lastSeenDir * SEARCH_YAW_DEG_S)
            } else {
                // learned [vx,vy,yaw] + deterministic (vz, gimbal): down = -vz (VelCmd down-positive convention)
                FollowV2Policy.decode(act, -out.vz, act.getOrElse(2) { 0f })
            }
            // 3D detour / duck-under / parallax probe when blocked on real 3D voxel map
            if (!searchActive && voxels != null) {
                val dtr = detour.assist(cmd4, voxels, o.northM, o.eastM, headingRad, zAgl, range, seen)
                if (dtr != null) cmd4 = dtr.cmd
            }
            lastCmd = cmd4
            lastGimbalPitchDeg = out.gimbalActualDeg
            val g = link()
            if (lastSentGimbal.isNaN() || abs(out.gimbalActualDeg - lastSentGimbal) >= 1.0f) {
                if (g != null && g.setGimbalPitch(out.gimbalActualDeg)) lastSentGimbal = out.gimbalActualDeg
            }
            val logNow = (logTick++ % 20 == 0)
            if (logNow) {
                val sc = voxels?.let { StopShield.scale(lastCmd, it, o.northM, o.eastM, headingRad, zAgl, true) }
                    ?: StopShield.scale(lastCmd, occ, o.northM, o.eastM, headingRad, true)
                val maxProx = prox.maxOrNull() ?: 0f
                val voxStr = voxels?.let { ", vox ${it.occupiedCount}, dtr ${detour.lastAction}, cal ${if (calibrator?.lastCalibrated == true) "Y" else "N"}" } ?: ""
                val srchStr = if (searchActive) ", srch Y(g=${String.format(java.util.Locale.US, "%.0f", out.gimbalActualDeg)})" else ""
                onLog("v2 pipeline: occ pts ${occ.pointCount}, infer $lastInferMs ms, occ $lastOccMs ms, state ${out.state}, tss ${String.format(java.util.Locale.US, "%.1f", tssS)}, rng ${String.format(java.util.Locale.US, "%.1f", range)}m, maxP ${String.format(java.util.Locale.US, "%.2f", maxProx)}, rawFwd ${String.format(java.util.Locale.US, "%.2f", lastCmd.fwd)}, shFwd ${String.format(java.util.Locale.US, "%.2f", sc.cmd.fwd)}, clr ${String.format(java.util.Locale.US, "%.1f", sc.clearM)}m$voxStr$srchStr")
            }
        }
        // clone shield AFTER the policy command (card K-18): scale the planar velocity to stop_v(clear)
        val scaled = voxels?.let { StopShield.scale(lastCmd, it, o.northM, o.eastM, headingRad, zAgl, true) }
            ?: StopShield.scale(lastCmd, occ, o.northM, o.eastM, headingRad, true)
        return FollowV2Policy.sanitize(FollowV2Behavior.reclamp(scaled.cmd))
    }

    companion object {
        const val POLICY_PERIOD_MS = 250L          // the V2 DT contract (4 Hz)
        const val HFOV_DEG = 72.0                  // the app's camera constant (CameraMotion.fromRates default)
        const val GIVEUP_TSS_S = 20f               // 2.5s..20s = 17.5s active search (~455° @ 26 deg/s = >1 full 360° rev) before HOLD
        const val SEARCH_YAW_DEG_S = 26f           // gentle 360° scan (~13.8 s/rev, crisp for YOLOX + OSNet)
        const val FALLBACK_RANGE = 4.0f            // first-seen without a usable apparent-size range

        /** Final forward-only guarantee at the behaviour exit (belt-and-braces after the shield re-rotation). */
        fun reclamp(cmd: VelCmd): VelCmd = VelCmd(StopShield.hardForwardOnly(cmd.fwd), cmd.right, cmd.down, cmd.yawRate)
    }
}
