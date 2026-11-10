package com.ryan.dronerelay

import android.os.Handler
import android.os.Looper

enum class Mode { MANUAL, HOLD, FOLLOW, POLICY }

/**
 * The supervisor. Perception + a behaviour propose; the safety layer disposes; the link sends. Runs at 20 Hz while engaged.
 * MANUAL = the app sends nothing and the remote's sticks fly the aircraft. STOP always returns to MANUAL and releases virtual stick.
 */
class Pilot(private val onLog: (String) -> Unit, private val onChange: () -> Unit) {
    var link: FlightLink? = null
    var safety = SafetyLayer(); private set   // var: setFenceM can re-shape the geofence at runtime
    var policy: PolicyBehavior? = null
    @Volatile var mode = Mode.MANUAL; private set
    @Volatile var avoid = false
    @Volatile var followFt = 15f                   // follow distance the owner chose, in feet
    @Volatile var targetId = -1
    @Volatile var targetClassWanted = -1          // follow "the nearest person" etc.
    private var everLocked = false                // once a target has been picked/locked this follow session, class auto-pick is OFF (no wrong-person grabs)
    @Volatile var lastReasons: List<String> = emptyList(); private set
    @Volatile var lastCmd = VelCmd.ZERO; private set
    @Volatile var lastProposed = VelCmd.ZERO; private set
    @Volatile var tele: Telemetry? = null
    @Volatile private var tracks: List<Track> = emptyList()
    @Volatile private var obstacle: ObstacleInfo? = null
    private var thread: Thread? = null
    @Volatile private var run = false
    private var follow = FollowBehavior({ followFt / Range.FT })
    private var homeLat = 0.0; private var homeLon = 0.0; private var homeKnown = false
    private val main = Handler(Looper.getMainLooper())
    var recorder: Recorder? = null

    val engaged get() = mode != Mode.MANUAL

    /** Runtime geofence change (7b uses this): rebuilds the safety layer with a new max radius. */
    fun setFenceM(m: Float) { safety = SafetyLayer(SafetyConfig(maxRadiusM = m)) }

    /** A tap-pick counts as a lock: the class auto-pick must never overwrite it. */
    fun noteTargetPicked() { everLocked = true }

    /** 'Follow <class>' pressed: allow the nearest match to pick once, then lock it in. */
    fun resetFollowTargetSelection() { targetId = -1; everLocked = false }

    fun onPerception(t: List<Track>, o: ObstacleInfo?) { tracks = t; obstacle = o }

    /** Take command: virtual stick on, hover. */
    fun engage(done: (Boolean, String) -> Unit) {
        val l = link ?: return done(false, "not connected")
        val t = tele ?: return done(false, "no telemetry yet")
        l.enableControl { ok, msg ->
            if (ok) {
                homeLat = if (t.homeSet) t.homeLat else t.lat; homeLon = if (t.homeSet) t.homeLon else t.lon; homeKnown = t.lat != 0.0
                safety.reset(); setMode(Mode.HOLD); startLoop(); onLog("ENGAGED (hover under app control). Remote sticks may be ignored until STOP.")
            }
            done(ok, msg)
        }
    }

    fun setMode(m: Mode) {
        if (m == mode) return
        if (m == Mode.FOLLOW) follow = FollowBehavior({ followFt / Range.FT })
        if (m == Mode.POLICY) {
            val p = policy; val t = tele
            if (p == null || !p.available) { onLog("policy not available"); return }
            if (t != null) { val (n, e) = Geo.northEast(homeLat, homeLon, t.lat, t.lon); p.setHold(n, e, t.altM.toFloat()) }
        }
        mode = m; onLog("mode -> $m"); recorder?.event("mode", m.name); post()
    }

    /** STOP: zero command, give the aircraft back to the remote's sticks. Always works, from any thread. */
    fun stop(reason: String) {
        val was = mode
        mode = Mode.MANUAL; run = false
        val l = link
        try { l?.sendVel(VelCmd.ZERO) } catch (_: Throwable) {}
        try { l?.disableControl() } catch (_: Throwable) {}
        safety.reset(); lastCmd = VelCmd.ZERO
        if (was != Mode.MANUAL) onLog("STOP: $reason -> remote sticks have the aircraft")
        recorder?.event("stop", reason); post()
    }

    fun returnHome() {
        stop("return to home")
        link?.goHome { ok, msg -> onLog(if (ok) "return-to-home started" else "return-to-home FAILED: $msg") }
        recorder?.event("rth", "")
    }

    private fun post() { main.post(onChange) }

    private fun startLoop() {
        if (run) return
        run = true
        thread = Thread({
            while (run) {
                val t0 = System.currentTimeMillis()
                try { tick(t0) } catch (e: Throwable) { onLog("pilot error: ${e.message}"); stop("pilot error") }
                val dt = System.currentTimeMillis() - t0
                try { Thread.sleep(maxOf(1L, 50L - dt)) } catch (_: InterruptedException) {}
            }
        }, "pilot").also { it.isDaemon = true; it.start() }
    }

    private fun tick(now: Long) {
        val t = tele; val l = link
        if (l == null || t == null) { stop("no link/telemetry"); return }
        val (n, e) = if (homeKnown) Geo.northEast(homeLat, homeLon, t.lat, t.lon) else Pair(0f, 0f)
        val heading = t.yaw.toFloat()
        // choose the followed track: class auto-pick runs ONCE (first ever match), never again — after a loss the behaviour searches and
        // re-locks by appearance, so a different bystander must never be grabbed as "the target".
        var target: Track? = tracks.firstOrNull { it.id == targetId }
        if (target != null) everLocked = true
        if (target == null && targetClassWanted >= 0 && !everLocked && mode == Mode.FOLLOW) {
            target = tracks.filter { it.cls == targetClassWanted }.maxByOrNull { it.box.h * (1.2f - kotlin.math.abs(it.box.cx - 0.5f)) }
            if (target != null) { targetId = target.id; everLocked = true }
        }
        val ob = obstacle
        val obs = Observation(t, now, target, ob, n, e, heading, tracks)
        val beh: Behavior = when (mode) { Mode.FOLLOW -> follow; Mode.POLICY -> policy ?: HoldBehavior; else -> HoldBehavior }
        var cmd = beh.step(obs)
        val rl = (beh as? FollowBehavior)?.consumeReLock()
        if (rl != null) { targetId = rl; recorder?.event("relock", "track $rl"); onLog("re-locked onto the same person (track $rl)") }
        if (beh.finished) { onLog("target lost too long -> hover"); targetId = -1; targetClassWanted = -1; setMode(Mode.HOLD); cmd = VelCmd.ZERO }
        if (avoid) cmd = AvoidModifier.apply(cmd, ob, now, safety.cfg)
        lastProposed = cmd
        val res = safety.filter(cmd, SafetyInput(now, now, t.tMs, t.altM.toFloat(), n, e, heading, t.batteryPct, ob, homeKnown))
        lastReasons = res.reasons; lastCmd = res.cmd
        when (res.action) {
            SafetyAction.RTH -> { onLog("SAFETY: ${res.reasons.joinToString()} -> return to home"); returnHome(); return }
            SafetyAction.HOVER -> { onLog("SAFETY: ${res.reasons.joinToString()} -> releasing control"); stop(res.reasons.joinToString()); return }
            SafetyAction.NONE -> {}
        }
        if (!l.sendVel(res.cmd)) { stop("link refused command"); return }
        recorder?.command(now, mode.name, cmd, res.cmd, res.reasons)
    }
}
