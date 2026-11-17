package com.ryan.dronerelay

import android.os.Handler
import android.os.Looper
import java.util.Locale

enum class Mode { MANUAL, HOLD, FOLLOW, POLICY, SCAN, ROUTE }

/**
 * The supervisor. Perception + a behaviour propose; the safety layer disposes; the link sends. Runs at 20 Hz while engaged.
 * MANUAL = the app sends nothing and the remote's sticks fly the aircraft. STOP always returns to MANUAL and releases virtual stick.
 */
class Pilot(private val onLog: (String) -> Unit, private val onChange: () -> Unit) {
    var link: FlightLink? = null
    @Volatile var safety = SafetyLayer(); private set   // var: setFenceM can re-shape the geofence at runtime
    var policy: PolicyBehavior? = null
    @Volatile var mode = Mode.MANUAL; private set
    @Volatile var avoid = false
    @Volatile var followFt = 15f                   // follow distance the owner chose, in feet
    @Volatile var targetId = -1
    @Volatile var targetClassWanted = -1          // follow "the nearest person" etc.
    @Volatile var fenceM = 40f; private set       // current geofence radius shown by the fence UI (7b)
    val roster = ScanRoster()                     // 7b "who is here" memory (SCAN mode)
    @Volatile var rosterEntries: List<ScanRoster.PersonEntry> = emptyList(); private set
    private val seenKeys = HashSet<Int>()         // roster keys already logged this sweep
    @Volatile private var everLocked = false                // once a target has been picked/locked this follow session, class auto-pick is OFF (no wrong-person grabs)
    @Volatile var lastReasons: List<String> = emptyList(); private set
    @Volatile var lastCmd = VelCmd.ZERO; private set
    @Volatile var lastProposed = VelCmd.ZERO; private set
    @Volatile var tele: Telemetry? = null
    @Volatile private var tracks: List<Track> = emptyList()
    @Volatile private var obstacle: ObstacleInfo? = null
    private var thread: Thread? = null
    @Volatile private var run = false
    private var follow = FollowBehavior({ followFt / Range.FT })
    @Volatile private var route: RouteBehavior? = null   // NAV1: active plan in ROUTE mode, null when none loaded
    private var homeLat = 0.0; private var homeLon = 0.0; private var homeKnown = false
    private val main = Handler(Looper.getMainLooper())
    var recorder: Recorder? = null
    /** NS-N0 field build: the REAL-flight gate (null in sim/unit tests). STOP always closes it; route end closes it; no app landing / RTH while it is armed. */
    @Volatile var realGate: RealFlightGate? = null
    /** 0.13.18-field: fired (pilot thread) when a REAL route finished and control was released -> MainActivity posts a notification. */
    @Volatile var onRealRouteDone: (() -> Unit)? = null
    /** 0.13.23-field: the RELATIVE obstacle guard for REAL autopilot flight. Default OFF (see [ObstacleGuard]); the simulator is unaffected. */
    @Volatile var realObstacleGuard = ObstacleGuard.DEFAULT_REAL
    /** 0.13.18-field real autopilot speed profile (null = legacy sim/bench caps from [fenceM] SafetyConfig). */
    @Volatile var profile: FlightProfile? = null; private set

    /** Real autopilot: apply a speed profile NOW (SafetyLayer config swapped without a jolt, route speeds, real caps). No horizontal fence. */
    fun applyProfile(p: FlightProfile) {
        profile = p
        safety.cfg = p.safetyConfig(maxRadiusM = NO_FENCE_M)
        route?.profile = p
        realGate?.profile = p
        onLog("autopilot profile -> ${p.label}")
    }
    companion object { const val NO_FENCE_M = 1.0e9f }

    val engaged get() = mode != Mode.MANUAL

    /** Runtime geofence change (7b uses this): rebuilds the safety layer with a new max radius. */
    fun setFenceM(m: Float) { val v = m.coerceIn(5f, 200f); fenceM = v; safety = SafetyLayer(profile?.safetyConfig(NO_FENCE_M) ?: SafetyConfig(maxRadiusM = v)) }   // real autopilot: profile caps, no fence

    /** A tap-pick counts as a lock: the class auto-pick must never overwrite it. */
    fun noteTargetPicked() { everLocked = true; follow.resetIdentity() }

    /** 'Follow <class>' pressed: allow the nearest match to pick once, then lock it in. */
    fun resetFollowTargetSelection() { targetId = -1; everLocked = false; follow.resetIdentity() }

    fun onPerception(t: List<Track>, o: ObstacleInfo?) { tracks = t; obstacle = o }
    private var lastIdReport = ""; private var lastIdReportMs = 0L

    /** Take command: virtual stick on, hover. */
    fun engage(done: (Boolean, String) -> Unit) {
        val l = link ?: return done(false, "not connected")
        val t = tele ?: return done(false, "no telemetry yet")
        l.enableControl { ok, msg ->
            if (ok) {
                homeLat = if (t.homeSet) t.homeLat else t.lat; homeLon = if (t.homeSet) t.homeLon else t.lon; homeKnown = t.lat != 0.0
                safety.reset(); roster.reset(); seenKeys.clear(); rosterEntries = emptyList(); setMode(Mode.HOLD); startLoop(); onLog("ENGAGED (hover under app control). Remote sticks may be ignored until STOP.")
            }
            done(ok, msg)
        }
    }

    /** Fly a plan (NAV1). Must already be engaged (hovering): the plan replaces the hover hold. UI thread. */
    fun startRoute(plan: RoutePlan, onDone: (Boolean, String) -> Unit) {
        if (!engaged) return onDone(false, "engage first")
        if (tele == null) return onDone(false, "no telemetry yet")
        if (!homeKnown) return onDone(false, "home not set")
        if (plan.waypoints.isEmpty()) return onDone(false, "plan is empty")
        val rg = realGate
        if (rg != null && rg.armed) {
            val bad = rg.planProblems(plan.waypoints.map { WpCheck(it.lat, it.lon, it.heightM, it.type == WaypointType.LANDING) })
            if (bad.isNotEmpty()) { onLog("REAL FLIGHT: route refused - " + bad.joinToString("; ")); return onDone(false, "real flight: " + bad.first()) }
        }
        route = RouteBehavior.forPlan(plan, homeLat, homeLon, onLog).also { it.profile = profile }
        setMode(Mode.ROUTE)
        routeIndex = 0
        onDone(true, "route active")
    }

    /** ROUTE controls (UI thread; the behaviour fields are volatile, read on the pilot tick). */
    fun routePause() { if (mode == Mode.ROUTE) route?.pause() }
    fun routeResume() { if (mode == Mode.ROUTE) route?.resume() }
    fun routeSkip() { if (mode == Mode.ROUTE) route?.skip() }

    /** NAV1 C: live progress for the map page (maintained on the pilot tick; -1 when no route). */
    @Volatile var routeIndex: Int = -1; private set
    val routePaused get() = mode == Mode.ROUTE && route?.paused == true
    val routeDwelling get() = mode == Mode.ROUTE && route?.phase == RouteBehavior.Phase.DWELL

    fun setMode(m: Mode) {
        if (m == mode) return
        // field build: a REAL aircraft only hovers or flies a waypoint route under app control (no follow / scan / learned policy yet)
        if (realGate?.armed == true && (m == Mode.FOLLOW || m == Mode.POLICY || m == Mode.SCAN)) { onLog("REAL FLIGHT: mode $m refused (only Hold and Route are allowed on the real aircraft)"); return }
        if (m == Mode.FOLLOW) follow = FollowBehavior({ followFt / Range.FT })
        if (m == Mode.POLICY) {
            val p = policy; val t = tele
            if (p == null || !p.available) { onLog("policy not available"); return }
            if (t != null) { val (n, e) = Geo.northEast(homeLat, homeLon, t.lat, t.lon); p.setHold(n, e, t.altM.toFloat()) }
        }
        if (m == Mode.ROUTE && route == null) { onLog("no route loaded"); return }
        mode = m; onLog("mode -> $m"); recorder?.event("mode", m.name); post()
    }

    /** STOP: zero command, give the aircraft back to the remote's sticks. Always works, from any thread. */
    fun stop(reason: String) {
        val was = mode
        mode = Mode.MANUAL; run = false; route = null; routeIndex = -1
        val wasReal = realGate?.armed == true
        realGate?.disarm("STOP: $reason")          // every STOP closes the real gate; arming again is a fresh two-step
        val l = link
        try { l?.sendVel(VelCmd.ZERO) } catch (_: Throwable) {}
        try { l?.disableControl() } catch (_: Throwable) {}
        safety.reset(); lastCmd = VelCmd.ZERO
        if (profile != null) { profile = null; safety = SafetyLayer(SafetyConfig(maxRadiusM = fenceM)) }   // back to the sim/bench caps + fence
        if (was != Mode.MANUAL || wasReal) onLog("STOP: $reason -> remote sticks have the aircraft" + if (wasReal) " (REAL FLIGHT disarmed)" else "")
        recorder?.event("stop", reason); post()
    }

    fun returnHome() {
        stop("return to home")
        link?.goHome { ok, msg -> onLog(if (ok) "return-to-home started" else "return-to-home FAILED: $msg") }
        recorder?.event("rth", "")
    }

    private fun post() { main.post(onChange) }

    /** 7b: fold this tick's person tracks into the roster; first sighting of a person -> log + recorder event. */
    private fun updateRoster(headingDeg: Float, now: Long) {
        val es = roster.update(tracks.filter { it.cls == 0 }, headingDeg, now)
        for (e in es) if (seenKeys.add(e.key)) {
            onLog("scan: person ${String.format(Locale.US, "%.0f", e.bearingDeg)}° ${if (e.rangeM.isNaN()) "?" else String.format(Locale.US, "%.1f m", e.rangeM)}")
            recorder?.event("scan", "person ${String.format(Locale.US, "%.0f", e.bearingDeg)} deg ${if (e.rangeM.isNaN()) "?" else String.format(Locale.US, "%.1f", e.rangeM)} m")
        }
        rosterEntries = es
    }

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
        val t = tele; val l = link; val s = safety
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
        val realArmed = realGate?.armed == true
        val ob = ObstacleGuard.effective(obstacle, realArmed, realObstacleGuard)   // null in real flight unless the guard is switched ON
        if (mode == Mode.SCAN) updateRoster(heading, now)
        val obs = Observation(t, now, target, ob, n, e, heading, tracks)
        val beh: Behavior = when (mode) { Mode.FOLLOW -> follow; Mode.SCAN -> ScanBehavior; Mode.POLICY -> policy ?: HoldBehavior; Mode.ROUTE -> route ?: HoldBehavior; else -> HoldBehavior }
        var cmd = beh.step(obs)
        val rl = (beh as? FollowBehavior)?.consumeReLock()
        if (rl != null) { targetId = rl; recorder?.event("relock", "track $rl ${follow.identity.lastReport}"); onLog("re-locked onto the same person: ${follow.identity.lastReport}") }
        // live trace of the identity decision while searching (1 line/s, only when it changes) so a field test shows real scores
        if (mode == Mode.FOLLOW && follow.phase != FollowBehavior.Phase.CHASING && rl == null) {
            val rep = follow.identity.lastReport
            if (rep.isNotEmpty() && rep != lastIdReport && now - lastIdReportMs >= 1000) { lastIdReport = rep; lastIdReportMs = now; onLog("re-id: $rep") }
        }
        if (mode == Mode.ROUTE) {
            val r = route
            if (r != null) routeIndex = r.waypointIndex
            if (r != null && r.finished) {
                route = null; routeIndex = -1
                if (realGate?.armed == true) {
                    // REAL aircraft: never land from the app. Release the stick (the aircraft hovers on its own GPS hold); Ryan lands by remote.
                    onLog("route complete -> REAL FLIGHT released: aircraft hovers, fly it down by remote"); stop("route complete (real flight)")
                    try { onRealRouteDone?.invoke() } catch (_: Throwable) {}
                } else if (r.finishedLand) {
                    onLog("route complete -> landing"); stop("route complete")
                    link?.land { ok, msg -> onLog(if (ok) "landing started" else "land FAILED: $msg") }
                } else { onLog("route complete -> hover"); setMode(Mode.HOLD) }
                return
            }
        }
        if (beh.finished) { onLog("target lost too long -> hover"); targetId = -1; targetClassWanted = -1; setMode(Mode.HOLD); cmd = VelCmd.ZERO }
        if (ObstacleGuard.avoidActive(avoid, realArmed, realObstacleGuard)) cmd = AvoidModifier.apply(cmd, ob, now, s.cfg)
        lastProposed = cmd
        val res = s.filter(cmd, SafetyInput(now, now, t.tMs, t.altM.toFloat(), n, e, heading, t.batteryPct, ob, homeKnown))
        lastReasons = res.reasons; lastCmd = res.cmd
        when (res.action) {
            SafetyAction.RTH -> {
                if (realGate?.armed == true) { onLog("SAFETY: ${res.reasons.joinToString()} -> REAL FLIGHT released (no app RTH: use the remote)"); stop(res.reasons.joinToString()); return }
                onLog("SAFETY: ${res.reasons.joinToString()} -> return to home"); returnHome(); return
            }
            SafetyAction.HOVER -> { onLog("SAFETY: ${res.reasons.joinToString()} -> releasing control"); stop(res.reasons.joinToString()); return }
            SafetyAction.NONE -> {}
        }
        if (!l.sendVel(res.cmd)) { stop("link refused command"); return }
        recorder?.command(now, mode.name, cmd, res.cmd, res.reasons)
    }
}
