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
    @Volatile var lastGuardReasons: List<String> = emptyList()   // drift-guard trace (separate: lastReasons stays safety-only)
    var driftGuardEnabled = true                 // Option D residual drift-guard (K-16 duty; DriftGuard.kt)
    var subjectMaskEnabled = true                // ENV-2-R2: mask the tracked subject's pixels out of the metric depth before OccMap backprojection (SubjectMask.kt)
    var boundary: BoundaryMap = NoBoundary       // K-18 wires the real OccMap/stop_v here
    // ---- K-18 v2 pipeline + kill switch ----
    @Volatile var behaviorV2: FollowV2Behavior? = null   // the V2 follower used in Mode.POLICY when armed (PolicyBehavior stays as the legacy v1 fallback)
    @Volatile var killStopPressed = false                // external kill trigger (stop button wired to the kill path; STOP itself always stops anyway)
    @Volatile private var lastFrameMs = 0L               // newest vision frame delivery (kill switch: frame age)
    @Volatile private var rcMaxAbs = 0f                  // newest remote-stick max deflection (kill switch: RC takeover)
    @Volatile private var rcMs = 0L                      // when rcMaxAbs was set (stale readings fall back to 0)
    private val killCfg = KillConfig()
    fun noteFrameMs(tMs: Long) { if (tMs > lastFrameMs) lastFrameMs = tMs }
    fun noteRc(lx: Float, ly: Float, rx: Float, ry: Float) { rcMaxAbs = maxOf(kotlin.math.abs(lx), kotlin.math.abs(ly), kotlin.math.abs(rx), kotlin.math.abs(ry)); rcMs = System.currentTimeMillis() }
    /** K-18 arm point: install the v2 stack (OccMap boundary + behaviour + fresh policy). Pilot thread or UI thread before engage. */
    fun armV2Pipeline(beh: FollowV2Behavior, occ: OccMap) { boundary = occ; behaviorV2 = beh }
    private var lastGuardLogMs = 0L
    @Volatile var lastCmd = VelCmd.ZERO; private set
    @Volatile var lastProposed = VelCmd.ZERO; private set
    @Volatile var tele: Telemetry? = null
    @Volatile private var rthRequested = false   // latch: app commanded goHome; covers the window where telemetry hasn't yet flipped goingHome=true
    @Volatile private var rthCancelIssuedMs = 0L   // short suppression so two stop paths for ONE physical event (e.g. RC takeover firing both the kill switch and onSticks) cannot fire two cancels
    @Volatile var rthCancelWarning: String? = null; private set   // last RTH-cancel failure (HUD warning; cleared on a fresh attempt/engage/successful cancel — never by a stop() that did nothing)
    @Volatile private var tracks: List<Track> = emptyList()
    @Volatile private var obstacle: ObstacleInfo? = null
    private var thread: Thread? = null
    @Volatile private var run = false
    private var follow = FollowBehavior({ followFt / Range.FT })
    private val policyReFinder = PreEngageReFinder()   // K-21: appearance re-lock while in Mode.POLICY (stops infinite 360 spin on track-ID drop)
    @Volatile private var route: RouteBehavior? = null   // NAV1: active plan in ROUTE mode, null when none loaded
    private var homeLat = 0.0; private var homeLon = 0.0; private var homeKnown = false
    private val main = Handler(Looper.getMainLooper())
    var recorder: Recorder? = null

    val engaged get() = mode != Mode.MANUAL

    /** Runtime geofence change (7b uses this): rebuilds the safety layer with a new max radius. */
    fun setFenceM(m: Float) { val v = m.coerceIn(5f, 200f); fenceM = v; safety = SafetyLayer(safety.cfg.copy(maxRadiusM = v)) }

    /** K-21: cap max horizontal speed at runtime (e.g. 0.7 m/s on real-flight unlock). */
    fun setMaxHorizMps(mps: Float) { safety = SafetyLayer(safety.cfg.copy(maxHoriz = mps.coerceIn(0.3f, 2.0f))) }

    /** A tap-pick counts as a lock: the class auto-pick must never overwrite it. */
    fun noteTargetPicked() { everLocked = true; follow.resetIdentity(); policyReFinder.identity.reset() }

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
                safety.reset(); roster.reset(); seenKeys.clear(); rosterEntries = emptyList(); setMode(Mode.HOLD)
                rthRequested = false; rthCancelWarning = null; rthCancelIssuedMs = 0L   // a new session must never inherit a stale duplicate-cancel suppression window (a STOP right after re-engage would be swallowed as "already in flight")
                if (lastFrameMs == 0L) lastFrameMs = System.currentTimeMillis()   // kill switch: seed before startLoop() so the first tick cannot race on "never had a frame"
                startLoop(); onLog("ENGAGED (hover under app control). Remote sticks may be ignored until STOP.")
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
        route = RouteBehavior.forPlan(plan, homeLat, homeLon, onLog)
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
        if (m == Mode.FOLLOW) follow = FollowBehavior({ followFt / Range.FT })
        if (m == Mode.POLICY) {
            val v2 = behaviorV2
            if (v2 != null && !v2.available) {
                onLog("POLICY refused: v2 policy not available (model failed to load) — staying in $mode"); return
            }
            if (v2 != null) {
                safety.clampPrevForwardNonNegative()
                v2.onEngage(System.currentTimeMillis())   // episode start: zero-pad the frame stack, reset supervisor/map
            } else {
                val p = policy; val t = tele
                if (p == null || !p.available) { onLog("policy not available"); return }
                if (t != null) { val (n, e) = Geo.northEast(homeLat, homeLon, t.lat, t.lon); p.setHold(n, e, t.altM.toFloat()) }
            }
        }
        if (m == Mode.ROUTE && route == null) { onLog("no route loaded"); return }
        mode = m; onLog("mode -> $m"); recorder?.event("mode", m.name); post()
    }

    /**
     * STOP: zero command, give the aircraft back to the remote's sticks. Always works, from any thread.
     * cancelRth=false is for the automatic paths and any caller that chains goHome/land right after: silently
     * aborting an FC-initiated low-battery RTH is dangerous, and an async cancel racing in AFTER the chained
     * goHome/land would abort the new command.
     */
    fun stop(reason: String, cancelRth: Boolean = true) {
        val was = mode
        mode = Mode.MANUAL; run = false; route = null; routeIndex = -1
        val l = link
        // Safety (2026-12-01): an explicit STOP cancels any active DJI RTH climb so the pilot has 100% manual descent
        // control; the rthRequested latch covers the window where telemetry hasn't yet flipped goingHome=true.
        if (cancelRth && (rthRequested || tele?.goingHome == true)) issueRthCancel()
        try { l?.sendVel(VelCmd.ZERO) } catch (_: Throwable) {}
        try { l?.disableControl() } catch (_: Throwable) {}
        safety.reset(); lastCmd = VelCmd.ZERO
        if (was != Mode.MANUAL) onLog("STOP: $reason -> remote sticks have the aircraft")
        recorder?.event("stop", reason); post()
    }

    /**
     * Issue the actual DJI RTH cancel: the rthCancelIssuedMs window folds duplicate fires for ONE physical event
     * into a single cancel (logged, never silent). A duplicate stop() must NOT clear a live failure warning —
     * the warning is only cleared by a fresh attempt (here), engage(), or a successful cancel.
     * The latch is cleared only by a SUCCESSFUL cancel (or engage): after a refused, thrown, or link-less
     * cancel it stays set on purpose so a later STOP retries.
     */
    private fun issueRthCancel() {
        if (System.currentTimeMillis() - rthCancelIssuedMs <= 1500) { onLog("RTH cancel already in flight — duplicate ignored"); return }
        val l = link ?: run { rthCancelWarning = "no link"; onLog("RTH CANCEL FAILED (no link) — aircraft may STILL be climbing, take the sticks now"); return }
        rthCancelIssuedMs = System.currentTimeMillis()
        rthCancelWarning = null   // a fresh attempt replaces the previous failure warning
        try { l.cancelGoHome { ok, msg -> val m = msg.ifBlank { "cancel refused" }; if (ok) { rthRequested = false; rthCancelWarning = null; onLog("RTH cancelled") } else { rthCancelWarning = m; onLog("RTH CANCEL FAILED ($m) — aircraft may STILL be climbing, take the sticks now") } } } catch (e: Throwable) { val m = e.message?.takeIf { it.isNotBlank() } ?: "exception"; rthCancelWarning = m; onLog("RTH CANCEL FAILED (exception: $m) — aircraft may STILL be climbing, take the sticks now") }
    }

    /** HUD Cancel-return button: Pilot-owned manual cancel (same suppression as stop()). */
    fun cancelReturnHome() { issueRthCancel() }

    fun returnHome() {
        val l = link ?: run { onLog("return-to-home FAILED: no link"); return }
        stop("return to home", cancelRth = false)
        rthRequested = true
        l.goHome { ok, msg -> if (!ok) rthRequested = false; onLog(if (ok) "return-to-home started" else "return-to-home FAILED: $msg") }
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
                try { tick(t0) } catch (e: Throwable) { onLog("pilot error: ${e.message}"); stop("pilot error", cancelRth = false) }
                val dt = System.currentTimeMillis() - t0
                try { Thread.sleep(maxOf(1L, 50L - dt)) } catch (_: InterruptedException) {}
            }
        }, "pilot").also { it.isDaemon = true; it.start() }
    }

    private fun tick(now: Long) {
        val t = tele; val l = link; val s = safety
        if (l == null || t == null) { stop("no link/telemetry", cancelRth = false); return }
        // K-18 kill switch: BEFORE any behaviour runs, while engaged (card: on reason -> stop("kill-switch: ...")).
        // Frame age counts from the last vision delivery only once a frame has ever arrived; RC readings older
        // than 1 s are forgotten (some aircraft never emit stick telemetry at all — SimLink keeps it 0).
        if (engaged) {
            val frameAge = if (lastFrameMs == 0L) 0L else now - lastFrameMs
            val rc = if (now - rcMs > 1000) 0f else rcMaxAbs
            val kill = KillSwitch.evaluate(now, frameAge, t.batteryPct, rc, killStopPressed, killCfg)
            if (kill != null) { stop("kill-switch: $kill", cancelRth = KillSwitch.isPilotIntent(kill)); return }
        }
        val (n, e) = if (homeKnown) Geo.northEast(homeLat, homeLon, t.lat, t.lon) else Pair(0f, 0f)
        val heading = t.yaw.toFloat()
        // choose the followed track: class auto-pick runs ONCE (first ever match), never again — after a loss the behaviour searches and
        // re-locks by appearance, so a different bystander must never be grabbed as "the target".
        var target: Track? = tracks.firstOrNull { it.id == targetId }
        if (mode == Mode.POLICY) {
            val rf = policyReFinder.observe(tracks, targetId)
            if (rf != null) {
                targetId = rf
                target = tracks.firstOrNull { it.id == rf }
                recorder?.event("relock", "track $rf ${policyReFinder.identity.lastReport}")
                onLog("re-locked onto the same person (policy): ${policyReFinder.identity.lastReport}")
            } else if (target == null) {
                val rep = policyReFinder.identity.lastReport
                if (rep.isNotEmpty() && rep != lastIdReport && now - lastIdReportMs >= 1000) {
                    lastIdReport = rep; lastIdReportMs = now; onLog("re-id (policy): $rep")
                }
            }
        }
        if (target != null) everLocked = true
        if (target == null && targetClassWanted >= 0 && !everLocked && mode == Mode.FOLLOW) {
            target = tracks.filter { it.cls == targetClassWanted }.maxByOrNull { it.box.h * (1.2f - kotlin.math.abs(it.box.cx - 0.5f)) }
            if (target != null) { targetId = target.id; everLocked = true }
        }
        val ob = obstacle
        if (mode == Mode.SCAN) updateRoster(heading, now)
        val obs = Observation(t, now, target, ob, n, e, heading, tracks)
        val beh: Behavior = when (mode) { Mode.FOLLOW -> follow; Mode.SCAN -> ScanBehavior; Mode.POLICY -> behaviorV2 ?: policy ?: HoldBehavior; Mode.ROUTE -> route ?: HoldBehavior; else -> HoldBehavior }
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
                if (r.finishedLand) {
                    onLog("route complete -> landing"); stop("route complete", cancelRth = false)
                    link?.land { ok, msg -> onLog(if (ok) "landing started" else "land FAILED: $msg") }
                } else { onLog("route complete -> hover"); setMode(Mode.HOLD) }
                return
            }
        }
        if (beh.finished) { onLog("target lost too long -> hover"); targetId = -1; targetClassWanted = -1; setMode(Mode.HOLD); cmd = VelCmd.ZERO }
        if (avoid) cmd = AvoidModifier.apply(cmd, ob, now, s.cfg)
        lastProposed = cmd
        // drift-guard (safety > guard > policy: the guard rewrites the PROPOSAL; safety.filter below stays the last word
        // and can still only reduce/refuse). Stateless P-control on the FC-leaked residual, see DriftGuard.kt (K-16).
        var guardReasons: List<String> = emptyList()
        if (driftGuardEnabled && mode != Mode.MANUAL) {
            val g = DriftGuard.correct(cmd, t, n, e, boundary)
            cmd = g.cmd; lastGuardReasons = g.reasons
            if (g.reasons.isNotEmpty()) {
                guardReasons = g.reasons
                if (now - lastGuardLogMs >= 1000) { lastGuardLogMs = now; onLog("drift-guard: ${g.reasons.joinToString()}") }   // rate-limit like the re-id line
            }
        }
        // In Mode.POLICY (v2), StopShield + OccMap + DriftGuard own 3D obstacle braking; bypass the legacy
        // relative-normalized SafetyLayer obstacleStop (which normalizes open-yard grass to 1.0 and false-brakes).
        val safetyOb = if (mode == Mode.POLICY && behaviorV2 != null) null else ob
        val res = s.filter(cmd, SafetyInput(now, now, t.tMs, t.altM.toFloat(), n, e, heading, t.batteryPct, safetyOb, homeKnown))
        lastReasons = res.reasons; lastCmd = res.cmd
        when (res.action) {
            // Safety (2026-12-01): NEVER auto-trigger DJI RTH on low battery — RTH climbs straight up into tree canopy
            // and fights manual descent. Release virtual stick cleanly so the pilot hovers & lands manually.
            SafetyAction.RTH, SafetyAction.HOVER -> { val why = res.reasons.joinToString(); val suffix = (if (res.action == SafetyAction.RTH) " (NO auto-RTH; fly & land manually)" else "") + if (t.goingHome) " — aircraft is STILL on return-to-home; press STOP to cancel it" else ""; onLog("SAFETY: $why -> releasing control" + suffix); stop(why, cancelRth = false); return }
            SafetyAction.NONE -> {}
        }
        if (!l.sendVel(res.cmd)) { stop("link refused command", cancelRth = false); return }
        recorder?.command(now, mode.name, cmd, res.cmd, res.reasons + guardReasons)
    }
}
