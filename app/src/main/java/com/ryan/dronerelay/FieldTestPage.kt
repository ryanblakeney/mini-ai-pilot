package com.ryan.dronerelay

import android.content.Context
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.media.AudioManager
import android.media.ToneGenerator
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.view.Gravity
import android.view.View
import android.widget.Button
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import java.io.File
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/** Vision/perception snapshot the Field Test engine reads every tick (built by MainActivity's host). */
data class VisionRates(
    val detFps: Float, val depthFps: Float, val detMs: Long, val depthMs: Long,
    val depthModelPresent: Boolean,
    val grid: FloatArray?,           // 15-cell relative-depth grid (ObstacleGrid layout), null = none
    val gridAgeMs: Long,             // age of the grid/obstacle sample
)

/**
 * Everything FieldTestPage may ask of the app (implemented by MainActivity, faked in the render test).
 * Kept narrow so the page owns its own state machine and the link stays MainActivity's single source of truth.
 */
interface FieldHost {
    fun linkPresent(): Boolean
    fun sink(): FieldCommandSink                                  // routed to the current FlightLink
    fun latestTelemetry(): Telemetry?
    fun videoAgeMs(): Long                                        // camera frame receive-age (rule 3 input)
    fun videoFrames(): Long                                       // cumulative camera frames/packets
    fun vision(): VisionRates
    fun gimbalCommand(deg: Float, done: (Boolean, String) -> Unit)
    fun followDesiredM(): Float
    fun t1GateFresh(): Boolean                                    // prefs: T1 passed < 10 min ago
    fun onT1Passed()                                              // prefs write (age-stamped)
    fun log(s: String)
    fun onDockStop()                                              // the dock STOP's original work (pilot/pcLink)
    fun recorderEvent(kind: String, info: String)
    fun navFly()
    fun navMap()
    fun forceDepth(on: Boolean) {}                                 // T3 shadow run needs depth inference without Engage
}

/** One test card's widgets (public so the render test can lay out and assert on them). */
class FieldCard(val root: LinearLayout, val titleTv: TextView, val preTv: TextView,
                val runBtn: Button, val progressTv: TextView, val resultTv: TextView)

/**
 * FIELD TEST page (MapPage pattern: FrameLayout chrome in the root stack, no new Activity, so the link never restarts).
 *
 * CONTROLLER-SAFE (HudZones): the top strip is INFORMATION ONLY; the first touchable element is the big red STOP,
 * pinned directly below the reserved grip strip (top edge at TOP_BLOCK_DP), full width, >= 96 dp. The RE-ARM button
 * (the spec lists it in the status strip) is rendered DIRECTLY BELOW STOP instead: a touch target cannot live in the
 * blocked top strip (HudRenderTest rule), and "next to the status" is the closest controller-safe spot.
 *
 * Four cards stacked in a ScrollView, one test at a time; T2/T3 RUN buttons stay disabled until T1 last-passed
 * (prefs age, re-pass after 10 min). T4 is a disabled placeholder (spec pending).
 *
 * The engine thread (50 ms) is the loop whose heartbeat the watchdog guards; a main-looper ticker evaluates the
 * watchdog too, so a dead engine thread is still caught. While Field Test is open the watchdog ALWAYS runs (rule 3).
 */
class FieldTestPage(private val ctx: Context, private val host: FieldHost) : FrameLayout(ctx) {
    companion object {
        const val T1_FRESH_MS = 10 * 60_000L          // T1 must re-pass if older than 10 minutes
        private const val T1_MAX_TELE_GAP_MS = 1000L  // "telemetry stream alive 5 s": no gap over 1 s
        private const val T1_VIDEO_FPS_MIN = 10f
        private const val STOP_DP = 96
    }

    private val dens = ctx.resources.displayMetrics.density
    private fun dp(v: Int) = Math.round(v * dens)
    private fun dcpf(v: Int) = v * dens

    // --- chrome (public for the render test) ---
    val topBar: LinearLayout                       // INFORMATION ONLY (nothing clickable inside)
    val stopBtn: Button                            // the first touchable element, below the grip strip
    val reArmBtn: Button                           // shown only when REVOKED (rule 1 re-arm)
    val cardScroll: ScrollView
    val cardT1: FieldCard; val cardT2: FieldCard; val cardT3: FieldCard; val cardT4: FieldCard
    val countdownTv: TextView                      // T3 countdown + T1 "BUMP A STICK NOW" prompt
    val statusRow1: TextView; val statusRow2: TextView

    private val guard: FieldGuard
    private val fieldLog = FieldLog(File(ctx.getExternalFilesDir(null), "fieldlog")) { s -> Diag.d("field", s) }

    // --- engine state ---
    @Volatile private var engineRun = false
    @Volatile private var pageOpen = false
    @Volatile private var heartbeatMs = 0L
    @Volatile private var wdLatched = false
    @Volatile private var activeTest: String? = null
    @Volatile private var abortReason: AbortReason? = null
    @Volatile private var phaseTag = "idle"
    @Volatile private var lastTele: Telemetry? = null
    @Volatile private var lastTeleMonoMs = 0L
    @Volatile private var pTracks: List<Track> = emptyList()
    @Volatile private var pTracksMs = 0L
    @Volatile private var pObstacle: ObstacleInfo? = null
    @Volatile private var promptOn = false
    private var videoFps = 0f
    private var framesPrev = 0L; private var fpsT0 = 0L
    private val main = Handler(Looper.getMainLooper())
    private var lastUiMs = 0L
    private var tone: ToneGenerator? = null

    // T3 perception pushes (MainActivity's engine callback → here)
    fun onTelemetry(t: Telemetry) { lastTele = t; lastTeleMonoMs = SystemClock.elapsedRealtime() }
    fun onSticks(lx: Float, ly: Float, rx: Float, ry: Float) { guard.onSticks(lx, ly, rx, ry) }
    fun onPerception(tracks: List<Track>, obstacle: ObstacleInfo?) { pTracks = tracks; pTracksMs = System.currentTimeMillis(); pObstacle = obstacle }

    init {
        setBackgroundColor(Color.BLACK)
        guard = FieldGuard(
            sink = object : FieldCommandSink {      // lazy: resolves the current link at send time
                override fun sendVel(cmd: VelCmd) = host.sink().sendVel(cmd)
                override fun enableControl(done: (Boolean, String) -> Unit) = host.sink().enableControl(done)
                override fun disableControl() = host.sink().disableControl()
                override fun log(s: String) = host.log(s)
            },
            onAbort = { reason, detail ->
                if (activeTest != null) abortReason = reason
                host.recorderEvent("field_abort", "$reason $detail")
                post { setResult(lastCardFor(reason), "ABORTED: $reason — $detail", Color.rgb(230, 60, 60)) }
            },
            nowMs = { SystemClock.elapsedRealtime() },
        )

        fun shade(v: TextView, size: Float, color: Int = Color.WHITE): TextView {
            v.textSize = size; v.setTextColor(color); v.setShadowLayer(3f, 0f, 1f, Color.argb(200, 0, 0, 0)); return v
        }
        val glass = { r: Int -> GradientDrawable().apply { cornerRadius = dcpf(r).toFloat(); setColor(Color.argb(255, 22, 24, 30)); setStroke(dp(1), Color.argb(60, 255, 255, 255)) } }
        fun flat(t: String, onClick: () -> Unit) = Button(ctx).apply {
            text = t; textSize = 13f; isAllCaps = false; setTextColor(Color.WHITE); minHeight = dp(48); minimumHeight = dp(48)
            typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD)
            background = GradientDrawable().apply { cornerRadius = dcpf(10); setColor(Color.argb(255, 40, 43, 50)); setStroke(dp(1), Color.argb(50, 255, 255, 255)) }
            setOnClickListener { onClick() }
        }

        val col = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL; layoutParams = LayoutParams(-1, -1) }

        // ---------- live status strip: read-only, top info zone (inside the grip strip: NOTHING clickable here) ----------
        topBar = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL; gravity = Gravity.CENTER_VERTICAL
            minimumHeight = dp(HudZones.TOP_BLOCK_DP)
            setPadding(dp(12), dp(2), dp(12), dp(2))
            background = GradientDrawable(GradientDrawable.Orientation.TOP_BOTTOM, intArrayOf(Color.argb(190, 0, 0, 0), Color.argb(0, 0, 0, 0)))
        }
        statusRow1 = shade(TextView(ctx), 12f).apply { text = "FIELD TEST   relay -- ms   video -- fps"; typeface = Typeface.MONOSPACE; maxLines = 1 }
        statusRow2 = shade(TextView(ctx), 11.5f, Color.rgb(190, 235, 190)).apply { text = "depth --   detect --   gimbal --°   batt --%   V.STICK DISARMED"; typeface = Typeface.MONOSPACE; maxLines = 1 }
        topBar.addView(statusRow1); topBar.addView(statusRow2)
        col.addView(topBar, LinearLayout.LayoutParams(-1, -2))

        // ---------- HARD SAFETY rule 2: BIG RED STOP — first touchable element, full width, >= 96 dp ----------
        stopBtn = Button(ctx).apply {
            text = "STOP / HOVER"; textSize = 24f; isAllCaps = false; letterSpacing = 0.14f
            setTextColor(Color.WHITE); typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD)
            background = GradientDrawable().apply { cornerRadius = dcpf(14); setColor(Color.rgb(205, 28, 28)); setStroke(dp(2), Color.argb(200, 255, 255, 255)) }
            setOnClickListener { onStopPressed() }
            contentDescription = "STOP: zero velocity now, abort the test, give the aircraft back to the remote"
        }
        col.addView(stopBtn, LinearLayout.LayoutParams(-1, dp(STOP_DP)).apply { setMargins(dp(10), dp(4), dp(10), dp(4)) })

        // HARD SAFETY rule 1: RE-ARM sits directly BELOW the status/stop block — a touch target may not sit in the
        // blocked top strip (controller-safe rule wins; the status line names the state and points here).
        reArmBtn = flat("RE-ARM  (revoked by RC override — press to arm again)") {
            if (guard.reArm()) { host.recorderEvent("field_rearm", "manual re-arm"); runCatching { performHapticFeedback(android.view.HapticFeedbackConstants.LONG_PRESS) } }
        }.apply { visibility = GONE; setTextColor(Color.rgb(255, 210, 120)) }
        col.addView(reArmBtn, LinearLayout.LayoutParams(-1, dp(56)).apply { setMargins(dp(56), 0, dp(56), dp(4)) })

        // ---------- the four test cards ----------
        cardT1 = card("T1: BENCH & RELAY CHECK", "PROPS OFF on the ground (FC sim bench), aircraft connected. ~15 s automated: telemetry 5 s, video ≥10 fps 5 s, vision FPS+latency, gimbal snap to −15°, virtual-stick arm/disarm handshake, RC-override live test (BUMP A STICK when prompted), log-dir writable. Gate: props OFF.") { onRun1() }
        cardT2 = card("T2: SURVEY & BRAKING CALIBRATION", "IN AIR: hand-flown to ~1.5 m AGL and hovering, >10 m clear ahead. ~30 s: hover drift 2 s, 360° yaw survey 11 s, hold 2 s, straight out 0.8 m/s for 2.5 s, full stop + hold 3 s. Measures command→response latency, hover std dev, achieved yaw rate, depth quality proxy, and fits stop(v)=react·v + v²/(2·a).") { onRun2() }
        cardT3 = card("T3: SHADOW-MODE PERSON APPROACH", "IN AIR: hover ~1.5 m, walker starts at 10 m. 10 s countdown (beeps) to walk to the mark, then 45 s with the FULL perception + FOLLOW planner + safety gate running but ZERO stick output (shadow mode: every tick's computed setpoint is logged, nothing is sent). PASS gate: detector lock ≥90%, depth-valid-at-person ≥80%, d_stop in 1.5–4.5 m.") { onRun3() }
        cardT4 = card("T4: OPEN-FIELD LIVE FOLLOW (low speed)", "spec pending")   // TODO(ryan-spec): one disabled RUN button, no logic — spec tail truncated in Ryan's message
        cardT4.runBtn.isEnabled = false; cardT4.runBtn.text = "RUN (spec pending)"

        cardScroll = ScrollView(ctx).apply { isFillViewport = false; addView(col2(cardT1, cardT2, cardT3, cardT4)) }
        col.addView(cardScroll, LinearLayout.LayoutParams(-1, 0, 1f))

        // ---------- bottom nav: back to the fly HUD or the map ----------
        val nav = LinearLayout(ctx).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER; setPadding(dp(8), dp(6), dp(8), dp(8)) }
        nav.addView(flat("← Fly") { host.navFly() }, LinearLayout.LayoutParams(0, dp(52), 1f).apply { setMargins(dp(4), 0, dp(4), 0) })
        nav.addView(flat("Map") { host.navMap() }, LinearLayout.LayoutParams(0, dp(52), 1f).apply { setMargins(dp(4), 0, dp(4), 0) })
        col.addView(nav)
        addView(col, LayoutParams(-1, -1))

        // ---------- countdown / prompt overlay (big, centre, display only) ----------
        countdownTv = TextView(ctx).apply {
            textSize = 64f; setTextColor(Color.WHITE); gravity = Gravity.CENTER
            typeface = Typeface.create(Typeface.DEFAULT_BOLD, Typeface.BOLD)
            setPadding(dp(20), dp(20), dp(20), dp(20))
            background = GradientDrawable().apply { cornerRadius = dcpf(20); setColor(Color.argb(200, 10, 12, 16)); setStroke(dp(2), Color.argb(120, 255, 255, 255)) }
            visibility = GONE
        }
        addView(countdownTv, LayoutParams(-2, -2, Gravity.CENTER))
    }

    private fun col2(vararg cards: FieldCard): LinearLayout = LinearLayout(ctx).apply {
        orientation = LinearLayout.VERTICAL; setPadding(dp(10), dp(2), dp(10), dp(10))
        for (c in cards) addView(c.root, LinearLayout.LayoutParams(-1, -2).apply { bottomMargin = dp(10) })
    }

    private fun card(title: String, precond: String, onRun: () -> Unit = {}): FieldCard {
        val glass = GradientDrawable().apply { cornerRadius = dcpf(12).toFloat(); setColor(Color.argb(255, 22, 24, 30)); setStroke(dp(1), Color.argb(70, 255, 255, 255)) }
        val root = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL; setPadding(dp(12), dp(10), dp(12), dp(10)); background = glass }
        val titleTv = TextView(ctx).apply { text = title; textSize = 15f; setTextColor(Color.WHITE); typeface = Typeface.DEFAULT_BOLD }
        val preTv = TextView(ctx).apply { text = precond; textSize = 10.5f; setTextColor(Color.rgb(170, 175, 185)); setPadding(0, dp(4), 0, dp(6)) }
        val runBtn = Button(ctx).apply {
            text = "RUN"; textSize = 15f; isAllCaps = false; setTextColor(Color.WHITE); minHeight = dp(52); minimumHeight = dp(52)
            typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD)
            background = GradientDrawable().apply { cornerRadius = dcpf(10); setColor(Color.argb(255, 24, 90, 60)); setStroke(dp(1), Color.argb(90, 255, 255, 255)) }
            setOnClickListener { onRun() }
        }
        val progressTv = TextView(ctx).apply { textSize = 11f; setTextColor(Color.rgb(140, 200, 255)); typeface = Typeface.MONOSPACE; setPadding(0, dp(6), 0, 0) }
        val resultTv = TextView(ctx).apply { textSize = 14f; setTextColor(Color.WHITE); typeface = Typeface.DEFAULT_BOLD; setPadding(0, dp(4), 0, 0) }
        root.addView(titleTv); root.addView(preTv)
        // CONTROLLER-SAFE: RUN stays clear of the upper side keep-out even when its card is scrolled into the
        // top half — insets push its edges past the 72 dp side block (10 col + 12 card + 56 margin = 78).
        root.addView(runBtn, LinearLayout.LayoutParams(-1, -2).apply { setMargins(dp(56), 0, dp(56), 0) })
        root.addView(progressTv); root.addView(resultTv)
        return FieldCard(root, titleTv, preTv, runBtn, progressTv, resultTv)
    }

    // ---------------------------------------------------------------- page lifecycle (called by MainActivity)

    fun onPageShown() {
        pageOpen = true
        heartbeatMs = SystemClock.elapsedRealtime()
        if (!engineRun) {
            engineRun = true
            Thread({ engineLoop() }, "field-engine").also { it.isDaemon = true }.start()
            main.post(watchdogTicker)
        }
        refreshRunEnabled()
    }

    fun onPageHidden() {
        pageOpen = false
        engineRun = false
        main.removeCallbacks(watchdogTicker)
        if (activeTest != null) { abortReason = AbortReason.MANUAL_STOP; guard.stopAll("left the Field Test page") }
        fieldLog.close()
        setPrompt(null)
    }

    /** The dock STOP / volume key route here too (rule 2 says STOP is wired to the existing dock STOP). */
    fun onStopPressed() {
        host.onDockStop()                                   // the Fly-HUD STOP's original work (pilot.stop / pcLink)
        guard.stopAll("STOP pressed (Field Test)")
    }

    /** External STOP (volume key etc.): abort the field session, but do not double-run the pilot stop. */
    fun onDockStop() { if (activeTest != null || guard.arm != ArmState.DISARMED) guard.stopAll("STOP (dock/volume)") }

    // ---------------------------------------------------------------- engine loop (heartbeat guarded by rule 3)

    private fun engineLoop() {
        framesPrev = host.videoFrames(); fpsT0 = System.currentTimeMillis()
        var lastCsvMs = 0L
        while (engineRun) {
            val t0 = System.currentTimeMillis()
            heartbeatMs = SystemClock.elapsedRealtime()
            try { evaluateWatchdog() } catch (_: Throwable) {}
            if (activeTest != null) {
                try { engineTestTick(SystemClock.elapsedRealtime()) } catch (e: Throwable) { host.log("field engine tick error: ${e.javaClass.simpleName}: ${e.message}") }
                if (t0 - lastCsvMs >= 200) { lastCsvMs = t0; writeCsvTick(t0) }
            }
            val frames = host.videoFrames()
            if (t0 - fpsT0 >= 1000) { videoFps = videoFps * 0.4f + (frames - framesPrev) * 1000f / (t0 - fpsT0).coerceAtLeast(1) * 0.6f; framesPrev = frames; fpsT0 = t0 }
            if (t0 - lastUiMs >= 250) { lastUiMs = t0; post { refreshStatusUi() } }
            val spent = System.currentTimeMillis() - t0
            try { Thread.sleep(maxOf(1L, 50L - spent)) } catch (_: InterruptedException) { return }
        }
        heartbeatMs = 0L   // an exiting engine thread must let the main-looper watchdog notice the heartbeat gap
    }

    private fun engineTestTick(now: Long) {
        // rule 3 + rule 4 checks running continuously while a test is active
        val t = lastTele
        val age = if (lastTeleMonoMs == 0L) null else now - lastTeleMonoMs
        guard.observeLink(age)?.let { guard.abortTest(it, "relay ping ${age}ms > ${guard.caps.rttAbortMs}ms twice") }
        guard.capsAbort(t)?.let { guard.abortTest(it, "agl=%.2f batt=%d%%".format(t?.altM ?: 0.0, t?.batteryPct ?: -1)) }
        guard.onFlightMode(t?.flightMode)
    }

    private fun evaluateWatchdog() {
        if (!pageOpen) return
        if (host.videoFrames() == 0L && !host.linkPresent()) { wdLatched = false; return }   // nothing streamed yet / no link: nothing to guard
        val now = SystemClock.elapsedRealtime()
        val trip = guard.watchdog(now, heartbeatMs, host.videoAgeMs())
        if (trip != null) {
            if (!wdLatched) {
                wdLatched = true
                host.recorderEvent("field_watchdog", trip.name)
                if (activeTest != null) guard.abortTest(trip, "heartbeat or video age exceeded the watchdog")
                else host.log("FIELD WATCHDOG: fired while idle (no active test) — heartbeat ${now - heartbeatMs}ms")
            }
        } else wdLatched = false
    }

    private val watchdogTicker = object : Runnable {
        override fun run() {
            if (!pageOpen) return
            try { evaluateWatchdog() } catch (_: Throwable) {}
            main.postDelayed(this, 200)
        }
    }

    // ---------------------------------------------------------------- status strip + card gating

    private fun refreshStatusUi() {
        val t = lastTele
        val now = SystemClock.elapsedRealtime()
        val relay = if (lastTeleMonoMs == 0L) null else now - lastTeleMonoMs
        val v = host.vision()
        statusRow1.text = "FIELD TEST   relay ${relay?.toString() ?: "--"} ms   video %.0f fps".format(videoFps)
        val gs = when (guard.arm) { ArmState.DISARMED -> "DISARMED"; ArmState.ARMED -> "ARMED"; ArmState.REVOKED -> "REVOKED" }
        statusRow2.text = "depth %.1f   detect %.1f   gimbal ${"%.0f".format(t?.gimbalPitch ?: Double.NaN)}°   batt ${t?.batteryPct?.toString() ?: "--"}%   V.STICK $gs"
        reArmBtn.visibility = if (guard.arm == ArmState.REVOKED) VISIBLE else GONE
        refreshRunEnabled()
    }

    private fun refreshRunEnabled() {
        val free = activeTest == null
        cardT1.runBtn.isEnabled = free
        // T2/T3 gate: T1 must have last-passed, fresh (≤ 10 min, prefs age-stamped)
        val gate = host.t1GateFresh()
        cardT2.runBtn.isEnabled = free && gate
        cardT3.runBtn.isEnabled = free && gate
        cardT4.runBtn.isEnabled = false
        if (!gate && free) cardT2.runBtn.text = "RUN (T1 required)"; if (!gate && free) cardT3.runBtn.text = "RUN (T1 required)"
        if (gate && free) { cardT2.runBtn.text = "RUN"; cardT3.runBtn.text = "RUN" }
    }

    private fun setResult(card: FieldCard?, text: String, color: Int) {
        if (card == null) return
        card.resultTv.text = text; card.resultTv.setTextColor(color)
    }

    private fun setProgress(card: FieldCard?, text: String) { if (card != null) card.progressTv.text = text }

    private fun lastCardFor(reason: AbortReason): FieldCard? = when (activeTest) { "T1" -> cardT1; "T2" -> cardT2; "T3" -> cardT3; else -> null }

    private fun setPrompt(big: String?) = post {
        if (big == null) { countdownTv.visibility = GONE; promptOn = false }
        else { countdownTv.text = big; countdownTv.visibility = VISIBLE; promptOn = true }
    }

    // ---------------------------------------------------------------- test runner infrastructure

    private fun startTest(name: String, card: FieldCard, body: () -> Unit): Boolean {
        if (activeTest != null) { host.log("field: ${activeTest} is already running — one test at a time"); return false }
        if (name != "T1" && !host.t1GateFresh()) { host.log("field: $name locked until T1 last-passes (≤ 10 min old)"); return false }
        if (!host.linkPresent()) { setResult(card, "FAIL: no aircraft link", Color.rgb(230, 60, 60)); return false }
        activeTest = name; abortReason = null; phaseTag = "start"
        setResult(card, "RUNNING…", Color.rgb(140, 200, 255))
        fieldLog.start(name)
        val worker = Thread({
            try { body() } catch (e: Throwable) { abortReason = AbortReason.COMMAND_REFUSED; host.log("field $name crashed: ${e.javaClass.simpleName}: ${e.message}") }
            finally { finishTest(name, card) }
        }, "field-$name").also { it.isDaemon = true }
        worker.start()
        post { refreshRunEnabled() }
        return true
    }

    private fun finishTest(name: String, card: FieldCard) {
        guard.endCommand()
        if (guard.shadow) { guard.shadow = false; host.forceDepth(false) }
        if (guard.arm == ArmState.ARMED) guard.disarm()
        gateReasons = null; t3Flags = ""
        val aborted = abortReason
        val summary = lastSummary
        fieldLog.finish("""{"test":"$name","t_ms":${System.currentTimeMillis()},"aborted":"${aborted?.name ?: ""}","summary":$summary}""")
        activeTest = null; phaseTag = "idle"
        setPrompt(null)
        post { refreshRunEnabled() }
    }

    @Volatile private var lastSummary = "{}"
    private fun aborted(): AbortReason? = abortReason
    private fun sleepChunk(totalMs: Long, card: FieldCard, phase: String): Boolean {
        val t0 = System.currentTimeMillis()
        while (System.currentTimeMillis() - t0 < totalMs) {
            if (aborted() != null) return false
            phaseTag = phase
            val left = totalMs - (System.currentTimeMillis() - t0)
            post { setProgress(card, "$phase … ${(left / 1000f)} s left") }
            try { Thread.sleep(50) } catch (_: InterruptedException) { return false }
        }
        return aborted() == null
    }

    private fun tele(): Telemetry? = lastTele
    private fun groundSpeed(t: Telemetry?): Double = if (t == null) 0.0 else hypot(t.velN, t.velE)

    // ---------------------------------------------------------------- T1: bench & relay check (props off, ground)

    private fun onRun1() = startTest("T1", cardT1) {
        val c = cardT1
        val rows = linkedMapOf("TELE" to "", "VIDEO" to "", "VISION" to "", "GIMBAL" to "", "VSTICK" to "", "RC_LIVE" to "", "LOGDIR" to "")
        fun row(id: String, ok: Boolean, value: String) {
            rows[id] = (if (ok) "PASS" else "FAIL") + " " + value
            post { setProgress(c, rows.values.joinToString("\n")) }
            fieldLog.line("event,${rows[id]}")
        }
        // 1) telemetry stream alive 5 s (no gap > 1 s)
        run {
            val t0 = System.currentTimeMillis(); var lastMs = tele()?.tMs ?: 0L; var maxGap = 0L; var n = 0
            while (System.currentTimeMillis() - t0 < 5000) {
                if (aborted() != null) return@startTest
                val t = tele()
                if (t != null && t.tMs != lastMs) { maxGap = maxOf(maxGap, t.tMs - lastMs); lastMs = t.tMs; n++ }
                if (tele() == null || System.currentTimeMillis() - lastMs > T1_MAX_TELE_GAP_MS) { maxGap = maxOf(maxGap, System.currentTimeMillis() - lastMs); if (maxGap > T1_MAX_TELE_GAP_MS * 2) break }
                Thread.sleep(50)
            }
            row("TELE", n >= 5 && maxGap <= T1_MAX_TELE_GAP_MS, "$n samples, max gap ${maxGap}ms")
        }
        // 2) video stream FPS >= 10 sustained 5 s (1 s windows, min of them)
        run {
            var minFps = Float.MAX_VALUE; val t0 = System.currentTimeMillis()
            var wFrames = host.videoFrames(); var wMs = t0
            while (System.currentTimeMillis() - t0 < 5000) {
                if (aborted() != null) return@startTest
                if (System.currentTimeMillis() - wMs >= 1000) {
                    val f = host.videoFrames()
                    minFps = minOf(minFps, (f - wFrames) * 1000f / (System.currentTimeMillis() - wMs))
                    wFrames = f; wMs = System.currentTimeMillis()
                }
                Thread.sleep(50)
            }
            if (minFps == Float.MAX_VALUE) minFps = 0f
            row("VIDEO", minFps >= T1_VIDEO_FPS_MIN, "min %.0f fps over 5 s".format(minFps))
        }
        // 3) depth + detector inference FPS and latency stats (recorded to the CSV + banner)
        run {
            val v = host.vision()
            row("VISION", v.detFps > 0f && v.depthModelPresent, "det %.1f fps/%d ms · depth ${if (v.depthModelPresent) "%.1f fps/%d ms".format(v.depthFps, v.depthMs) else "NO MODEL"}".format(v.detFps, v.detMs))
        }
        // 4) gimbal snap to −15° and readback within 2° (rule 5)
        run {
            val okCmd = booleanArrayOf(false); var cmdMs = 0L
            host.gimbalCommand(guard.caps.gimbalTargetDeg) { ok, _ -> okCmd[0] = ok; cmdMs = System.currentTimeMillis() }
            while (cmdMs == 0L) Thread.sleep(20)
            if (!okCmd[0]) { row("GIMBAL", false, "command refused"); guard.abortTest(AbortReason.GIMBAL_VERIFY, "gimbal command refused") }
            else {
                var check = FieldGuard.GimbalCheck.PENDING; var deg = Double.NaN
                while (check == FieldGuard.GimbalCheck.PENDING) {
                    if (aborted() != null) return@startTest
                    deg = tele()?.gimbalPitch ?: Double.NaN
                    check = guard.gimbalCheck(cmdMs, System.currentTimeMillis(), deg)
                    Thread.sleep(100)
                }
                row("GIMBAL", check == FieldGuard.GimbalCheck.PASS, "readback %.1f° (target ${guard.caps.gimbalTargetDeg}° ±${guard.caps.gimbalTolDeg}°)".format(deg))
                if (check == FieldGuard.GimbalCheck.FAIL) guard.abortTest(AbortReason.GIMBAL_VERIFY, "gimbal readback ${"%.1f".format(deg)}° not verified in ${guard.caps.gimbalVerifyMs}ms")
            }
        }
        // 5) virtual-stick arm/disarm handshake: arm, ONE 100 ms zero-stick, release (FC-sim/bench context)
        run {
            val ok = armAndWait()
            if (ok) {
                guard.beginCommand()
                val r = guard.gateSend(VelCmd.ZERO)
                Thread.sleep(100)
                val sentOk = r.sent != null
                guard.endCommand(); guard.disarm()
                row("VSTICK", sentOk, if (sentOk) "arm + 100 ms zero-stick + release ok" else "sendStick refused (virtual stick gated — FC sim off?)")
                vstickOk = sentOk
            } else { row("VSTICK", false, "enableControl failed / no link"); vstickOk = false }
        }
        // 6) RC override live test: BUMP A STICK NOW for 5 s — PASS iff the revocation fired
        run {
            if (!vstickOk) { row("RC_LIVE", false, "skipped: virtual stick did not arm"); return@run }
            armAndWait()
            guard.beginCommand()
            setPrompt("BUMP A STICK NOW")
            host.log("field T1: BUMP A STICK NOW (5 s window)")
            var revoked = false
            val t0 = System.currentTimeMillis()
            while (System.currentTimeMillis() - t0 < 5000) {
                if (guard.arm == ArmState.REVOKED) { revoked = true; break }
                if (aborted() != null) break
                Thread.sleep(50)
            }
            setPrompt(if (revoked) "RC_OVERRIDDEN\npress RE-ARM" else null)
            if (!revoked) guard.endCommand()   // revoked already released everything (rule 1 latch)
            row("RC_LIVE", revoked, if (revoked) "revocation observed → RC_OVERRIDDEN, RE-ARM required" else "no stick bump observed in 5 s")
        }
        // 7) log-dir writable (the CSV header file is the probe)
        run {
            val f = File(ctx.getExternalFilesDir(null), "fieldlog")
            val probe = runCatching { val p = File(f, "probe.txt"); p.writeText("ok"); p.delete(); true }.getOrDefault(false)
            row("LOGDIR", probe && f.isDirectory, f.absolutePath + if (probe) " writable" else " NOT writable")
        }
        val passRows = rows.values.count { it.startsWith("PASS") }
        val allPass = passRows == rows.size && aborted() == null
        lastSummary = """{"rows":${rows.size},"pass":$passRows,"rows_detail":"${rows.entries.joinToString(";") { "${it.key}=${it.value}" }}"}"""
        val ab = aborted()
        post {
            setResult(c, if (ab != null) "ABORTED: ${ab.name}" else if (allPass) "PASS — ${passRows}/${rows.size} checks" else "FAIL — ${passRows}/${rows.size} checks",
                if (allPass && ab == null) Color.rgb(60, 220, 100) else Color.rgb(235, 70, 70))
            if (allPass && ab == null) host.onT1Passed()
        }
    }
    private var vstickOk = false

    /** armControl's callback is async (SDK executor) — block up to 5 s for the verdict (bench handshake is fast). */
    private fun armAndWait(): Boolean {
        val latch = java.util.concurrent.CountDownLatch(1)
        var ok = false
        guard.armControl { a, _ -> ok = a; latch.countDown() }
        return runCatching { latch.await(5, java.util.concurrent.TimeUnit.SECONDS) }.getOrDefault(false) && ok
    }

    // ---------------------------------------------------------------- T2: survey & braking calibration (in air)

    private fun onRun2() = startTest("T2", cardT2) {
        val c = cardT2
        if (!gimbalSnapOrAbort(c)) return@startTest
        if (!armAndWait()) { post { setResult(c, "FAIL: arm refused", Color.rgb(235, 70, 70)) }; return@startTest }
        guard.beginCommand()
        val measured = HashMap<String, Double>()
        // (a) hold 2 s — hover drift std dev
        val holdSamples = ArrayList<Triple<Double, Double, Long>>()
        if (!legMs(2000, c, "T2·HOLD1") { val t = tele(); if (t != null) holdSamples.add(Triple(t.lat, t.lon, t.tMs)) }) return@startTest
        measured["HOLD1"] = 2.0
        val posStdM = hoverStdDev(holdSamples)
        // (b) 360° survey at 0.5 rad/s for 11 s
        val yawRates = ArrayList<Double>(); var surveyMinVfps = Float.MAX_VALUE
        var prevYaw: Double? = null; var winStart = 0L; var winYaw0 = 0.0
        var framesAtSurveyStart = host.videoFrames(); var surveyT0 = System.currentTimeMillis()
        var depthValidSum = 0; var depthFrames = 0
        if (!legMs(11000, c, "T2·SURVEY") {
            guard.gateSend(VelCmd(0f, 0f, 0f, FieldTestLogic.SURVEY_YAW_RATE_DEG_S))
            val t = tele()
            if (t != null) {
                val now = t.tMs
                if (prevYaw == null) { winStart = now; winYaw0 = t.yaw } else {
                    if (now - winStart >= 500) {
                        var d = t.yaw - winYaw0; d -= 360.0 * Math.round(d / 360.0)
                        yawRates.add(abs(d) * 1000.0 / (now - winStart))
                        winStart = now; winYaw0 = t.yaw
                    }
                }
                if (prevYaw == null) prevYaw = t.yaw
            }
            if (System.currentTimeMillis() - surveyT0 >= 1000) {
                val fps = (host.videoFrames() - framesAtSurveyStart) * 1000f / (System.currentTimeMillis() - surveyT0)
                surveyMinVfps = minOf(surveyMinVfps, fps); framesAtSurveyStart = host.videoFrames(); surveyT0 = System.currentTimeMillis()
            }
            val v = host.vision()
            v.grid?.let { g -> depthFrames++; depthValidSum += g.count { it > 0.001f && it < 0.999f } }
        }) return@startTest
        measured["SURVEY"] = 11.0
        val avgYawRate = if (yawRates.isEmpty()) 0.0 else yawRates.average()
        if (surveyMinVfps == Float.MAX_VALUE) surveyMinVfps = videoFps
        val depthPx = if (depthFrames == 0) 0.0 else depthValidSum.toDouble() / depthFrames
        // (c) hold 2 s
        if (!legMs(2000, c, "T2·HOLD2") { guard.gateSend(VelCmd.ZERO) }) return@startTest
        measured["HOLD2"] = 2.0
        // (d) straight forward 0.8 m/s for 2.5 s — command→response latency
        var responseMs: Long? = null
        val legStart = System.currentTimeMillis()
        if (!legMs(2500, c, "T2·FWD") {
            guard.gateSend(VelCmd(FieldTestLogic.T2_FWD_MPS, 0f, 0f, 0f))
            if (responseMs == null && groundSpeed(tele()) >= 0.5 * FieldTestLogic.T2_FWD_MPS) responseMs = System.currentTimeMillis() - legStart
        }) return@startTest
        measured["FWD"] = 2.5
        // (e) full stop + hold 3 s — velocity decay curve for the brake fit
        val v0 = groundSpeed(tele()).toFloat()
        val stopSamples = ArrayList<Pair<Long, Float>>()
        val stopT0 = System.currentTimeMillis()
        if (!legMs(3200, c, "T2·STOPOUT") {
            guard.gateSend(VelCmd.ZERO)
            stopSamples.add(System.currentTimeMillis() - stopT0 to groundSpeed(tele()).toFloat())
        }) return@startTest
        measured["STOPOUT"] = 3.0
        guard.endCommand(); guard.disarm()
        val fit = FieldTestLogic.fitBrake(stopSamples, v0)
        val stopReached = stopSamples.firstOrNull { it.second < FieldTestLogic.T2_STOP_SPEED_MPS }?.let { it.first / 1000.0 }
        val legsOk = FieldTestLogic.t2LegsOk(measured)
        val pass = FieldTestLogic.t2Pass(legsOk, stopReached) && aborted() == null
        lastSummary = """{"pos_std_m":%.3f,"yaw_rate_avg":%.2f,"yaw_cmd":%.2f,"survey_min_vfps":%.1f,"depth_valid_px":%.1f,"response_ms":${responseMs ?: -1},
            "reaction_s":${fit?.reactionS?.formatOrNaN() ?: "null"},"decel_m_s2":${fit?.decelMps2?.formatOrNaN() ?: "null"},"stop_dist_m":${fit?.stopDistM?.formatOrNaN() ?: "null"},
            "t90_s":${fit?.t90S?.formatOrNaN() ?: "null"},"peak_decel":${fit?.peakDecelMps2?.formatOrNaN() ?: "null"},"stop_reach_s":${stopReached?.formatOrNaN() ?: "null"}}""".format(
            posStdM, avgYawRate, FieldTestLogic.SURVEY_YAW_RATE_DEG_S.toDouble(), surveyMinVfps, depthPx)
        post {
            val fitTxt = if (fit != null) "CAL: reaction %.2f s · decel %.2f m/s² · dist %.2f m · t90 %.2f s · peak %.1f m/s²".format(fit.reactionS, fit.decelMps2, fit.stopDistM, fit.t90S, fit.peakDecelMps2) else "CAL: no decay captured"
            setProgress(c, "hover std %.1f cm · yaw %.1f°/s (cmd %.1f) · survey min %.0f fps · depth px %.1f/15 · resp ${responseMs ?: "-"}ms\n$fitTxt".format(posStdM * 100, avgYawRate, FieldTestLogic.SURVEY_YAW_RATE_DEG_S, surveyMinVfps, depthPx))
            setResult(c, (if (pass) "PASS" else "FAIL") + (if (aborted() != null) " — ABORTED ${aborted()!!.name}" else " — stop(v)=%.2f·v + v²/(2·%.2f)".format(fit?.reactionS ?: Double.NaN, fit?.decelMps2 ?: Double.NaN)),
                if (pass) Color.rgb(60, 220, 100) else Color.rgb(235, 70, 70))
        }
    }

    private fun Double.formatOrNaN(): String = if (isNaN()) "null" else "%.3f".format(this)

    /** Convert lat/lon drift samples to metres (flat-earth) and return the combined position std dev. */
    private fun hoverStdDev(samples: List<Triple<Double, Double, Long>>): Double {
        if (samples.size < 3) return Double.NaN
        val lat0 = samples.first().first; val lon0 = samples.first().second
        val ns = samples.map { (it.first - lat0) * 111_320.0 }
        val es = samples.map { (it.second - lon0) * 111_320.0 * cos(Math.toRadians(lat0)) }
        fun std(xs: List<Double>): Double { val m = xs.average(); return Math.sqrt(xs.sumOf { (it - m) * (it - m) } / xs.size) }
        return hypot(std(ns), std(es))
    }

    private fun legMs(ms: Long, card: FieldCard, phase: String, tick: () -> Unit): Boolean {
        val t0 = System.currentTimeMillis()
        while (System.currentTimeMillis() - t0 < ms) {
            if (aborted() != null) return false
            phaseTag = phase
            tick()
            val left = ms - (System.currentTimeMillis() - t0)
            post { setProgress(card, "$phase … %.1f s left".format(left / 1000f)) }
            try { Thread.sleep(40) } catch (_: InterruptedException) { return false }
        }
        return aborted() == null
    }

    /** HARD SAFETY rule 5: every in-air test starts with the gimbal snap + 2 s verification. */
    private fun gimbalSnapOrAbort(card: FieldCard): Boolean {
        phaseTag = "GIMBAL"
        var cmdOk = false; var cmdMs = 0L
        host.gimbalCommand(guard.caps.gimbalTargetDeg) { ok, m -> cmdOk = ok && true; cmdMs = System.currentTimeMillis(); if (!ok) host.log("field gimbal command failed: $m") }
        while (cmdMs == 0L) { if (aborted() != null) return false; Thread.sleep(20) }
        if (!cmdOk) { guard.abortTest(AbortReason.GIMBAL_VERIFY, "gimbal command refused"); return false }
        var check = FieldGuard.GimbalCheck.PENDING
        while (check == FieldGuard.GimbalCheck.PENDING) {
            if (aborted() != null) return false
            check = guard.gimbalCheck(cmdMs, System.currentTimeMillis(), tele()?.gimbalPitch)
            Thread.sleep(100)
        }
        if (check == FieldGuard.GimbalCheck.FAIL) { guard.abortTest(AbortReason.GIMBAL_VERIFY, "gimbal not verified at ${guard.caps.gimbalTargetDeg}° in ${guard.caps.gimbalVerifyMs} ms"); return false }
        return true
    }

    // ---------------------------------------------------------------- T3: shadow-mode person approach

    private fun onRun3() = startTest("T3", cardT3) {
        val c = cardT3
        // 10 s countdown: audible beep + big visible number so Ryan can walk to the 10 m mark
        for (i in 10 downTo 1) {
            if (aborted() != null) return@startTest
            setPrompt("$i")
            runCatching { (tone ?: ToneGenerator(AudioManager.STREAM_NOTIFICATION, 90).also { tone = it }).startTone(ToneGenerator.TONE_PROP_BEEP, 120) }
            if (!sleepChunk(1000, c, "T3·COUNTDOWN")) return@startTest
        }
        setPrompt(null)
        if (!gimbalSnapOrAbort(c)) return@startTest
        guard.shadow = true          // SHADOW MODE: planner computes every tick, the guard sends NOTHING
        host.forceDepth(true)        // shadow run needs the depth model hot without Engage
        val follow = FollowBehavior(desiredM = { host.followDesiredM() })
        val gate = SafetyLayer(SafetyConfig(maxHoriz = guard.caps.maxHorizMps, maxYaw = 40f, batteryRthPct = guard.caps.minBatteryPct))
        var ticks = 0; var lockTicks = 0; var depthTicks = 0
        var dStop: Double? = null
        val t0 = System.currentTimeMillis()
        while (System.currentTimeMillis() - t0 < 45000) {
            if (aborted() != null) break
            phaseTag = "T3·SHADOW"
            ticks++
            val now = System.currentTimeMillis()
            val t = tele()
            val tracks = pTracks
            // lock = a person track is being presented by the tracker this tick
            val person = tracks.filter { it.cls == 0 }.maxByOrNull { it.box.h }
            if (person != null) lockTicks++
            val v = host.vision()
            val grid = v.grid
            val depthFresh = v.gridAgeMs < SafetyConfig.OBSTACLE_MAX_AGE_MS && grid != null
            // depth-valid-at-person: grid cell under the person's box centre is a live (non-saturated) value,
            // plus a usable range sample (grid is RELATIVE; apparent-size range stands in for metric depth —
            // TODO(ryan-spec): swap in true metric depth-at-bbox when the scale pipeline lands).
            var dPerson = Double.NaN
            var clearFwd = Double.NaN
            if (person != null && t != null) {
                dPerson = if (person.rangeM.isNaN()) Double.NaN else person.rangeM.toDouble()
                if (depthFresh) {
                    val col = (person.box.cx * 5).toInt().coerceIn(0, 4)
                    val cell = grid!![(1 * 5) + col]                 // flight band, centre row
                    val valid = cell > 0.001f && cell < 0.999f
                    clearFwd = 1.0 - grid[1 * 5 + 2].toDouble()      // centre-column clearance proxy (relative, 0..1)
                    if (valid && !dPerson.isNaN()) depthTicks++
                }
            }
            val ob = pObstacle
            val obs = Observation(t, now, person, ob, 0f, 0f, t?.yaw?.toFloat() ?: 0f, tracks)
            val proposed = follow.step(obs)                              // the FOLLOW planner runs for real …
            val sr = gate.filter(proposed, SafetyInput(now, now, t?.tMs ?: 0L, (t?.altM ?: 0.0).toFloat(), 0f, 0f,
                t?.yaw?.toFloat() ?: 0f, t?.batteryPct ?: 100, ob, false))  // … the safety gate too …
            gateReasons = if (sr.reasons.isEmpty() && sr.action == SafetyAction.NONE) "CLEAR" else (sr.reasons + sr.action.name).joinToString(";")
            // … and the guard logs the setpoint but sends NOTHING (shadow). gateSend(shadow) is a no-op on the wire.
            guard.gateSend(proposed)
            val wouldStop = (sr.action != SafetyAction.NONE) || (proposed.horiz > 0.15f && sr.cmd.horiz < 0.05f)
            if (wouldStop && dStop == null && !dPerson.isNaN()) dStop = dPerson
            // extras the spec asks to log per tick (person pixel, d_person, clear_fwd, would_stop) ride in `flags`
            t3Flags = "px=${"%.3f,%.3f".format(person?.box?.cx ?: -1f, person?.box?.cy ?: -1f)};d=%.2f;cf=%.2f;ws=%d;lock=%d".format(dPerson, clearFwd, if (wouldStop) 1 else 0, if (person != null) 1 else 0)
            post { setProgress(c, "SHADOW %.0f s · lock %.0f%% · d ${if (dPerson.isNaN()) "--" else "%.1f m".format(dPerson)} · stop@${dStop?.let { "%.1f m".format(it) } ?: "-"}".format((now - t0) / 1000f)) }
            try { Thread.sleep(50) } catch (_: InterruptedException) { break }
        }
        guard.shadow = false
        val verdict = FieldTestLogic.t3Evaluate(ticks, lockTicks, depthTicks, dStop)
        lastSummary = """{"ticks":${ticks},"lock_frac":%.3f,"depth_frac":%.3f,"d_stop_m":${dStop?.formatOrNaN() ?: "null"},"verdict":"${verdict.result}"}""".format(verdict.lockFrac, verdict.depthFrac)
        post {
            val head = when (verdict.result) { FieldTestLogic.T3Result.PASS -> "PASS"; FieldTestLogic.T3Result.WARN -> "WARN"; FieldTestLogic.T3Result.FAIL -> "FAIL" }
            val stopTxt = if (dStop != null) "d_stop = %.1f m".format(dStop) else "d_stop = n/a (never would-have-stopped)"
            setResult(c, "$head — $stopTxt · lock %.0f%% · depth %.0f%%\n${verdict.reasons.joinToString("; ")}".format(verdict.lockFrac * 100, verdict.depthFrac * 100),
                when (verdict.result) { FieldTestLogic.T3Result.PASS -> Color.rgb(60, 220, 100); FieldTestLogic.T3Result.WARN -> Color.rgb(255, 196, 0); else -> Color.rgb(235, 70, 70) })
        }
    }
    @Volatile private var t3Flags = ""

    private fun writeCsvTick(now: Long) {
        val t = lastTele
        val v = host.vision()
        val cmd = if (guard.shadow) guard.lastShadow else guard.lastSent
        val ageMs = if (lastTeleMonoMs == 0L) null else SystemClock.elapsedRealtime() - lastTeleMonoMs
        // body-frame measured velocity from the NED telemetry + heading
        var bx = 0.0; var by = 0.0
        if (t != null) {
            val h = Math.toRadians(t.yaw)
            bx = t.velN * cos(h) + t.velE * sin(h)
            by = -t.velN * sin(h) + t.velE * cos(h)
        }
        fieldLog.tick(
            tMs = now, phase = phaseTag, battery = t?.batteryPct ?: -1, rttMs = ageMs,
            videoFps = videoFps, depthFps = v.depthFps, detectFps = v.detFps,
            gimbalDeg = t?.gimbalPitch ?: 0.0,
            vxCmd = cmd.fwd, vyCmd = cmd.right, yawCmd = cmd.yawRate,
            vxMeas = bx.toFloat(), vyMeas = by.toFloat(),
            aglM = t?.altM ?: 0.0, lat = t?.lat ?: 0.0, lon = t?.lon ?: 0.0,
            gate = if (activeTest == "T3") (gateReasons ?: "CLEAR") else "",
            flags = (if (activeTest == "T3") t3Flags else "") + if (wdLatched) ";wd" else "",
        )
    }
    @Volatile private var gateReasons: String? = null
}
