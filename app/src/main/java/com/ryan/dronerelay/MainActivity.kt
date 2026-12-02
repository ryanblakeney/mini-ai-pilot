package com.ryan.dronerelay

import android.Manifest
import android.app.AlertDialog
import android.graphics.Bitmap
import android.graphics.Color
import android.graphics.SurfaceTexture
import android.os.Bundle
import android.view.KeyEvent
import android.view.TextureView
import android.view.View
import android.view.WindowManager
import android.widget.*
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import java.text.SimpleDateFormat
import java.util.*
import kotlin.math.sqrt

/**
 * Drone Relay: connection, live video with detections, and the flight controls.
 * Safety design: STOP (on screen, or either volume key) always works, releases the aircraft back to the remote's sticks, and the
 * app also stops if it leaves the screen, loses telemetry, or sees the remote's sticks move. Nothing flies until ENGAGE is confirmed.
 * Two layouts: the DJI Fly-style full-screen HUD (default) and the legacy scrollable screen (pref layout=legacy).
 */
private const val DEFAULT_SIM_HOST = "100.121.140.22"   // Yoga laptop on Tailscale (phone-only firewall rule for :9930)

class MainActivity : AppCompatActivity() {
    private lateinit var statusTv: TextView
    private var telemTv: TextView? = null
    private var visionTv: TextView? = null
    private var logTv: TextView? = null
    private lateinit var tex: TextureView
    private var simHost: EditText? = null
    /** Laptop simulator address: whatever was typed last (remembered), default = the Yoga's Tailscale IP. */
    private fun simHostNow(): String = simHost?.text?.toString()?.trim()?.ifEmpty { null } ?: prefs.getString("simHost", DEFAULT_SIM_HOST) ?: DEFAULT_SIM_HOST
    private lateinit var simImg: ImageView
    private lateinit var overlay: Overlay
    private lateinit var rthBtn: Button
    private lateinit var engageBtn: Button
    private lateinit var avoidBtn: Button
    private lateinit var recBtn: Button
    private lateinit var boxesBtn: Button
    private lateinit var trackBtn: Button
    private lateinit var distTv: TextView
    private lateinit var fenceTv: TextView
    private var hud: FlyHud? = null
    private var tac: TacticalHud? = null      // live tactical HUD over the video (fly layout only)
    private var mapPage: MapPage? = null
    private var showingMap = false
    private var lastMapMs = 0L
    // FIELD TEST (page in the same root stack — no new Activity, the link never restarts)
    private var fieldPage: FieldTestPage? = null
    private var showingField = false
    // LLM-0 "Ask the drone (beta)": same root-stack page pattern; display-only, never a flight-control client.
    private var askPage: AskPage? = null
    private var showingAsk = false
    @Volatile private var llmWantFrame = false                 // true while the Ask page is open: only then is a frame copy made
    @Volatile private var llmFrame: Bitmap? = null             // copy of the newest preview frame (never a reused previewBmps slot)
    @Volatile private var simFrameCount = 0L
    @Volatile private var lastSimFrameWallMs = 0L
    @Volatile private var fieldDepthForce = false   // FIELD TEST T3 shadow run needs depth inference without Engage
    /** Route the user is editing/flies (NAV1 C wires it). Kept here so the map page can draw it. */
    var navPlan: RoutePlan? = null
    private val useFlyLayout get() = prefs.getString("layout", "fly") != "legacy"
    private val prefs by lazy { getSharedPreferences("relay", MODE_PRIVATE) }
    private var link: FlightLink? = null
    private var dji: DjiLink? = null
    private var statusBase = ""   // current status line WITHOUT the FC-SIM tag, so refreshButtons can re-render it
    private val server = TelemetryServer()
    private var pcLink: PcLink? = null
    private val logLines = ArrayDeque<String>()
    private val logLock = Any()   // log() runs on the UI thread AND link-callback threads: logClock (not thread-safe) + logLines live behind this one lock
    @Volatile private var thermal = 0          // PowerManager.THERMAL_STATUS_*: 0 none .. 2 moderate, 3 severe, 4+ critical
    private var phoneBattPct: Int? = null
    private var lastPhoneBattMs = 0L
    private val logClock = SimpleDateFormat("HH:mm:ss", Locale.US)
    private var thermalListener: android.os.PowerManager.OnThermalStatusChangedListener? = null   // registered API 29+, unregistered in onDestroy
    private var lastUi = 0L
    private var lastFrameMs = 0L
    private lateinit var pilot: Pilot
    private lateinit var engine: PerceptionEngine
    // K-18 v2 pipeline plumbing (OccMap boundary + depth feed + kill-switch inputs)
    @Volatile private var k18Tele: Telemetry? = null
    @Volatile private var k18Pos = Pair(0f, 0f)
    private var lastPreIdReport = ""; private var lastPreIdReportMs = 0L
    private val preReFinder = PreEngageReFinder()   // appearance re-lock of the tap selection BEFORE Engage (FollowBehavior's only runs in Pilot.tick while engaged)
    private lateinit var recorder: Recorder
    private lateinit var autoRecState: AutoRecordState

    override fun onCreate(b: Bundle?) {
        super.onCreate(b)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.ACCESS_FINE_LOCATION, Manifest.permission.ACCESS_COARSE_LOCATION) +
            (if (android.os.Build.VERSION.SDK_INT >= 33) arrayOf(Manifest.permission.POST_NOTIFICATIONS) else emptyArray()), 1)   // notifications: background-flight STOP
        Range.c = prefs.getFloat("rangeC", Range.c)
        pilot = Pilot({ s -> Diag.d("pilot", s); runOnUiThread { log(s) } }, { refreshButtons() })
        FlightService.active = { pilot.engaged || awaitingTakeoff }
        FlightService.status = { if (awaitingTakeoff) "taking off…" else if (pilot.mode == Mode.ROUTE) "ROUTE wp ${pilot.routeIndex + 1}/${navPlan?.waypoints?.size ?: 0}" else "${pilot.mode}" }
        FlightService.stop = { runOnUiThread { takeoffWaitToken++; awaitingTakeoff = false; pilot.stop("STOP (notification)"); pcLink?.stopAll("STOP (notification)") } }
        recorder = Recorder(applicationContext) { s -> Diag.d("rec", s); runOnUiThread { log(s) } }
        autoRecState = AutoRecordState(isRecording = { recorder.recording }, start = { recorder.start() }, stop = { recorder.stop() }, onLog = { s -> runOnUiThread { log(s) } })
        pilot.recorder = recorder
        pilot.followFt = prefs.getFloat("followFt", 15f)
        pilot.setFenceM(prefs.getFloat("fenceM", 40f))   // stored geofence applied before anything can fly
        pilot.policy = PolicyBehavior(filesDir) { s -> Diag.d("policy", s); runOnUiThread { log(s) } }
        engine = PerceptionEngine(applicationContext, { s -> Diag.d("vision", s); runOnUiThread { log(s) } }) { tracks, dets, ob, stats ->
            pilot.onPerception(tracks, ob)
            // K-18 kill switch: onResult only fires once per newly delivered & processed camera frame.
            // Never use tracks.maxOfOrNull { it.lastSeenMs }: coasting/lost tracks freeze lastSeenMs and
            // trip a false stale-frame kill while the camera is still streaming live.
            pilot.noteFrameMs(System.currentTimeMillis())
            fieldPage?.onPerception(tracks, ob)
            // Before Engage only the IoU tracker runs, so a tap-selected person who leaves and returns becomes a NEW track
            // id and the selection is left behind. Re-match their appearance here (same gates as FollowBehavior's re-lock).
            if (!pilot.engaged) {
                val rf = preReFinder.observe(tracks, pilot.targetId)
                val rep = preReFinder.identity.lastReport
                if (rf != null) {
                    pilot.targetId = rf
                    Diag.d("track", "re-found the same person before engage: $rep")
                    runOnUiThread { log("re-found the same person before engage (track $rf)") }
                } else if (rep.isNotEmpty() && rep != lastPreIdReport && System.currentTimeMillis() - lastPreIdReportMs >= 1000 && pilot.targetId != -1 && tracks.none { it.id == pilot.targetId }) {
                    lastPreIdReport = rep; lastPreIdReportMs = System.currentTimeMillis(); Diag.d("track", "re-id: $rep")
                }
            }
            engine.focusId = pilot.targetId
            // Depth only matters while the app can move the aircraft (safety slow/stop) or Avoid is on: off otherwise = cooler phone, faster tracking.
            engine.depthEnabled = pilot.engaged || pcLink?.engaged == true || pilot.avoid || fieldDepthForce
            overlay.tracks = tracks; overlay.dets = dets; overlay.targetId = pilot.targetId; overlay.goalFt = pilot.followFt
            tac?.let { th -> th.tracks = tracks; th.targetId = pilot.targetId; th.following = pilot.engaged && pilot.mode == Mode.FOLLOW }
            runOnUiThread {
                // frozen depth after depthEnabled=false must not read as live (same age rule as the safety layer:
                // Vision stamps ObstacleInfo.tMs with System.currentTimeMillis, gate = SafetyConfig.OBSTACLE_MAX_AGE_MS)
                val freshOb = ob?.takeIf { System.currentTimeMillis() - it.tMs <= SafetyConfig.OBSTACLE_MAX_AGE_MS }
                if (hud?.isPanelOpen != false) visionTv?.text = stats + (freshOb?.let { "  obstacle F%.2f L%.2f R%.2f".format(it.front, it.left, it.right) } ?: "  (no depth)")
                overlay.invalidate(); tac?.invalidate()
            }
        }
        engine.start()

        // K-18 + 3D Rolling Voxel Map pipeline: Ultrasonic+Gimbal metric depth -> RollingVoxelMap (ray-carving + behind-drone memory) -> FollowV2Behavior + LocalDetourPlanner.
        run {
            val occ = OccMap()
            val voxels = RollingVoxelMap()
            val calibrator = MetricDepthCalibrator()
            val policyV2 = FollowV2Policy(this) { s -> Diag.d("policy", s); runOnUiThread { log(s) } }
            val behV2 = FollowV2Behavior(occ, FollowSupervisorV2(), policyV2, { pilot.link }, { s -> Diag.d("pilot", s) }, voxels = voxels, calibrator = calibrator)
            pilot.armV2Pipeline(behV2, occ)
            pilot.boundary = voxels   // DriftGuard also uses the 3D carved voxel map with real Mavic Mini R_SAFE=0.42m
            val mapper = DepthCloudMapper(occ,
                tReference = { val t = k18Tele; Triple(t?.gimbalPitch ?: 0.0, t?.yaw ?: 0.0, t?.altM ?: 0.0) },
                posReference = { k18Pos },
                enabled = { pilot.engaged && k18Tele != null },
                subjectRef = { behV2.subjectEst }, maskEnabled = { pilot.subjectMaskEnabled },
                outdoorScale = true, voxels = voxels, calibrator = calibrator,
                aglReference = { val t = k18Tele; t?.ultrasonicM?.takeIf { it.isFinite() && it > 0.2 } ?: (t?.altM ?: 0.0) },
                onVoxelSnapshot = { tMs, pn, pe, z, yaw, pts -> recorder.voxelMap(tMs, pn, pe, z, yaw, pts) })
            engine.depthCloudSink = { flat, w, h, lo, hi, tMs -> mapper.onDepthFlat(flat, w, h, lo, hi, tMs) }
        }

        if (useFlyLayout) buildFlyHud() else buildLegacyUi()
        if (android.os.Build.VERSION.SDK_INT >= 29) runCatching {
            val tl = android.os.PowerManager.OnThermalStatusChangedListener { st ->
                if (st != thermal) { thermal = st; engine.thermalLevel = st; Diag.d("perf", "phone thermal status $st (0 none, 2 moderate, 3 severe, 4+ critical)") }
            }
            (getSystemService(POWER_SERVICE) as android.os.PowerManager).addThermalStatusListener(mainExecutor, tl)
            thermalListener = tl   // kept so onDestroy can unregister (leak-free activity recreate)
        }.onFailure { Diag.d("perf", "thermal listener unavailable: ${it.message}") }   // silent failure = thermal back-off never works
        server.start()
        pcLink = PcLink({ link }, { s -> Diag.d("pc", s); runOnUiThread { log(s) } }, { pilot.engaged })
        pcLink!!.start()
        synchronized(logLock) { logTv?.text = logLines.joinToString("\n") }
        Diag.d("ui", "MainActivity created (" + (if (useFlyLayout) "fly hud" else "legacy") + ")")
        refreshButtons()
    }

    // ---------------------------------------------------------------- new DJI Fly-style HUD
    private fun buildFlyHud() {
        tex = TextureView(this); simImg = ImageView(this).apply { visibility = View.GONE }
        overlay = Overlay(this) { nx, ny -> pickTarget(nx, ny) }
        overlay.showBoxes = prefs.getBoolean("boxes", true); overlay.showTrack = prefs.getBoolean("track", true)
        // The camera picture is 16:9 but the Fold 7 screens are not (cover ~21:9, inner ~10:9). The picture, the detection
        // boxes and tap-to-pick must share ONE fitted rectangle, or boxes and taps land beside the person (review 2026-11-13).
        val video = FrameLayout(this).apply { setBackgroundColor(android.graphics.Color.BLACK) }
        val fit = AspectFit(this, AspectFit.ASPECT)
        simImg.scaleType = ImageView.ScaleType.FIT_XY
        fit.addView(tex, FrameLayout.LayoutParams(-1, -1))
        fit.addView(simImg, FrameLayout.LayoutParams(-1, -1))
        fit.addView(overlay, FrameLayout.LayoutParams(-1, -1))
        video.addView(fit, FrameLayout.LayoutParams(-1, -1))
        // tactical HUD layer: display only (never takes touches), drawn above the boxes and under every control
        tac = TacticalHud(this).also { th -> th.enabled_ = prefs.getBoolean("tachud", true); overlay.hudOwnsTarget = th.enabled_
            video.addView(th, FrameLayout.LayoutParams(-1, -1)) }
        val h = FlyHud(this, HudActions(
            engage = { oneTapAiFollow() },
            // the HUD's press-and-hold IS the confirmation (DJI Fly pattern), so no dialog here
            takeoff = { link?.takeoff { ok, m -> log("takeoff: $m") } },
            land = { takeoffWaitToken++; pilot.stop("landing"); link?.land { ok, m -> log("land: $m") } },
            rth = { rth() },
            stop = { takeoffWaitToken++; pilot.stop("STOP pressed"); pcLink?.stopAll("STOP pressed"); fieldPage?.onDockStop() },
            record = { toggleRecord() },
            track = { toggleTrack() },
            follow = { cls -> follow(cls) },
            scan = { needEngaged { pilot.setMode(Mode.SCAN) } },
            mode = { m -> needEngaged { pilot.setMode(m) } },
            avoid = { pilot.avoid = !pilot.avoid; refreshButtons() },
            boxes = { toggleBoxes() },
            followMinus = { setFollowFt(pilot.followFt - 5f) },
            followPlus = { setFollowFt(pilot.followFt + 5f) },
            calibrate = { calibrateRange() },
            fenceMinus = { setFence(pilot.fenceM - 5f) },
            fencePlus = { setFence(pilot.fenceM + 5f) },
            connect = { sim -> start(sim) },
            map = { showMap() },
            field = { showField() },
            legacyLayout = { prefs.edit().putString("layout", "legacy").apply(); recreate() },
            devSim = { devSimDialog() },
            realFlight = { realFlightDialog() },
            tacHud = { toggleTacHud() },
            ask = { showAsk() },
            llmToggle = { toggleLlm() }
        ))
        h.setVideo(video)
        // Wire the shared fields onto HUD widgets so every existing handler keeps working unchanged.
        hud = h
        h.onPanelOpen = { synchronized(logLock) { logTv?.text = logLines.joinToString("\n") } }
        statusTv = h.statusTv
        telemTv = h.panelTelemTv          // the full monospace dump lives inside the settings panel
        visionTv = h.visionTv
        logTv = h.logTv
        simHost = h.simHost.also { it.setText(prefs.getString("simHost", DEFAULT_SIM_HOST)) }
        engageBtn = h.engageBtn; rthBtn = h.rthBtn; recBtn = h.recBtn; trackBtn = h.trackBtn
        avoidBtn = h.panelAvoidBtn; boxesBtn = h.panelBoxesBtn; distTv = h.panelDistTv; fenceTv = h.panelFenceTv
        // NAV1 §1: root stacks [FlyHud, MapPage]. No setContentView swap — video surface and links stay alive under the map.
        val mp = MapPage(this, MapActions(
            video = { showHud() },
            stop = { takeoffWaitToken++; pilot.stop("STOP pressed"); pcLink?.stopAll("STOP pressed"); fieldPage?.onDockStop() },
            log = { s -> Diag.d("map", s); log(s) },
            planChanged = { p -> navPlan = p; mapPage?.setPlan(p) },
            check = { showChecklist() },
            activate = { startAttempt() },
            pauseToggle = { if (pilot.routePaused) pilot.routeResume() else pilot.routePause(); updateMapRouteUi() },
            skip = { pilot.routeSkip() }
        ))
        mp.visibility = View.GONE
        mapPage = mp
        // FIELD TEST page (third member of the root stack; FlyHud stays the default page)
        val fpg = FieldTestPage(this, object : FieldHost {
            override fun linkPresent(): Boolean = link != null
            override fun sink(): FieldCommandSink = object : FieldCommandSink {
                override fun sendVel(cmd: VelCmd): Boolean = link?.sendVel(cmd) ?: false
                override fun enableControl(done: (Boolean, String) -> Unit) {
                    val l = link
                    if (l == null) done(false, "no aircraft link") else l.enableControl(done)
                }
                override fun disableControl() { link?.disableControl() }
                override fun log(s: String) { Diag.d("field", s); runOnUiThread { log(s) } }
            }
            override fun latestTelemetry(): Telemetry? = pilot.tele
            override fun videoAgeMs(): Long {
                val now = System.currentTimeMillis()
                return if (dji != null) now - lastVideoWallMs                       // DjiLink packets watched at 5 Hz in updateFlyChrome
                        else if (lastSimFrameWallMs == 0L) Long.MAX_VALUE / 4        // sim: no frame ever arrived
                        else now - lastSimFrameWallMs
            }
            override fun videoFrames(): Long = dji?.videoPackets ?: simFrameCount
            override fun vision(): VisionRates {
                val obAge = engine.obstacle?.let { System.currentTimeMillis() - it.tMs } ?: Long.MAX_VALUE / 4
                return VisionRates(engine.detectFps, engine.depthFps, engine.lastDetMs, engine.lastDepthMs,
                    engine.depthModelPresent, engine.lastDepthGrid, obAge)
            }
            override fun gimbalCommand(deg: Float, done: (Boolean, String) -> Unit) {
                val d = dji
                if (d == null) done(false, "no camera link (laptop simulator has no gimbal)") else d.setGimbalPitchDeg(deg, done)
            }
            override fun followDesiredM(): Float = pilot.followFt / Range.FT
            override fun t1GateFresh(): Boolean = System.currentTimeMillis() - getSharedPreferences("fieldtest", MODE_PRIVATE).getLong("t1PassMs", 0L) <= FieldTestPage.T1_FRESH_MS
            override fun onT1Passed() {
                getSharedPreferences("fieldtest", MODE_PRIVATE).edit().putLong("t1PassMs", System.currentTimeMillis()).apply()
                Diag.d("field", "T1 PASS recorded (gate opens T2/T3 for 10 min)")
            }
            override fun log(s: String) { Diag.d("field", s); runOnUiThread { log(s) } }
            override fun onDockStop() { takeoffWaitToken++; pilot.stop("STOP pressed"); pcLink?.stopAll("STOP pressed") }
            override fun recorderEvent(kind: String, info: String) { recorder.event("field_" + kind, info) }
            override fun navFly() = runOnUiThread { showHud() }
            override fun navMap() = runOnUiThread { showMap() }
            override fun forceDepth(on: Boolean) { fieldDepthForce = on }
        })
        fpg.visibility = View.GONE
        fieldPage = fpg
        // ASK page (LLM-0): fourth member of the root stack; read-only host — depth pause flag + metrics sinks only.
        val ap = AskPage(this, object : AskHost {
            override fun currentFrame(): Bitmap? = llmFrame
            override fun depthActive(): Boolean = engine.depthEnabled && engine.depthModelPresent
            override fun setDepthPaused(on: Boolean) { engine.pauseDepthExtern = on }
            override fun emitMetrics(json: String) { recorder.event("llm", json); Diag.d("llm", json) }
            override fun log(s: String) { Diag.d("llm", s); runOnUiThread { log(s) } }
            override fun navFly() = runOnUiThread { showHud() }
        })
        ap.visibility = View.GONE
        askPage = ap
        val root = FrameLayout(this)
        root.addView(h, FrameLayout.LayoutParams(-1, -1))
        root.addView(mp, FrameLayout.LayoutParams(-1, -1))
        root.addView(fpg, FrameLayout.LayoutParams(-1, -1))
        root.addView(ap, FrameLayout.LayoutParams(-1, -1))
        setContentView(root)
        h.askBtn.visibility = if (prefs.getBoolean("llmEnabled", false)) View.VISIBLE else View.GONE
        // immersive: hide system bars, transient on swipe
        WindowCompat.setDecorFitsSystemWindows(window, false)
        WindowInsetsControllerCompat(window, window.decorView).apply {
            systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
            hide(WindowInsetsCompat.Type.systemBars())
        }
    }

    // ---------------------------------------------------------------- page switching (NAV1 §1)
    private fun showMap() {
        val mp = mapPage ?: return
        mp.setStatus(statusTv.text.toString())
        mp.setPlan(navPlan)
        mp.setGeofenceM(pilot.fenceM)
        mp.setRunning(pilot.mode == Mode.ROUTE, force = true)
        mp.visibility = View.VISIBLE
        mp.bringToFront()
        showingMap = true
        if (showingField) { fieldPage?.onPageHidden(); showingField = false }
        fieldPage?.visibility = View.GONE
        if (showingAsk) { askPage?.onPageHidden(); showingAsk = false; llmWantFrame = false }
        askPage?.visibility = View.GONE
        mp.post { mp.recenter(animate = false) }   // rule: the map opens centred on the aircraft (else the phone)
    }

    /** FIELD TEST page: third member of the same root stack — FlyHud/Map hide, the link is never touched. */
    private fun showField() {
        val fp = fieldPage ?: return
        showingMap = false; showingField = true
        if (showingAsk) { askPage?.onPageHidden(); showingAsk = false; llmWantFrame = false }
        askPage?.visibility = View.GONE
        hud?.visibility = View.GONE
        mapPage?.visibility = View.GONE
        fp.bringToFront()
        fp.visibility = View.VISIBLE
        fp.onPageShown()
    }

    /** ASK page (LLM-0): fourth member of the root stack. Loads the model engine on open (background), unloads on close. */
    private fun showAsk() {
        val ap = askPage ?: return
        if (!prefs.getBoolean("llmEnabled", false)) { log("Ask the drone is off — turn it on in Settings"); return }
        showingMap = false
        if (showingField) { fieldPage?.onPageHidden(); showingField = false }
        fieldPage?.visibility = View.GONE
        hud?.visibility = View.GONE
        mapPage?.visibility = View.GONE
        ap.bringToFront()
        ap.visibility = View.VISIBLE
        showingAsk = true
        llmWantFrame = true
        ap.onPageShown()
    }

    private fun toggleLlm() {
        val on = !prefs.getBoolean("llmEnabled", false)
        prefs.edit().putBoolean("llmEnabled", on).apply()
        if (!on) {
            if (showingAsk) showHud()
            LlmRuntime.close("feature off")
            llmWantFrame = false; llmFrame = null
        }
        refreshButtons()
    }

    private fun showHud() {
        mapPage?.visibility = View.GONE
        if (showingField) { fieldPage?.onPageHidden(); showingField = false }
        fieldPage?.visibility = View.GONE
        if (showingAsk) { askPage?.onPageHidden(); showingAsk = false; llmWantFrame = false }
        askPage?.visibility = View.GONE
        hud?.visibility = View.VISIBLE
        hud?.bringToFront()
        showingMap = false
    }

    // ---------------------------------------------------------------- NAV1 Step C: pre-flight, activation, runtime controls

    /** The Check dialog (NAV1 §5): one green/red line per auto item + the mandatory airspace tick. */
    private fun showChecklist() {
        val plan = navPlan ?: return log("plan: add waypoints (+ WP) or Open a saved plan first")
        if (plan.waypoints.isEmpty()) return log("plan is empty")
        if (pilot.mode == Mode.ROUTE) return log("route already running")
        val t = pilot.tele
        val maxDist = prefs.getFloat("navMaxDistM", RouteLimits.MAX_DIST_DEFAULT_M).coerceIn(10f, 200f)
        val battMin = prefs.getInt("navBattMin", RouteLimits.BATTERY_ACTIVATE_MIN)
        val items = RoutePreflight.check(plan, t, t?.homeSet == true, pilot.fenceM, maxDist, battMin, System.currentTimeMillis())
        val autoOk = RoutePreflight.allClear(items.map { if (it.manual) it.copy(pass = true) else it })
        val failed = items.filter { !it.pass && !it.manual }
        if (failed.isNotEmpty()) log("preflight: " + failed.joinToString { it.id })
        val pad = (14 * resources.displayMetrics.density).toInt()
        val col = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(pad, pad / 2, pad, 0) }
        for (it in items.filter { !it.manual }) col.addView(TextView(this).apply {
            text = (if (it.pass) "PASS  " else "FAIL  ") + it.label
            setTextColor(if (it.pass) Color.rgb(0, 150, 0) else Color.rgb(200, 30, 30)); textSize = 12.5f
        })
        val air = items.first { it.manual }
        val cb = CheckBox(this).apply { text = air.label; textSize = 12.5f }
        col.addView(cb)
        val dlg = AlertDialog.Builder(this).setTitle("Pre-flight — ${plan.name}")
            .setView(ScrollView(this).apply { addView(col) })
            .setNegativeButton("Cancel", null)
            .setPositiveButton("Fly plan (hold)") { _, _ -> mapPage?.enterHoldToFly() }
            .create()
        dlg.setOnShowListener {
            val fly = dlg.getButton(AlertDialog.BUTTON_POSITIVE)
            fly.isEnabled = autoOk && cb.isChecked
            cb.setOnCheckedChangeListener { _, _ -> fly.isEnabled = autoOk && cb.isChecked }
        }
        dlg.show()
    }

    /** Hold completed (1.2 s). Engage first when needed (the normal confirm runs), then start the plan. */
    private fun startAttempt() {
        val plan = navPlan ?: return log("no plan loaded")
        if (plan.waypoints.isEmpty()) return log("plan is empty")
        if (pilot.mode == Mode.ROUTE) return log("route already running")
        if (!pilot.engaged) {
            if (pcLink?.engaged == true) { log("PC link has control"); return }
            val onGround = pilot.tele?.flying != true
            confirm("Take control to fly the plan?", (if (onGround) "The aircraft is on the ground: it will TAKE OFF first (simulator only in this build), " else "The app will ") +
                    "take the sticks, hover, then fly '${plan.name}' (${plan.waypoints.size} wp). STOP (red button or either volume key) always wins.") {
                val go = { pilot.engage { ok, m -> runOnUiThread {
                    if (ok) startRouteNow(plan) else { log("engage failed: $m"); refreshButtons() }
                } } }
                if (onGround) takeoffThen(go) else go()
            }
        } else startRouteNow(plan)
    }

    /** Route start from the ground: DJI take-off (locked to the FC simulator in DjiLink), then wait until airborne at >= 1 m
     *  and 1.5 s settled before handing over. Gives up after 25 s. Any STOP / app leaving the screen cancels (engaged stays false). */
    private var takeoffWaitToken = 0
    @Volatile private var awaitingTakeoff = false
    private fun takeoffThen(next: () -> Unit) {
        val l = link ?: return log("no aircraft link")
        val token = ++takeoffWaitToken
        awaitingTakeoff = true
        log("route: taking off first…")
        l.takeoff { ok, m -> runOnUiThread {
            // Mavic Mini firmware quirk (DJI MSDK 4.13 release notes): take-off can report an error and still take off.
            // On the generic code 255 keep watching (same 25 s / >=1 m test); any other refusal is final.
            if (!ok && !m.contains("code 255")) { awaitingTakeoff = false; log("route: take-off failed: $m"); refreshButtons(); return@runOnUiThread }
            if (!ok) log("route: DJI said '$m' - known Mavic Mini quirk, watching whether it takes off anyway (25 s)")
            var lastDiag = 0L
            val t0 = System.currentTimeMillis(); var upSince = 0L
            val h = android.os.Handler(mainLooper)
            h.post(object : Runnable { override fun run() {
                if (token != takeoffWaitToken) { awaitingTakeoff = false; return }   // cancelled (STOP / new attempt)
                val t = pilot.tele; val now = System.currentTimeMillis()
                if (now - lastDiag >= 2000) { lastDiag = now; Diag.d("route", "take-off watch: alt=%.2f flying=%s | %s".format(t?.altM ?: -1.0, t?.flying, dji?.stateSummary() ?: "-")) }
                if (t != null && t.flying && t.altM >= 1.0) { if (upSince == 0L) upSince = now } else upSince = 0L
                when {
                    upSince != 0L && now - upSince >= 1500 -> { awaitingTakeoff = false; log("route: airborne at %.1f m - starting plan".format(t?.altM ?: 0.0)); next() }
                    now - t0 > 25_000 -> { awaitingTakeoff = false; log("route: take-off did not reach 1 m in 25 s - plan NOT started"); refreshButtons() }
                    else -> h.postDelayed(this, 250)
                }
            } })
        } }
    }

    private fun startRouteNow(plan: RoutePlan) {
        pilot.startRoute(plan) { ok, msg -> runOnUiThread {
            log(if (ok) "route active: ${plan.name}" else "startRoute failed: $msg")
            updateMapRouteUi()
        } }
    }

    /** Driven by the 1 s status Runnable (and startRoute/pause actions): ROUTE progress + edit freeze. */
    private fun updateMapRouteUi() {
        val mp = mapPage ?: return
        if (pilot.mode == Mode.ROUTE) {
            val n = navPlan?.waypoints?.size ?: 0
            mp.setActiveLeg(pilot.routeIndex)
            mp.setStatus("ROUTE wp ${pilot.routeIndex + 1}/$n" + when {
                pilot.routePaused -> "  PAUSED"; pilot.routeDwelling -> "  DWELL"; else -> "" })
            mp.setRunning(true)
            mp.setPausedUi(pilot.routePaused)
            if (showingMap) statusTv.text = mp.statusTv.text
        } else {
            mp.setActiveLeg(-1)
            mp.setRunning(false)
            if (showingMap) mp.setStatus(statusTv.text.toString())
        }
    }

    /** Top-strip flight numbers: H, D (haversine to home), H.S., V.S. (DJI convention: +up = -velD). */
    private fun updateFlyChrome(t: Telemetry) {
        lastTeleWallMs = System.currentTimeMillis()
        val h = hud ?: return
        updateAnnunciator()
        setIfChanged(h.batteryTv, "${t.batteryPct}%")
        setIfChanged(h.satsTv, "GPS ${t.sats}")
        val dj = dji
        val noVideo = dj?.let { d ->
            val now = System.currentTimeMillis()
            if (d.videoPackets != lastVideoPackets) { lastVideoPackets = d.videoPackets; lastVideoWallMs = now }
            now - lastVideoWallMs >= 2000
        } ?: false
        val sig = if (dj == null) "SIM" else if (noVideo) "NO VIDEO" else "VIDEO"
        if (setIfChanged(h.signalTv, sig)) h.signalTv.setTextColor(if (noVideo) android.graphics.Color.rgb(255, 90, 90) else android.graphics.Color.WHITE)
        h.recDotTv.visibility = if (recorder.recording) View.VISIBLE else View.INVISIBLE
        val hs = sqrt(t.velN * t.velN + t.velE * t.velE)
        val d = if (t.homeSet) "%.0fm".format(homeDistM(t)) else "--"
        setIfChanged(h.telemTv, String.format(Locale.US, "H %.1fm   D %s   H.S. %.1f   V.S. %+.1f", t.altM, d, hs, -t.velD))   // one line in the top strip
        if (h.isPanelOpen) h.diagTv.text = "PC: " + (pcLink?.let { if (it.connected) "connected" + (if (it.engaged) " [ENG]" else "") else "down" } ?: "off") +
            "   link: " + (link?.name ?: "none") + "   " + h.verTv.text
        if (showingMap && pilot.mode != Mode.ROUTE) mapPage?.setStatus(statusTv.text.toString())
    }

    /** setText only when the text differs; returns true when it changed. */
    private fun setIfChanged(tv: TextView, s: String): Boolean { if (tv.text.toString() == s) return false; tv.text = s; return true }

    private fun homeDistM(t: Telemetry): Double {
        val r = 6_371_000.0
        val dLat = Math.toRadians(t.lat - t.homeLat); val dLon = Math.toRadians(t.lon - t.homeLon)
        val a = Math.sin(dLat / 2) * Math.sin(dLat / 2) +
            Math.cos(Math.toRadians(t.homeLat)) * Math.cos(Math.toRadians(t.lat)) * Math.sin(dLon / 2) * Math.sin(dLon / 2)
        return 2 * r * Math.atan2(Math.sqrt(a), Math.sqrt(1 - a))
    }

    // ---------------------------------------------------------------- legacy scrollable screen (kept reachable via pref layout=legacy)
    private fun buildLegacyUi() {
        val root = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(16, 24, 16, 8); setBackgroundColor(Color.rgb(24, 24, 28)) }
        statusTv = TextView(this).apply { textSize = 17f; text = "Drone Relay ${BuildConfig.VERSION_NAME}"; setTextColor(Color.WHITE) }
        val telem = TextView(this).apply { textSize = 12f; typeface = android.graphics.Typeface.MONOSPACE; setTextColor(Color.LTGRAY) }
        telemTv = telem
        val vis = TextView(this).apply { textSize = 12f; setTextColor(Color.LTGRAY) }
        visionTv = vis
        root.addView(statusTv); root.addView(telem); root.addView(vis)

        val video = AspectFrame(this)
        tex = TextureView(this); video.addView(tex, FrameLayout.LayoutParams(-1, -1))
        simImg = ImageView(this).apply { visibility = View.GONE }; video.addView(simImg, FrameLayout.LayoutParams(-1, -1))
        overlay = Overlay(this) { nx, ny -> pickTarget(nx, ny) }; video.addView(overlay, FrameLayout.LayoutParams(-1, -1))
        overlay.showBoxes = prefs.getBoolean("boxes", true); overlay.showTrack = prefs.getBoolean("track", true)
        root.addView(video, LinearLayout.LayoutParams(-1, -2))

        fun row(vararg v: View) = LinearLayout(this).apply { v.forEach { addView(it, LinearLayout.LayoutParams(0, -2, 1f)) } }
        fun btn(t: String, f: () -> Unit) = Button(this).apply { text = t; textSize = 12f; isAllCaps = false; setOnClickListener { f() } }
        val host = EditText(this).apply { hint = "laptop IP (sim)"; textSize = 12f }
        simHost = host.also { it.setText(prefs.getString("simHost", DEFAULT_SIM_HOST)) }
        val aircraftBtn = btn("Aircraft") { start(false) }
        aircraftBtn.setOnLongClickListener { devSimDialog(); true }   // DEV: FC-simulator bench dialog (props-off only)
        root.addView(row(aircraftBtn, btn("Simulator") { start(true) }, host))
        engageBtn = btn("ENGAGE (hover)") { confirmEngage() }
        avoidBtn = btn("Avoid: off") { pilot.avoid = !pilot.avoid; refreshButtons() }
        recBtn = btn("Record: off") { toggleRecord() }
        root.addView(row(engageBtn, btn("Hold") { needEngaged { pilot.setMode(Mode.HOLD) } }, btn("Policy") { needEngaged { pilot.setMode(Mode.POLICY) } }))
        root.addView(row(btn("Follow person") { follow(0) }, btn("Follow bike") { follow(1) }, btn("Follow car") { follow(2) }, btn("Look around") { needEngaged { pilot.setMode(Mode.SCAN) } }))
        rthBtn = btn("Return home") { rth() }
        root.addView(row(btn("Take off") { confirm("Take off?", "The aircraft will take off and hover. Area clear, props on?") { link?.takeoff { ok, m -> log("takeoff: $m") } } },
            btn("Land") { confirm("Land now?", "The aircraft will descend and land where it is.") { takeoffWaitToken++; pilot.stop("landing"); link?.land { ok, m -> log("land: $m") } } }, rthBtn))
        boxesBtn = btn("Boxes") { toggleBoxes() }
        trackBtn = btn("Track") { toggleTrack() }
        root.addView(row(boxesBtn, trackBtn, avoidBtn, recBtn))
        distTv = TextView(this).apply { textSize = 14f; setTextColor(Color.WHITE); gravity = android.view.Gravity.CENTER }
        root.addView(row(btn("- 5 ft") { setFollowFt(pilot.followFt - 5f) }, distTv, btn("+ 5 ft") { setFollowFt(pilot.followFt + 5f) }, btn("Calibrate range") { calibrateRange() }))
        fenceTv = TextView(this).apply { textSize = 14f; setTextColor(Color.WHITE); gravity = android.view.Gravity.CENTER }
        root.addView(row(btn("-5 m") { setFence(pilot.fenceM - 5f) }, fenceTv, btn("+5 m") { setFence(pilot.fenceM + 5f) }))
        val stop = Button(this).apply {
            text = "STOP  (give control back to the remote)"; textSize = 20f; setTextColor(Color.WHITE); setBackgroundColor(Color.rgb(200, 0, 0))
            setOnClickListener { takeoffWaitToken++; pilot.stop("STOP pressed"); pcLink?.stopAll("STOP pressed") }
        }
        root.addView(stop, LinearLayout.LayoutParams(-1, 220).apply { topMargin = 12; bottomMargin = 8 })
        val l = TextView(this).apply { textSize = 10f; setTextColor(Color.GRAY) }
        logTv = l
        root.addView(ScrollView(this).apply { addView(l) }, LinearLayout.LayoutParams(-1, 600))
        setContentView(ScrollView(this).apply { addView(root) })
    }

    // ---------------------------------------------------------------- shared behaviour (unchanged)
    private fun confirm(title: String, msg: String, ok: () -> Unit) {
        AlertDialog.Builder(this).setTitle(title).setMessage(msg).setNegativeButton("Cancel", null).setPositiveButton("Yes") { _, _ -> ok() }.show()
    }
    /** DEV bench (props-off only): ONE TAP toggles DJI's flight-controller-internal simulator.
     *  Home is picked automatically (aircraft home -> aircraft position -> phone location -> last used -> last map spot);
     *  the typing dialog only appears when none of those is valid. DJI reports NaN without a GPS fix (indoors), so NaN/0,0 are skipped. */
    private fun devSimDialog() {
        val d = dji ?: return log("connect the Aircraft link first")
        if (d.simGate.simConfirmed) { log("stopping FC sim"); d.stopSim { _, m -> runOnUiThread { log(m); refreshButtons() } }; return }
        val t = pilot.tele
        val phone: Pair<Double, Double>? = runCatching {
            if (androidx.core.content.ContextCompat.checkSelfPermission(this, android.Manifest.permission.ACCESS_COARSE_LOCATION) != android.content.pm.PackageManager.PERMISSION_GRANTED) null
            else {
                val lm = getSystemService(android.content.Context.LOCATION_SERVICE) as android.location.LocationManager
                lm.getProviders(true).mapNotNull { runCatching { lm.getLastKnownLocation(it) }.getOrNull() }.maxByOrNull { it.time }?.let { it.latitude to it.longitude }
            }
        }.getOrNull()
        val saved = prefs.getString("simHomeLat", null)?.toDoubleOrNull()?.let { la -> prefs.getString("simHomeLon", null)?.toDoubleOrNull()?.let { la to it } }
        val mapSp = getSharedPreferences("mappage", android.content.Context.MODE_PRIVATE)
        val mapSpot = if (mapSp.contains("lat")) mapSp.getFloat("lat", 0f).toDouble() to mapSp.getFloat("lon", 0f).toDouble() else null
        val home = SimGate.pickHome(listOf(
            t?.takeIf { it.homeSet }?.let { it.homeLat to it.homeLon }, t?.let { it.lat to it.lon }, phone, saved, mapSpot))
        if (home != null) { startSimAt(d, home.first, home.second); return }
        // nothing usable: ask (fields start EMPTY, never "NaN")
        val num = android.text.InputType.TYPE_CLASS_NUMBER or android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL or android.text.InputType.TYPE_NUMBER_FLAG_SIGNED
        val latEt = EditText(this).apply { hint = "home latitude"; inputType = num }
        val lonEt = EditText(this).apply { hint = "home longitude"; inputType = num }
        val box = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(48, 12, 48, 0); addView(latEt); addView(lonEt) }
        AlertDialog.Builder(this).setTitle("FC simulator: no position found").setView(box)
            .setPositiveButton("Start FC sim") { _, _ ->
                val lat = latEt.text.toString().toDoubleOrNull(); val lon = lonEt.text.toString().toDoubleOrNull()
                if (lat == null || lon == null || !SimGate.validHome(lat, lon)) { log("DEV FC sim: enter a valid non-zero home latitude and longitude"); return@setPositiveButton }
                startSimAt(d, lat, lon)
            }
            .setNeutralButton("Cancel", null).show()
    }

    private fun startSimAt(d: DjiLink, lat: Double, lon: Double) {
        prefs.edit().putString("simHomeLat", lat.toString()).putString("simHomeLon", lon.toString()).apply()
        log("starting FC sim (props OFF) - tap again to stop")
        d.startSim(lat, lon) { _, m -> runOnUiThread { log(m); refreshButtons() } }
    }

    /** K-21: explicit outdoor real-flight unlock (caps max horizontal speed at 0.7 m/s; clears on disconnect). */
    private fun realFlightDialog() {
        val d = dji ?: return log("connect the Aircraft link first")
        if (d.simGate.liveFlightUnlocked) {
            d.simGate.lockLiveFlight(); pilot.stop("real flight locked"); log("REAL FLIGHT LOCKED"); refreshButtons(); return
        }
        confirm("Unlock REAL FLIGHT?",
            "Allows virtual sticks WITHOUT the FC simulator.\n\n" +
            "• Horizontal speed capped at 0.7 m/s\n" +
            "• Nudge any RC stick (>10%) or tap STOP for instant takeover\n" +
            "• Only use outdoors in open space after manual hover.") {
            d.simGate.unlockLiveFlight()
            pilot.setMaxHorizMps(0.7f)
            log("REAL FLIGHT UNLOCKED (speed cap 0.7 m/s — tap again to lock)")
            refreshButtons()
        }
    }

    /** The dev bench FC-sim / live-flight flag appended to the status line. */
    private fun simTag() = when {
        dji?.simGate?.simConfirmed == true -> "  FC-SIM ON"
        dji?.simGate?.liveFlightUnlocked == true -> "  LIVE FLIGHT (0.7 m/s)"
        else -> ""
    }
    private fun setStatus(s: String) { statusBase = s; if (::statusTv.isInitialized) statusTv.text = s + simTag() }
    private fun needEngaged(f: () -> Unit) { if (!pilot.engaged) log("Engage first") else f() }
    /** One-tap outdoor AI Follow: unlocks real flight (0.7 m/s cap) if needed, starts recording, engages, and enters Mode.POLICY. */
    private fun oneTapAiFollow() {
        if (pilot.engaged) {
            if (pilot.mode != Mode.POLICY) { pilot.setMode(Mode.POLICY); refreshButtons() }
            return
        }
        if (pcLink?.engaged == true) { log("PC link has control"); return }
        val d = dji
        val needsUnlock = d != null && !d.simGate.simConfirmed && !d.simGate.liveFlightUnlocked
        val launch = {
            if (needsUnlock && d != null) {
                d.simGate.unlockLiveFlight()
                pilot.setMaxHorizMps(0.8f)
                log("REAL FLIGHT UNLOCKED (speed cap 0.8 m/s)")
            }
            if (!recorder.recording) recorder.start()
            hud?.closePanel()
            pilot.engage { ok, m ->
                runOnUiThread {
                    if (ok) {
                        log("engaged -> starting AI Policy")
                        pilot.setMode(Mode.POLICY)
                    } else {
                        log("engage failed: $m")
                    }
                    refreshButtons()
                }
            }
        }
        if (needsUnlock) {
            confirm("Start AI Follow?",
                "One-tap launch:\n" +
                "• Unlocks real flight (0.7 m/s speed cap)\n" +
                "• Starts flight recording\n" +
                "• Engages AI Policy follow\n\n" +
                "Nudge any RC stick (>10%) or tap STOP anytime.") { launch() }
        } else {
            launch()
        }
    }

    private fun confirmEngage() {
        if (pilot.engaged) return
        if (pcLink?.engaged == true) { log("PC link has control"); return }
        confirm("Take control?", "The app will hold the aircraft in a hover. The remote's sticks may stop working until you press STOP. Ready to press STOP at any time?") {
            pilot.engage { ok, m -> runOnUiThread { log(if (ok) "engaged" else "engage failed: $m"); refreshButtons() } }
        }
    }
    private fun setFollowFt(ft: Float) {
        pilot.followFt = ft.coerceIn(5f, 50f); overlay.goalFt = pilot.followFt
        prefs.edit().putFloat("followFt", pilot.followFt).apply(); refreshButtons()
    }
    private fun setFence(m: Float) {
        pilot.setFenceM(m.coerceIn(5f, 200f))   // clamp lives in Pilot too; UI stays honest about what is active
        prefs.edit().putFloat("fenceM", pilot.fenceM).apply(); refreshButtons()
    }
    private fun toggleTrack() {
        overlay.showTrack = !overlay.showTrack; prefs.edit().putBoolean("track", overlay.showTrack).apply()
        if (!overlay.showTrack) { pilot.targetId = -1; pilot.targetClassWanted = -1; if (pilot.mode == Mode.FOLLOW) pilot.setMode(Mode.HOLD) }
        refreshButtons()
    }
    private fun toggleRecord() { if (recorder.recording) { recorder.stop(); autoRecState.manualStopped() } else { recorder.start(); autoRecState.manualStarted() }; refreshButtons() }
    private fun toggleTacHud() {
        val th = tac ?: return
        th.enabled_ = !th.enabled_; overlay.hudOwnsTarget = th.enabled_
        prefs.edit().putBoolean("tachud", th.enabled_).apply(); th.invalidate(); refreshButtons()
    }
    private fun toggleBoxes() { overlay.showBoxes = !overlay.showBoxes; prefs.edit().putBoolean("boxes", overlay.showBoxes).apply(); refreshButtons() }
    /** Stand the selected target at a measured distance, enter it, and the range estimate is scaled to match. */
    private fun calibrateRange() {
        val t = overlay.tracks.firstOrNull { it.id == pilot.targetId } ?: return log("Tap a target first, with it at a distance you know")
        val input = EditText(this).apply { hint = "feet from the camera to the target right now"; inputType = android.text.InputType.TYPE_CLASS_NUMBER or android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL }
        AlertDialog.Builder(this).setTitle("Calibrate range").setMessage("Target (${Classes.name(t.cls)}) is selected. How many feet away is it?")
            .setView(input).setNegativeButton("Cancel", null).setPositiveButton("Set") { _, _ ->
                val ft = input.text.toString().toFloatOrNull() ?: return@setPositiveButton
                if (ft < 3f) return@setPositiveButton
                Range.calibrate(t.cls, t.box.h, ft / Range.FT); prefs.edit().putFloat("rangeC", Range.c).apply()
                log("range calibrated: C=%.3f".format(Range.c)); Diag.d("range", "calibrated C=${Range.c} from ${Classes.name(t.cls)} boxH=${t.box.h} at $ft ft")
            }.show()
    }
    private fun follow(cls: Int) { if (!overlay.showTrack) return log("Turn Track on first"); needEngaged { pilot.resetFollowTargetSelection(); pilot.targetClassWanted = cls; engine.resetTracks(); pilot.setMode(Mode.FOLLOW) } }
    private fun rth() {
        val t = pilot.tele
        if (t?.goingHome == true) link?.cancelGoHome { _, m -> runOnUiThread { log("cancel RTH: $m") } } else pilot.returnHome()
    }
    private fun pickTarget(nx: Float, ny: Float) {
        hud?.let { if (it.isPanelOpen) { it.closePanel(); return } }
        if (!overlay.showTrack) return
        val hit = pilot.let { engine; overlay.tracks }.filter { nx in it.box.x1..it.box.x2 && ny in it.box.y1..it.box.y2 }.minByOrNull { it.box.w * it.box.h } ?: return
        pilot.targetId = hit.id; pilot.targetClassWanted = -1; pilot.noteTargetPicked()
        log("target: ${Classes.name(hit.cls)} #${hit.id}")
        if (pilot.engaged) pilot.setMode(Mode.FOLLOW)
    }

    @Volatile private var lastTeleWallMs = 0L
    private var lastVideoPackets = -1L; private var lastVideoWallMs = 0L
    private var tone: android.media.ToneGenerator? = null
    private var toneFailLogged = false

    /** Who-is-flying pill + alert banner. Plays a short tone + haptic whenever WHO changes (mode-change awareness). */
    private fun updateAnnunciator() {
        val h = hud ?: return
        val t = pilot.tele
        val age = if (lastTeleWallMs == 0L) null else System.currentTimeMillis() - lastTeleWallMs
        val linkUp = link != null && age != null && age <= HudState.STALE_MS
        val a = HudState.annunciate(linkUp, pilot.engaged, pilot.mode, pcLink?.engaged == true, t?.goingHome == true, dji?.simGate?.simConfirmed == true)
        if (h.setAnnunciation(a)) {
            h.performHapticFeedback(android.view.HapticFeedbackConstants.LONG_PRESS)
            runCatching {
                val tg = tone ?: android.media.ToneGenerator(android.media.AudioManager.STREAM_NOTIFICATION, 80)
                tg.startTone(android.media.ToneGenerator.TONE_PROP_BEEP2, 250)
                tone = tg                       // only cache a generator that actually worked
            }.onFailure { if (!toneFailLogged) { toneFailLogged = true; Diag.d("hud", "annunciation tone unavailable: ${it.message}") } }
        }
        val home = if (t != null && t.homeSet) homeDistM(t) else null
        val nowB = System.currentTimeMillis()
        if (nowB - lastPhoneBattMs > 30000) {     // phone battery: a sticky broadcast, read twice a minute
            lastPhoneBattMs = nowB
            runCatching { registerReceiver(null, android.content.IntentFilter(android.content.Intent.ACTION_BATTERY_CHANGED))?.let { i ->
                val lv = i.getIntExtra(android.os.BatteryManager.EXTRA_LEVEL, -1); val sc = i.getIntExtra(android.os.BatteryManager.EXTRA_SCALE, 100)
                phoneBattPct = if (lv >= 0 && sc > 0) lv * 100 / sc else null } }
        }
        h.setAlerts(HudState.alerts(t, if (link != null) age else null, home, pilot.fenceM, RouteLimits.MIN_SATS, phoneBattPct, thermal))
    }

    private fun refreshButtons() = runOnUiThread {
        if (!::engageBtn.isInitialized || !::rthBtn.isInitialized || !::fenceTv.isInitialized) return@runOnUiThread
        engageBtn.text = if (pilot.engaged) "ENGAGED: ${pilot.mode}" else "ENGAGE (hover)"
        avoidBtn.text = "Avoid: " + if (pilot.avoid) "ON" else "off"
        recBtn.text = "Record: " + if (recorder.recording) "ON" else "off"
        boxesBtn.text = "Boxes: " + if (overlay.showBoxes) "ON" else "off"
        hud?.panelTacBtn?.text = "HUD: " + if (tac?.enabled_ == true) "ON" else "off"
        trackBtn.text = "Track: " + if (overlay.showTrack) "ON" else "off"
        hud?.let { it.panelAskBtn.text = "Ask the drone: " + if (prefs.getBoolean("llmEnabled", false)) "ON" else "off"; it.askBtn.visibility = if (prefs.getBoolean("llmEnabled", false)) View.VISIBLE else View.GONE }
        distTv.text = "Follow at ${pilot.followFt.toInt()} ft"
        fenceTv.text = "Fence: ${pilot.fenceM.toInt()} m"
        overlay.postInvalidate()
        rthBtn.text = if (pilot.tele?.goingHome == true) "Cancel return" else "Return home"
        hud?.rthNeedsHold = pilot.tele?.goingHome != true      // starting RTH = hold; cancelling it = one tap
        updateAnnunciator()
        if (::statusTv.isInitialized) statusTv.text = statusBase + simTag()   // keeps "FC-SIM ON" honest on every refresh
        hud?.let { it.recDotTv.visibility = if (recorder.recording) View.VISIBLE else View.INVISIBLE }
    }

    private fun start(sim: Boolean) {
        Diag.d("ui", "tapped " + (if (sim) "Simulator" else "Aircraft"))
        try { startInner(sim) } catch (e: Throwable) { Diag.d("ui", "start FAILED: " + android.util.Log.getStackTraceString(e)); log("start failed: $e") }
    }

    private fun startInner(sim: Boolean) {
        if (sim) {   // repeat tap on Simulator while already connecting/connected to the same laptop: keep that link
            val h = simHostNow()
            if ((link as? SimLink)?.isActiveFor(h) == true) { log("simulator already connecting/connected to $h"); return }
        }
        takeoffWaitToken++; pilot.stop("switching link")
        autoRecState.reset()
        pcLink?.stopAll("switching link")
        link?.disconnect()
        pcLink?.notifyLinkGone()
        llmFrame = null   // stale frame from the old link must never answer an Ask
        val l: FlightLink = if (sim) {
            tex.visibility = View.GONE; simImg.visibility = View.VISIBLE
            SimLink(simHostNow().also { prefs.edit().putString("simHost", it).apply() })   // remembered across launches
        } else {
            tex.visibility = View.VISIBLE; simImg.visibility = View.GONE
            DjiLink(applicationContext).also { d ->
                dji = d
                d.onSimEvent = { kind, latMs, detail ->
                    recorder.simEvent(kind, latMs, detail)
                    Diag.d("sim", "$kind ${latMs}ms: $detail")
                    runOnUiThread { log("fc-sim $kind: $detail") }
                }
                d.onYuv = yuv@{ fmt, buf, w, h ->
                    if (isFinishing || isDestroyed) return@yuv
                    val now = System.currentTimeMillis()
                    // K-18 kill switch: raw camera frame arrival proves the camera/airlink chain is alive
                    // even if YOLO/depth spikes briefly >300 ms under thermal status 2.
                    pilot.noteFrameMs(now)
                    // preview/vision up to ~20 fps; eased off automatically when the phone reports heat (PowerManager thermal status)
                    if (now - lastFrameMs < (if (thermal >= 3) 140 else if (thermal >= 2) 90 else 50)) return@yuv
                    lastFrameMs = now
                    val f = YuvConverter.toRgb(fmt, buf, w, h, 640, 360) { s -> Diag.d("vision", s) } ?: return@yuv
                    engine.submit(f)
                    captureLlmFrame(f)
                    // With the SDK's YUV callback on, its own surface stops drawing, so show our converted frame as the preview.
                    showPreview(f)
                }
                if (tex.isAvailable) d.setPreviewSurface(tex.surfaceTexture!!, tex.width, tex.height)
                tex.surfaceTextureListener = object : TextureView.SurfaceTextureListener {
                    override fun onSurfaceTextureAvailable(st: SurfaceTexture, w: Int, h: Int) { d.setPreviewSurface(st, w, h) }
                    override fun onSurfaceTextureSizeChanged(st: SurfaceTexture, w: Int, h: Int) {}
                    override fun onSurfaceTextureDestroyed(st: SurfaceTexture) = true
                    override fun onSurfaceTextureUpdated(st: SurfaceTexture) {}
                }
            }
        }
        l.onLog = { s -> Diag.d("link", s); runOnUiThread { log(s) } }
        l.onSticks = { lx, ly, rx, ry ->
            pilot.noteRc(lx, ly, rx, ry)   // K-18 kill switch: RC takeover must stop the relay
            fieldPage?.onSticks(lx, ly, rx, ry)
            recorder.sticks(lx, ly, rx, ry)
            if ((pilot.engaged || pcLink?.engaged == true) && maxOf(Math.abs(lx), Math.abs(ly), Math.abs(rx), Math.abs(ry)) > 0.25f) {
                takeoffWaitToken++; pilot.stop("remote stick moved"); pcLink?.stopAll("remote stick moved")
            }
        }
        l.onTelemetry = { t ->
            pilot.tele = t
            k18Tele = t   // K-18: gimbal/heading/alt feed for the depth->OccMap projection
            k18Pos = if (t.lat != 0.0) Geo.northEast(if (t.homeSet) t.homeLat else t.lat, if (t.homeSet) t.homeLon else t.lon, t.lat, t.lon) else Pair(0f, 0f)
            updateCamRates(t)
            autoRecState.autoRecord(t)   // auto-record each flight (ownership lives in AutoRecordState)
            recorder.telemetry(t)
            server.publish(t)
            pcLink?.onTelemetry(t)
            fieldPage?.onTelemetry(t)
            val now = System.currentTimeMillis()
            // The map page accrues its trail at ~5 Hz regardless of which page is showing (its own guard, outside the 200 ms UI throttle).
            if (now - lastMapMs >= 200) { lastMapMs = now; runOnUiThread { mapPage?.onTelemetry(t) } }
            if (now - lastUi > 200) {
                lastUi = now
                runOnUiThread {
                    setStatus("${l.name}: ${l.status}   mode ${pilot.mode}" + (if (pilot.lastReasons.isNotEmpty()) "   [${pilot.lastReasons.joinToString()}]" else "") +
                        (pcLink?.let { "   PC:${if (it.connected) "1" else "0"}${if (it.engaged) "[ENG]" else ""}" } ?: "") +
                        (if (pilot.mode == Mode.SCAN && pilot.rosterEntries.isNotEmpty()) "  here: ${ScanRoster.summary(pilot.rosterEntries)}" else ""))
                    overlay.headingDeg = t.yaw.toFloat(); overlay.fenceM = pilot.fenceM
                    tac?.let { th -> th.onTelemetry(t); th.fenceM = pilot.fenceM; th.invalidate() }
                    overlay.roster = if (pilot.mode == Mode.SCAN) pilot.rosterEntries else emptyList()
                    if (hud?.isPanelOpen != false) telemTv?.text = String.format(Locale.US,
                        "alt %.1f m  v(N,E,D) %.1f %.1f %.1f  yaw %.0f  batt %d%%  gimbal %.0f  sats %d  %s%s\ncmd fwd %.2f right %.2f down %.2f yaw %.0f%s",
                        t.altM, t.velN, t.velE, t.velD, t.yaw, t.batteryPct, t.gimbalPitch, t.sats, if (t.flying) "FLYING" else "on ground", if (t.goingHome) " RTH" else "",
                        pilot.lastCmd.fwd, pilot.lastCmd.right, pilot.lastCmd.down, pilot.lastCmd.yawRate,
                        dji?.let { "   video ${it.videoPackets}" } ?: "")
                    updateFlyChrome(t)
                }
                refreshButtons()
            }
        }
        l.onFrame = frame@{ bmp ->
            if (isFinishing || isDestroyed) return@frame
            simFrameCount++; lastSimFrameWallMs = System.currentTimeMillis()
            runOnUiThread { simImg.setImageBitmap(bmp) }
            val now = System.currentTimeMillis()
            if (now - lastFrameMs >= 90) { lastFrameMs = now; val f = YuvConverter.fromBitmap(bmp, 640, 360); engine.submit(f); captureLlmFrame(f) }
        }
        link = l; pilot.link = l
        setStatus("${l.name}: starting")
        l.connect()
        statusTv.postDelayed(object : Runnable { override fun run() {
            if (link === l) { autoRecState.watchdog(); updateAnnunciator(); setStatus("${l.name}: ${l.status}" + if (hud == null) "   mode ${pilot.mode}" else ""); updateMapRouteUi(); statusTv.postDelayed(this, 1000) } } }, 1000)
    }

    // TRK-1: EMA of aircraft angular rates (~500 ms window) fed to the perception thread: CameraMotion uses it as the
    // prior when the image has no texture to flow on. Yaw is unwrapped at +-180; wall clock, not t.tMs (link stamps vary).
    private var camRateT0 = 0L; private var camRateYaw = 0.0; private var camRatePitch = 0.0
    private var camYawRate = 0.0; private var camPitchRate = 0.0
    private fun updateCamRates(t: Telemetry) {
        val now = System.currentTimeMillis()
        val dt = if (camRateT0 == 0L) 0.0 else (now - camRateT0) / 1000.0
        camRateT0 = now
        if (dt <= 0.0 || dt > 2.0) { camRateYaw = t.yaw; camRatePitch = t.gimbalPitch; return }
        var dyaw = t.yaw - camRateYaw
        dyaw -= 360.0 * Math.round(dyaw / 360.0)
        val a = dt / (dt + 0.5)                                                   // ~500 ms EMA time constant
        camYawRate += (dyaw / dt - camYawRate) * a
        camPitchRate += ((t.gimbalPitch - camRatePitch) / dt - camPitchRate) * a
        camRateYaw = t.yaw; camRatePitch = t.gimbalPitch
        engine.yawRateDegS = camYawRate; engine.gimbalPitchRateDegS = camPitchRate
    }

    /** LLM-0: copy the fresh frame's pixels into a standalone bitmap (f.argb is a fresh array from the converter — no aliasing
     *  with the reused previewBmps slots). Only while the Ask page is open: a ~0.9 MB copy per processed frame otherwise. */
    private fun captureLlmFrame(f: RgbFrame) {
        if (!llmWantFrame) return
        runCatching { llmFrame = Bitmap.createBitmap(f.argb.copyOf(), f.w, f.h, Bitmap.Config.ARGB_8888) }
    }

    /** Draw one converted camera frame as the preview. */
    // Three reusable preview bitmaps (the decoder thread fills the hidden one, the UI shows a newer one): the old code created a
    // new 0.9 MB bitmap for every frame. 3 slots, not 2: a hardware-accelerated draw can lag a frame or two behind, so the slot
    // being written must be one the UI cannot still be rendering. A slot is CLAIMED (previewBusy) before setPixels and released
    // on the next Choreographer frame — normally after the previous draw pass, but the API gives no draw-completion guarantee:
    // worst case under a GPU stall is a torn preview frame, never freed pixels (the Bitmap object stays referenced) — all busy = drop frame.
    private val previewBmps = arrayOfNulls<Bitmap>(3); private var previewIdx = 0
    private val previewBusy = java.util.concurrent.atomic.AtomicIntegerArray(3)   // 1 = slot posted, RenderThread may still own it (AtomicBooleanArray is absent from android.jar)
    private var lastPreviewDropLogMs = 0L   // decoder-thread-only throttle for the all-slots-busy drop log
    private fun showPreview(f: RgbFrame) {
        var i = -1
        for (k in 1..3) { val cand = (previewIdx + k) % 3; if (previewBusy.compareAndSet(cand, 0, 1)) { i = cand; break } }
        if (i < 0) { val now = System.currentTimeMillis()
            if (now - lastPreviewDropLogMs > 5000) { lastPreviewDropLogMs = now; Diag.d("preview", "dropped frame: all 3 preview slots busy (GPU jank?)") }
            return }
        previewIdx = i
        var bmp = previewBmps[i]
        if (bmp == null || bmp.width != f.w || bmp.height != f.h) { bmp = Bitmap.createBitmap(f.w, f.h, Bitmap.Config.ARGB_8888); previewBmps[i] = bmp }
        bmp.setPixels(f.argb, 0, f.w, 0, 0, f.w, f.h)
        runOnUiThread {
            if (simImg.visibility != View.VISIBLE) simImg.visibility = View.VISIBLE
            simImg.setImageBitmap(bmp)
            android.view.Choreographer.getInstance().postFrameCallback { previewBusy.set(i, 0) }   // released next frame
        }
    }

    private fun log(s: String) {
        val snapshot = synchronized(logLock) {
            logLines.addFirst("${logClock.format(Date())} $s")
            while (logLines.size > 60) logLines.removeLast()
            if (hud?.isPanelOpen != false) logLines.joinToString("\n") else null
        }
        if (snapshot != null) runOnUiThread { logTv?.text = snapshot }   // view write always on the UI thread (link callbacks log off-main); lock not held
        // the log lives in the Settings panel: no text layout while it is closed
    }

    // Either volume key is a hardware STOP.
    override fun onKeyDown(keyCode: Int, e: KeyEvent?): Boolean {
        if (keyCode == KeyEvent.KEYCODE_VOLUME_DOWN || keyCode == KeyEvent.KEYCODE_VOLUME_UP) { takeoffWaitToken++; pilot.stop("volume key"); pcLink?.stopAll("volume key"); fieldPage?.onDockStop(); return true }
        return super.onKeyDown(keyCode, e)
    }
    /** Fold / unfold / resize: the manifest keeps this activity alive (a restart would drop the drone link, the recording and
     *  app control mid-flight). Views re-lay themselves out; just log the new screen for the lab. */
    override fun onConfigurationChanged(c: android.content.res.Configuration) {
        super.onConfigurationChanged(c)
        Diag.d("ui", "screen changed: ${c.screenWidthDp}x${c.screenHeightDp}dp sw=${c.smallestScreenWidthDp}dp (fold/unfold or resize; no restart)")
    }
    /** Leaving the screen no longer ends the flight (Ryan 2026-11-15). Routes and HOLD continue (they need only telemetry);
     *  camera modes (FOLLOW/SCAN/POLICY) drop to HOLD = hover in place, because vision is not reliable off-screen.
     *  FlightService keeps the process alive and puts STOP in the notification (volume keys do not work off-screen). */
    override fun onPause() {
        super.onPause(); autoRecState.pause(); mapPage?.pauseMap()
        if (pilot.engaged || awaitingTakeoff) {
            if (pilot.engaged && pilot.mode != Mode.ROUTE && pilot.mode != Mode.HOLD) { log("left the app: ${pilot.mode} needs the screen -> HOLD (hover)"); pilot.setMode(Mode.HOLD) }
            Diag.d("bg", "app left the screen while flying (${pilot.mode}) - continuing in background")
            FlightService.start(this)
        }
        pcLink?.stopAll("app left the screen")
    }
    override fun onResume() { super.onResume(); mapPage?.resumeMap(); FlightService.end(this) }
    override fun onDestroy() { takeoffWaitToken++; pilot.stop("app closing"); pcLink?.stop(); recorder.stop(); engine.stop(); mapPage?.cancelTileSave(); tone?.release(); if (android.os.Build.VERSION.SDK_INT >= 29) runCatching { thermalListener?.let { (getSystemService(POWER_SERVICE) as android.os.PowerManager).removeThermalStatusListener(it) } }; thermalListener = null; super.onDestroy(); link?.disconnect(); server.stop() }
}
