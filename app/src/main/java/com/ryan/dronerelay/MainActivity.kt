package com.ryan.dronerelay

import com.ryan.dronerelay.live.LiveMap
import com.ryan.dronerelay.live.WorldView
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
import java.io.File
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
    private var recFramesBtn: Button? = null   // REC-1 "Rec frames" toggle — Settings panel (fly layout) only
    private lateinit var distTv: TextView
    private lateinit var fenceTv: TextView
    private var hud: FlyHud? = null
    private var worldViewV: WorldView? = null
    private var tac: TacticalHud? = null      // live tactical HUD over the video (fly layout only)
    private var mapPage: MapPage? = null
    private var showingMap = false
    private var lastMapMs = 0L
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
    private var lastPreIdReport = ""; private var lastPreIdReportMs = 0L
    private val preReFinder = PreEngageReFinder()   // appearance re-lock of the tap selection BEFORE Engage (FollowBehavior's only runs in Pilot.tick while engaged)
    private lateinit var recorder: Recorder
    private lateinit var autoRecState: AutoRecordState
    /** VID-1a: sync the drone's OWN camera recording with every app recording (pure state machine; DjiCamera.kt = the DJI glue). */
    private var camRecCtrl: CameraRecorder? = null
    /** VID-1a: honest camera-recording problem text for the CHECKS screen (set by CameraRecorder.onProblem). */
    @Volatile private var camProblem: String? = null
    private val camRecHandler = android.os.Handler(android.os.Looper.getMainLooper())
    /** 1 Hz driver for the k:'cr' cadence lines: runs only while an app recording is open (CameraRecorder decides what to write). */
    private val camRecTick = object : Runnable { override fun run() { camRecCtrl?.tick(); if (recorder.recording) camRecHandler.postDelayed(this, 500) } }
    /** VID-1c: "Drone videos" page (onboard SD clips). Same camera-component-only link rule as camRecCtrl. */
    private var videosPage: DroneVideosPage? = null
    private val videosOps by lazy { DjiCameraOps(link = { if (link === dji) dji else null }) }
    /** 0.15.0-scale: the capture-checklist brain (pure); fed from the telemetry callback while SCALE is armed. */
    private val segCheck = SegmentCheck(autoAdvance = true)   // 0.15.4: passes advance by themselves

    override fun onCreate(b: Bundle?) {
        super.onCreate(b)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.ACCESS_FINE_LOCATION, Manifest.permission.ACCESS_COARSE_LOCATION) +
            (if (android.os.Build.VERSION.SDK_INT >= 33) arrayOf(Manifest.permission.POST_NOTIFICATIONS) else emptyArray()), 1)   // notifications: background-flight STOP
        Range.c = prefs.getFloat("rangeC", Range.c)
        pilot = Pilot({ s -> Diag.d("pilot", s); runOnUiThread { log(s) } }, { refreshButtons() })
        // 0.13.19-field: the service runs whenever the aircraft is linked or anything is in progress (AppLifecycle), light when idle
        FlightService.active = { AppLifecycle.serviceNeeded(lifeState()) || awaitingTakeoff }
        FlightService.flightState = { lifeState().let { if (awaitingTakeoff) it.copy(engaged = true) else it } }
        FlightService.needsWake = { AppLifecycle.wakeLockNeeded(lifeState()) || awaitingTakeoff }
        FlightService.onTaskGone = {
            // swiped away / force stop: zero + release (the aircraft hovers on its own), close the recording; the queue is on disk
            for (step in AppLifecycle.onTaskRemoved(lifeState())) when (step) {
                AppLifecycle.Step.SEND_ZERO_AND_RELEASE -> runCatching { takeoffWaitToken++; pilot.stop("app swiped away"); pcLink?.stopAll("app swiped away") }
                AppLifecycle.Step.STOP_RECORDING -> runCatching { recorder.stop() }
                AppLifecycle.Step.KICK_UPLOADS -> runCatching { Uploads.kick(applicationContext) }
            }
            // 0.15.6: a swipe-away used to leave the process (and the DJI SDK) alive under FlightService, so reopening reused a
            // half-dead link with NO video (11-18, Ryan had to Force stop). Now: aircraft already released above, recording
            // closed, uploads handed to the network job -> end the process so the next open is a clean start.
            runCatching { Uploads.schedule(applicationContext, 0L) }
            android.os.Handler(android.os.Looper.getMainLooper()).postDelayed({
                Diag.d("bg", "swiped away: process exits for a clean next start (uploads continue via the network job)")
                runCatching { FlightService.end(applicationContext) }
                android.os.Process.killProcess(android.os.Process.myPid())
            }, 1500)
        }
        FlightService.status = { if (awaitingTakeoff) "taking off…" else if (pilot.mode == Mode.ROUTE) "ROUTE wp ${pilot.routeIndex + 1}/${navPlan?.waypoints?.size ?: 0}" else "${pilot.mode}" }
        FlightService.stop = { runOnUiThread { takeoffWaitToken++; awaitingTakeoff = false; pilot.stop("STOP (notification)"); pcLink?.stopAll("STOP (notification)") } }
        recorder = Recorder(applicationContext, onLog = { s -> Diag.d("rec", s); runOnUiThread { log(s) } })
        // 0.15.4: SCALE is the default (Ryan's 11-18 flight ran on REC-1 by mistake -> 3.8 Hz). One-time switch on upgrade;
        // Settings > Rec frames still cycles off -> REC-1 -> SCALE and is remembered after that.
        if (!prefs.getBoolean("scaleDefault0154", false)) prefs.edit().putBoolean("recframes", true).putBoolean("recscale", true).putBoolean("scaleDefault0154", true).apply()
        recorder.framesWanted = prefs.getBoolean("recframes", true)
        recorder.scaleMode = prefs.getBoolean("recscale", true)
        Uploads.onLog = { s -> runOnUiThread { log(s) } }    // 0.13.19-field: one persistent upload queue (logs + frames), process-wide
        Uploads.kick(applicationContext)                      // resume whatever the server has not confirmed (survives app/process restarts)
        batteryPromptOnce()
        autoRecState = AutoRecordState(isRecording = { recorder.recording }, start = { recorder.start() }, stop = { recorder.stop() }, onLog = { s -> runOnUiThread { log(s) } })
        // VID-1a: drone camera video synced to EVERY app recording (auto on take-off, autopilot, Record button, swipe-away stop —
        // they all funnel through Recorder, so the two hooks below cover every call site). Camera-component APIs only (DjiCamera.kt):
        // never flight control, never the gimbal. Default ON (prefs "camrec"). Simulator: skipped quietly, one log line per recording.
        camRecCtrl = CameraRecorder(DjiCameraOps(link = { if (link === dji) dji else null }),
            log = { s -> Diag.d("cam", s); runOnUiThread { log(s) } },
            event = { k, i -> recorder.event(k, i) },
            lateEvent = { k, i -> recorder.lateEvent(k, i) },
            line = { l -> recorder.live(l) },
            onProblem = { s -> camProblem = s },   // updateChecks runs on the 1 s status loop -> CHECKS picks it up within a second
            schedule = { delayMs, action -> camRecHandler.postDelayed(action, delayMs) })
        camRecCtrl!!.enabled = prefs.getBoolean("camrec", true)
        recorder.onRecordStarted = { camRecCtrl!!.start(); camRecHandler.removeCallbacks(camRecTick); camRecHandler.postDelayed(camRecTick, 500) }
        recorder.onRecordStopped = { camRecHandler.removeCallbacks(camRecTick); camRecCtrl!!.stop() }
        // VID-1b: the overlay checkboxes ride the FIRST line of every recording (k:'ov') so the lab renderer
        // (VID-2) knows what to make. Read from prefs at start() time — whatever is ticked when REC starts is what counts.
        recorder.overlayLine = { OverlayChoices.from(prefs).headerLine(System.currentTimeMillis()) }
        pilot.recorder = recorder
        pilot.followFt = prefs.getFloat("followFt", 15f)
        pilot.realObstacleGuard = prefs.getBoolean("apObstacleGuard", ObstacleGuard.DEFAULT_REAL)   // 0.13.23-field: real-flight relative guard, default OFF
        pilot.setFenceM(prefs.getFloat("fenceM", 40f))   // stored geofence applied before anything can fly
        pilot.policy = PolicyBehavior(filesDir) { s -> Diag.d("policy", s); runOnUiThread { log(s) } }
        engine = PerceptionEngine(applicationContext, { s -> Diag.d("vision", s); runOnUiThread { log(s) } }) { tracks, dets, ob, stats ->
            pilot.onPerception(tracks, ob)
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
            engine.depthEnabled = pilot.engaged || pcLink?.engaged == true || pilot.avoid || LiveMap.wantsDepth()   // INT-1: the live map needs depth whenever the real aircraft flies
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
        engine.onDepthRaw = { disp, w, h, t, ms -> LiveMap.onDepth(disp, w, h, t, ms) }     // INT-1 live map: raw relative depth (4 Hz max)
        LiveMap.enabled = prefs.getBoolean("liveMap", true); LiveMap.worldView = prefs.getBoolean("worldView", false); LiveMap.recorder = recorder

        if (useFlyLayout) buildFlyHud() else buildLegacyUi()
        if (android.os.Build.VERSION.SDK_INT >= 29) runCatching {
            val tl = android.os.PowerManager.OnThermalStatusChangedListener { st ->
                if (st != thermal) { thermal = st; LiveMap.thermal = st; engine.thermalLevel = st; Diag.d("perf", "phone thermal status $st (0 none, 2 moderate, 3 severe, 4+ critical)") }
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
            engage = { confirmEngage() },
            // the HUD's press-and-hold IS the confirmation (DJI Fly pattern), so no dialog here
            takeoff = { link?.takeoff { ok, m -> log("takeoff: $m") } },
            land = { takeoffWaitToken++; pilot.stop("landing"); link?.land { ok, m -> log("land: $m") } },
            rth = { rth() },
            stop = { takeoffWaitToken++; pilot.stop("STOP pressed"); pcLink?.stopAll("STOP pressed") },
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
            legacyLayout = { prefs.edit().putString("layout", "legacy").apply(); recreate() },
            devSim = { devSimDialog() },
            tacHud = { toggleTacHud() },
            recFrames = { toggleRecFrames() },
            camRec = { prefs.edit().putBoolean("camrec", !prefs.getBoolean("camrec", true)).apply()
                camRecCtrl?.enabled = prefs.getBoolean("camrec", true)
                log("drone camera recording: " + if (prefs.getBoolean("camrec", true)) "ON" else "off"); refreshButtons() },
            ovWorld = { toggleOverlay(OverlayChoices.P_WORLD, "3-D world overlay", OverlayChoices.DEFAULT.world) },
            ovInfo = { toggleOverlay(OverlayChoices.P_INFO, "flight info (ft/mph)", OverlayChoices.DEFAULT.info) },
            ovDepth = { toggleOverlay(OverlayChoices.P_DEPTH, "AI depth panel", OverlayChoices.DEFAULT.depth) },
            ovBlur = { toggleOverlay(OverlayChoices.P_BLUR, "blur people", OverlayChoices.DEFAULT.blur) },
            droneVideos = { showDroneVideos() },   // VID-1c
            autopilot = { autopilotTap() },
            battery = { openBatterySettings() },
            worldView = { LiveMap.worldView = !LiveMap.worldView; prefs.edit().putBoolean("worldView", LiveMap.worldView).apply(); worldViewV?.show(LiveMap.worldView); refreshButtons() },
            liveMap = { LiveMap.enabled = !LiveMap.enabled; prefs.edit().putBoolean("liveMap", LiveMap.enabled).apply(); log("live 3-D map: " + if (LiveMap.enabled) "ON" else "off"); refreshButtons() },
            framesMobile = { val v = !Uploads.framesOnMobile(this); prefs.edit().putBoolean("framesMobile", v).apply()
                log("frame uploads on mobile data: " + if (v) "ON" else "off (Wi-Fi only)"); Uploads.kick(applicationContext); refreshButtons() },
            gimbalPreset = { deg -> gimbalPreset(deg) },
            newSegment = { newSegment() },
            checks = { checksDialog() }
        ))
        h.setVideo(video)
        worldViewV = WorldView(this) { LiveMap.mapper.worldSnapshot(System.currentTimeMillis()) }.also { wv ->
            video.addView(wv, FrameLayout.LayoutParams((360 * resources.displayMetrics.density).toInt(), (210 * resources.displayMetrics.density).toInt(), android.view.Gravity.TOP or android.view.Gravity.START)
                .apply { topMargin = (118 * resources.displayMetrics.density).toInt(); leftMargin = (10 * resources.displayMetrics.density).toInt() })
            wv.show(LiveMap.worldView) }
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
        recFramesBtn = h.panelRecFramesBtn
        // 0.15.0-scale: the checklist segment name stays editable; the brain holds the value.
        h.segmentNameEt.setText(segCheck.segmentName)
        h.segmentNameEt.addTextChangedListener(object : android.text.TextWatcher {
            override fun beforeTextChanged(s: CharSequence?, a: Int, b: Int, c: Int) {}
            override fun onTextChanged(s: CharSequence?, a: Int, b: Int, c: Int) {}
            override fun afterTextChanged(s: android.text.Editable?) { val n = s?.toString()?.trim(); if (!n.isNullOrEmpty()) segCheck.segmentName = n }
        })
        // NAV1 §1: root stacks [FlyHud, MapPage]. No setContentView swap — video surface and links stay alive under the map.
        val mp = MapPage(this, MapActions(
            video = { showHud() },
            stop = { takeoffWaitToken++; pilot.stop("STOP pressed"); pcLink?.stopAll("STOP pressed") },
            log = { s -> Diag.d("map", s); log(s) },
            planChanged = { p -> navPlan = p; mapPage?.setPlan(p) },
            check = { showChecklist() },
            activate = { startAttempt() },
            pauseToggle = { if (pilot.routePaused) pilot.routeResume() else pilot.routePause(); updateMapRouteUi() },
            skip = { pilot.routeSkip() }
        ))
        mp.visibility = View.GONE
        mapPage = mp
        // VID-1c: the "Drone videos" page sits in the same root stack as the map page (video/links stay alive under it).
        val vp = DroneVideosPage(this, DroneVideoActions(
            back = { showHud() }, refresh = { refreshVideos() }, send = { sendVideo(it) }, toggleMobile = { toggleVideosMobile() }))
        vp.visibility = View.GONE
        videosPage = vp
        val root = FrameLayout(this)
        root.addView(h, FrameLayout.LayoutParams(-1, -1))
        root.addView(mp, FrameLayout.LayoutParams(-1, -1))
        root.addView(vp, FrameLayout.LayoutParams(-1, -1))
        setContentView(root)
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
        mp.post { mp.recenter(animate = false) }   // rule: the map opens centred on the aircraft (else the phone)
    }

    private fun showHud() {
        mapPage?.visibility = View.GONE
        videosPage?.visibility = View.GONE   // VID-1c: the videos page closes the same way the map does
        hud?.bringToFront()
        showingMap = false
    }

    // ---------------- VID-1c: "Drone videos" — onboard SD clips, matched to flights, Send to lab over the link ----------------
    private val flightsDir get() = File(getExternalFilesDir(null), "flights")

    private fun showDroneVideos() {
        val vp = videosPage ?: return   // fly layout only
        vp.visibility = View.VISIBLE; vp.bringToFront()
        vp.setMobilePolicy(Uploads.videosOnMobile(this))
        refreshVideos()
    }

    /** Lists the SD videos (camera ops on a worker thread, honest 20 s timeout) and matches them to local flight logs. */
    private fun refreshVideos() {
        val vp = videosPage ?: return
        vp.setStatus("Reading the drone's SD card...")
        val ops = videosOps
        val supported = runCatching { ops.downloadSupported() }.getOrDefault(false)
        Thread {
            var clips: List<OnboardClip> = emptyList(); var detail = ""
            if (!runCatching { ops.available() }.getOrDefault(false)) detail = "No drone camera linked - connect the aircraft to read its SD card."
            else {
                val latch = java.util.concurrent.CountDownLatch(1)
                ops.listVideos { c, d -> clips = c; detail = d; latch.countDown() }
                if (!latch.await(20, java.util.concurrent.TimeUnit.SECONDS)) detail = "No answer from the drone's media manager (20 s) - refresh and try again."
            }
            val matches = DroneVideos.matchClips(flightsDir)
            runOnUiThread {
                vp.setDownloadSupported(supported, detail)
                vp.setClips(clips.map { it.copy(flight = matches[it.name]) })
                vp.setStatus(if (clips.isEmpty()) detail.ifEmpty { "No videos on the drone's SD card." } else "${clips.size} video(s) on the SD - $detail")
            }
        }.start()
    }

    /** Download one clip into flights/videos/<flight>/ then hand it to the persistent queue (Wi-Fi only by default). */
    private fun sendVideo(clip: OnboardClip) {
        val vp = videosPage ?: return
        val ops = videosOps
        val dir = DroneVideos.videoDir(flightsDir, clip.flight)
        val dest = File(dir, clip.name)
        if (dest.exists() && dest.length() > 0) {
            vp.setSent(clip.name)
            vp.setStatus("${clip.name} is already on the phone - it is in the upload queue (" + (if (Uploads.videosOnMobile(this)) "Wi-Fi or mobile data" else "Wi-Fi only") + ")")
            Uploads.kick(applicationContext)
            return
        }
        vp.setIdle(clip.name); vp.setProgress(clip.name, 0)
        vp.setStatus("Downloading ${clip.name} (${DroneVideos.sizeMb(clip.sizeBytes)}) from the drone over the link...")
        log("drone video: download ${clip.name} started")
        Thread {
            val latch = java.util.concurrent.CountDownLatch(1)
            var ok = false; var det = "no answer from the drone media manager (10 min timeout)"
            ops.downloadVideo(clip.name, dir, onProgress = { p -> runOnUiThread { vp.setProgress(clip.name, p) } }) { o, d -> ok = o; det = d; latch.countDown() }
            val got = latch.await(10, java.util.concurrent.TimeUnit.MINUTES)
            runOnUiThread {
                if (got && ok) {
                    vp.setSent(clip.name)
                    vp.setStatus("$det - queued for upload (" + (if (Uploads.videosOnMobile(this)) "Wi-Fi or mobile data" else "Wi-Fi only") + ")")
                    log("drone video: $det, queued"); Uploads.kick(applicationContext)
                } else {
                    vp.setIdle(clip.name)
                    vp.setStatus("Download failed: $det")
                    log("drone video: download of ${clip.name} FAILED: $det")
                }
            }
        }.start()
    }

    private fun toggleVideosMobile() {
        val v = !Uploads.videosOnMobile(this)
        prefs.edit().putBoolean("videosMobile", v).apply()
        videosPage?.setMobilePolicy(v)
        log("video uploads on mobile data: " + if (v) "ON" else "off (Wi-Fi only)")
        Uploads.kick(applicationContext)
    }

    // ---------------------------------------------------------------- NAV1 Step C: pre-flight, activation, runtime controls

    /** The Check dialog (NAV1 §5): one green/red line per auto item + the mandatory airspace tick. */
    /** The REAL aircraft is linked (not the laptop sim, not the FC-sim bench): only the one-tap AUTOPILOT start exists. */
    private val realAircraft get() = dji != null && link === dji && dji?.simGate?.simConfirmed != true

    private fun showChecklist() {
        if (realAircraft) return autopilotTap()      // 0.13.19-field: map Check/hold-to-fly -> the same one-tap chooser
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
        if (realAircraft) return autopilotTap()      // never the old confirm/hold path on the real aircraft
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
                    upSince != 0L && now - upSince >= 1500 -> { awaitingTakeoff = false; log("route: airborne at ${Units.dist(t?.altM ?: 0.0)} - starting plan"); next() }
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
        updateRealBanner()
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
        val d = if (t.homeSet) Units.dist(homeDistM(t)) else "--"   // 0.15.7: US units on screen
        setIfChanged(h.telemTv, "H ${Units.dist(t.altM)}   D $d   H.S. ${Units.speed(hs)}   V.S. ${Units.vspeed(-t.velD)}")   // one line in the top strip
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
        root.addView(row(btn("-16 ft") { setFence(pilot.fenceM - 5f) }, fenceTv, btn("+16 ft") { setFence(pilot.fenceM + 5f) }))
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
        if (d.realGate.armed) { log("REAL FLIGHT is armed: disarm it before starting the FC simulator"); return }
        prefs.edit().putString("simHomeLat", lat.toString()).putString("simHomeLon", lon.toString()).apply()
        log("starting FC sim (props OFF) - tap again to stop")
        d.startSim(lat, lon) { _, m -> runOnUiThread { log(m); refreshButtons() } }
    }

    /** The dev bench FC-sim flag appended to the status line whenever the SDK confirmed the simulator running. */
    private fun simTag() = (if (dji?.simGate?.simConfirmed == true) "  FC-SIM ON" else "") + (if (dji?.realGate?.armed == true) "  REAL FLIGHT ARMED" else "")
    private fun setStatus(s: String) { statusBase = s; if (::statusTv.isInitialized) statusTv.text = s + simTag() }
    private fun needEngaged(f: () -> Unit) { if (!pilot.engaged) log("Engage first") else f() }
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
    private fun toggleRecFrames() {
        if (dji?.realGate?.armed == true && recorder.framesWanted) { log("REAL FLIGHT is armed: Rec frames stays ON (disarm first)"); return }
        // 0.15.0-scale: three-state cycle off -> REC-1 -> SCALE -> off ("recframes" stays the frames-wanted boolean, "recscale" picks the mode).
        val on = prefs.getBoolean("recframes", false)
        val scale = prefs.getBoolean("recscale", false)
        val (newOn, newScale) = when { !on -> true to false; !scale -> true to true; else -> false to false }
        prefs.edit().putBoolean("recframes", newOn).putBoolean("recscale", newScale).apply()
        recorder.framesWanted = newOn; recorder.scaleMode = newScale
        log("Rec frames: " + when { !newOn -> "off"; newScale -> "SCALE (10 Hz gate, JPEG q90, every telemetry sample)"; else -> "REC-1" })
        refreshButtons()
    }
    /**
     * 0.15.0-scale: gimbal preset press (0 / FLIGHT_DEG -15 deg). HARD SAFETY RULE: gimbal only — this path may never gain a
     * stick / speed / altitude / flight-mode call. Not linked -> nothing is sent (the buttons say so too).
     */
    private fun gimbalPreset(deg: Int) {
        if (!GimbalPresets.enabled(dji != null && link === dji)) { log("gimbal $deg\u00b0: not linked (no aircraft) \u2014 nothing sent"); return }
        recorder.event("gimbal-preset", GimbalPresets.eventInfo(deg))
        dji!!.setGimbalPitch(deg) { ok, m -> runOnUiThread { log("gimbal $deg\u00b0: " + if (ok) "ok" else m); refreshButtons() } }
    }
    /** 0.15.4: on-video pass line (no Settings needed): "SCALE  PASS 3: 12 m / 15  2.4 m/s  -15deg" or "... GOOD". */
    private var lastPassUi = 0L
    private fun now0154(t: Telemetry): Boolean { val n = System.currentTimeMillis(); if (n - lastPassUi < 300) return false; lastPassUi = n; return true }
    private fun updatePassLine() {
        val h = hud ?: return
        if (!recorder.recording) { h.passTv.visibility = View.GONE; return }
        h.passTv.visibility = View.VISIBLE
        val sp = Units.speed(segCheck.speedMs)
        val tilt = if (segCheck.tiltDeg.isFinite()) "%.0f\u00b0".format(segCheck.tiltDeg) else "--\u00b0"
        val mode = when { !recorder.framesWanted -> "REC OFF - Settings > Rec frames: tap to SCALE"; !recorder.scaleMode -> "REC-1 (slow) - Settings > Rec frames: tap to SCALE"; else -> "REC SCALE" }
        h.passTv.text = "$mode \u00b7 ${segCheck.passCount} good passes\n" +
            (if (segCheck.good) "${segCheck.segmentName}: GOOD \u2713  (slow down to start the next)" else "${segCheck.segmentName}: %.0f / 50 ft straight".format(Units.ft(segCheck.straightM))) + "  $sp  $tilt"
        h.passTv.setTextColor(when { !recorder.scaleMode || !recorder.framesWanted -> android.graphics.Color.rgb(255, 170, 0); segCheck.good -> android.graphics.Color.rgb(90, 230, 120); else -> android.graphics.Color.WHITE })
    }
    /** 0.15.0-scale: checklist "New segment": resets the run counters (the name stays for editing). */
    private fun newSegment() {
        segCheck.newSegment()
        log("new capture segment: ${segCheck.segmentName}")
        hud?.setSegmentGood(false); updateSegmentUi()
    }
    /** 0.15.0-scale: big-text checklist readouts (panel only — no text layout while it is closed). */
    private fun updateSegmentUi() {
        val h = hud ?: return
        if (!h.isPanelOpen) return
        if (!h.segmentNameEt.hasFocus() && h.segmentNameEt.text.toString() != segCheck.segmentName) h.segmentNameEt.setText(segCheck.segmentName)   // 0.15.5
        h.segDistTv.text = "DISTANCE " + Units.dist(segCheck.distanceM)
        h.segSpeedTv.text = "SPEED " + Units.speed(segCheck.speedMs)
        h.segTiltTv.text = "TILT " + (if (segCheck.tiltDeg.isFinite()) "%.0f\u00b0".format(segCheck.tiltDeg) else "--\u00b0")
        h.setSegmentGood(segCheck.good)
    }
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

    /** VID-1b: one overlay checkbox flip (prefs remembered, one log line, like camRec). */
    private fun toggleOverlay(key: String, name: String, defaultOn: Boolean) {
        val on = !prefs.getBoolean(key, defaultOn)
        prefs.edit().putBoolean(key, on).apply()
        log("lab overlay: $name " + if (on) "ON" else "off"); refreshButtons()
    }

    private fun refreshButtons() = runOnUiThread {
        if (!::engageBtn.isInitialized || !::rthBtn.isInitialized || !::fenceTv.isInitialized) return@runOnUiThread
        engageBtn.text = if (pilot.engaged) "ENGAGED: ${pilot.mode}" else "ENGAGE (hover)"
        avoidBtn.text = "Avoid: " + if (pilot.avoid) "ON" else "off"
        recBtn.text = "Record: " + (if (recorder.recording) "ON" else "off") + (if (recorder.framesWanted) " (+f)" else "")   // (+f) = REC-1 frames armed
        recFramesBtn?.text = "Rec frames: " + when { !recorder.framesWanted -> "off"; recorder.scaleMode -> "SCALE"; else -> "REC-1" }   // 0.15.0-scale: 3-state label
        hud?.panelCamRecBtn?.text = "Drone camera: record video on the drone: " + if (prefs.getBoolean("camrec", true)) "ON" else "off"   // VID-1a
        val ov = OverlayChoices.from(prefs)   // VID-1b: the four overlay checkboxes, glyph state straight from prefs
        hud?.panelOvWorldBtn?.text = OverlayChoices.label("3-D world overlay", ov.world)
        hud?.panelOvInfoBtn?.text = OverlayChoices.label("flight info (ft/mph)", ov.info)
        hud?.panelOvDepthBtn?.text = OverlayChoices.label("AI depth panel", ov.depth)
        hud?.panelOvBlurBtn?.text = OverlayChoices.label("blur people", ov.blur)
        val gLinked = GimbalPresets.enabled(dji != null && link === dji)   // 0.15.0-scale: gimbal buttons show the honest link state
        hud?.panelGimbal0Btn?.text = GimbalPresets.label(0, gLinked)
        hud?.panelGimbalM20Btn?.text = GimbalPresets.label(GimbalPresets.FLIGHT_DEG, gLinked)
        hud?.panelFramesMobileBtn?.text = "Upload frames on mobile data: " + if (Uploads.framesOnMobile(this)) "ON" else "off"
        hud?.panelWorldBtn?.text = "World view: " + if (LiveMap.worldView) "ON" else "off"
        hud?.panelLiveBtn?.text = "Live 3-D map: " + if (LiveMap.enabled) "ON" else "off"
        hud?.panelBatteryBtn?.text = if (batteryUnrestricted()) "Battery: unrestricted (needed for background flight/uploads)" else "Battery: RESTRICTED - tap to allow background flight/uploads"
        boxesBtn.text = "Boxes: " + if (overlay.showBoxes) "ON" else "off"
        hud?.panelTacBtn?.text = "HUD: " + if (tac?.enabled_ == true) "ON" else "off"
        trackBtn.text = "Track: " + if (overlay.showTrack) "ON" else "off"
        distTv.text = "Follow at ${pilot.followFt.toInt()} ft"
        fenceTv.text = "Fence: ${Units.dist(pilot.fenceM.toDouble())}"
        overlay.postInvalidate()
        rthBtn.text = if (pilot.tele?.goingHome == true) "Cancel return" else "Return home"
        hud?.rthNeedsHold = pilot.tele?.goingHome != true      // starting RTH = hold; cancelling it = one tap
        updateAnnunciator()
        if (::statusTv.isInitialized) statusTv.text = statusBase + simTag()   // keeps "FC-SIM ON" honest on every refresh
        hud?.let { it.recDotTv.visibility = if (recorder.recording) View.VISIBLE else View.INVISIBLE }
        updateRealBanner()
    }

    // ---------------- NS-N0 field build: REAL FLIGHT arm / disarm ----------------
    private val realHandler = android.os.Handler(android.os.Looper.getMainLooper())
    private var realDisarmShownMs = 0L
    private val realTick = object : Runnable { override fun run() {
        val d = dji
        if (d != null && d.realGate.armed) { d.realGuard(); updateRealBanner(); if (d.realGate.armed) realHandler.postDelayed(this, 500) }
        else updateRealBanner()
    } }

    private fun updateRealBanner() {
        val h = hud ?: return
        val g = dji?.realGate
        val t = pilot.tele
        mapPage?.setRealAircraft(realAircraft)
        h.autopilotBtn.visibility = if (Autopilot.buttonVisible(dji != null && link === dji, t?.flying == true, dji?.simGate?.simConfirmed == true)) View.VISIBLE else View.GONE
        if (g != null && g.armed) {
            h.autopilotBtn.text = (if (pilot.mode == Mode.ROUTE) "ROUTE" else "HOVER") + " - " + (pilot.profile ?: apProfile).label
            h.realBannerTv.text = "AUTOPILOT ON - ${(pilot.profile ?: apProfile).label.uppercase()}\nSTOP / volume key / any stick = give control back"
            h.realBannerTv.visibility = View.VISIBLE
        } else {
            h.autopilotBtn.text = "AUTOPILOT"
            val why = g?.lastDisarmReason ?: ""
            if (why.isNotEmpty() && System.currentTimeMillis() - realDisarmShownMs < 20_000L) {
                h.realBannerTv.text = "AUTOPILOT OFF - remote has the aircraft\n$why"; h.realBannerTv.visibility = View.VISIBLE
            } else h.realBannerTv.visibility = View.GONE
        }
    }

    /** The gate closed on its own (UI thread): release the stick, say why, buzz. */
    private fun onRealDisarmed(why: String) {
        realDisarmShownMs = System.currentTimeMillis()
        takeoffWaitToken++; pilot.stop("REAL FLIGHT disarmed: $why"); pcLink?.stopAll("REAL FLIGHT disarmed")
        recorder.event("real-flight", "disarmed: $why")
        log("AUTOPILOT OFF: $why -> remote sticks have the aircraft")
        hud?.performHapticFeedback(android.view.HapticFeedbackConstants.LONG_PRESS)
        updateRealBanner()
    }

    private fun blockedDialog(title: String, lines: List<String>) {
        log("$title: " + lines.joinToString("; "))
        AlertDialog.Builder(this).setTitle(title).setMessage(lines.joinToString("\n\n")).setPositiveButton("OK", null).show()
    }

    /** 0.13.23-field: relative obstacle guard for REAL autopilot flight (default OFF, remembered). */
    private var apObstacleGuard: Boolean
        get() = prefs.getBoolean("apObstacleGuard", ObstacleGuard.DEFAULT_REAL)
        set(v) { prefs.edit().putBoolean("apObstacleGuard", v).apply() }

    /** 0.13.18-field autopilot speed profile, remembered (default Normal). */
    private var apProfile: FlightProfile
        get() = FlightProfile.fromName(prefs.getString("apProfile", null))
        set(v) { prefs.edit().putString("apProfile", v.name).apply() }

    /** 0.13.18-field: the ONE big AUTOPILOT button -> chooser: profile toggles (one tap) + [Hover here] [Fly a saved route] [Cancel]. */
    // ---------------- 0.15.6 live upload + video watchdog ----------------
    private var lastVideoBytes = 0L; private var videoStallSince = 0L; private var videoRetries = 0; private var lastVideoRetryMs = 0L
    private fun liveAndVideoTick() {
        if (recorder.recording) Uploads.liveTick(applicationContext, recorder.currentLogFile())
        val d = dji ?: return
        if (link !== d || !d.preflightInputs().linkUp) { videoStallSince = 0L; videoRetries = 0; return }
        val now = System.currentTimeMillis(); val b = d.videoBytes
        if (b != lastVideoBytes) { lastVideoBytes = b; videoStallSince = 0L; if (videoRetries > 0) { log("video back"); videoRetries = 0 }; return }
        if (videoStallSince == 0L) { videoStallSince = now; return }
        // aircraft linked but no video bytes for 5 s: re-attach the video feed (up to 6 tries, 10 s apart), then say so
        if (now - videoStallSince >= 5000 && now - lastVideoRetryMs >= 10_000 && videoRetries < 6) {
            lastVideoRetryMs = now; videoRetries++
            log("no video for ${(now - videoStallSince) / 1000}s - reconnecting the video (try $videoRetries)")
            recorder.event("video-retry", videoRetries.toString())
            d.reattachVideo(if (tex.isAvailable) tex.surfaceTexture else null, tex.width, tex.height)
            if (videoRetries == 6) blockedDialog("No video from the aircraft", listOf("The app tried 6 times. Unplug the phone from the remote for 5 s and plug it back in; if that fails, restart the remote and the aircraft."))
        }
    }

    // ---------------- 0.15.2 PRE-FLIGHT checks ----------------
    private var checksRefresh: (() -> Unit)? = null
    /** Items + the VID-1a camera problem (WARN level: an amber note in CHECKS, never an autopilot blocker). */
    private fun pfItems(d: DjiLink) = Preflight.items(d.preflightInputs().copy(camProblem = camProblem))
    private fun updateChecks() {
        val h = hud ?: return
        val d = dji
        if (d == null || link !== d) { h.checksBtn.visibility = View.GONE; return }
        h.checksBtn.visibility = View.VISIBLE
        val items = pfItems(d)
        h.setChecks(Preflight.buttonText(items), Preflight.worst(items))
        checksRefresh?.invoke()
    }

    /** One screen with every pre-flight item (green / amber / red / grey) and the ground-only compass calibration. Display only. */
    private fun checksDialog() {
        val d = dji ?: return blockedDialog("Pre-flight checks", listOf("Connect the aircraft first"))
        val dp = resources.displayMetrics.density
        val box = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding((18 * dp).toInt(), (8 * dp).toInt(), (18 * dp).toInt(), (8 * dp).toInt()) }
        val list = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        val calTv = TextView(this).apply { textSize = 16f; setTextColor(android.graphics.Color.WHITE); setPadding(0, (10 * dp).toInt(), 0, (6 * dp).toInt()) }
        val calBtn = Button(this).apply { isAllCaps = false; textSize = 16f }
        val scroll = android.widget.ScrollView(this).apply { addView(list) }
        box.addView(scroll, LinearLayout.LayoutParams(-1, 0, 1f)); box.addView(calTv); box.addView(calBtn, LinearLayout.LayoutParams(-1, (56 * dp).toInt()))
        fun color(l: Preflight.Level) = when (l) { Preflight.Level.OK -> android.graphics.Color.rgb(60, 200, 90); Preflight.Level.WARN -> android.graphics.Color.rgb(255, 170, 0)
            Preflight.Level.BAD -> android.graphics.Color.rgb(255, 70, 70); Preflight.Level.UNKNOWN -> android.graphics.Color.rgb(160, 160, 160) }
        fun paint() {
            val items = pfItems(d)
            list.removeAllViews()
            items.forEach { it ->
                list.addView(TextView(this).apply {
                    textSize = 16f; setTextColor(color(it.level)); setPadding(0, (6 * dp).toInt(), 0, 0)
                    text = (when (it.level) { Preflight.Level.OK -> "\u2713 "; Preflight.Level.WARN -> "! "; Preflight.Level.BAD -> "\u2717 "; Preflight.Level.UNKNOWN -> "? " }) +
                        "${it.label}: ${it.text}" + if (it.fix.isNotBlank() && it.level != Preflight.Level.OK) "\n    \u2192 ${it.fix}" else ""
                })
            }
            val calibrating = d.preflightInputs().compassCalibrating || d.compassCalState in setOf("HORIZONTAL", "VERTICAL")
            calTv.text = if (d.compassCalState.isNotBlank()) Preflight.calText(d.compassCalState) else "Compass calibration: on the ground, motors off, away from metal and cars."
            calBtn.text = if (calibrating) "Stop compass calibration" else "Calibrate compass"
        }
        calBtn.setOnClickListener {
            val calibrating = d.preflightInputs().compassCalibrating || d.compassCalState in setOf("HORIZONTAL", "VERTICAL")
            if (calibrating) { d.stopCompassCalibration { ok, m -> runOnUiThread { log("compass calibration stop: $m"); paint() } }; return@setOnClickListener }
            val why = Preflight.calibrationBlockers(d.preflightInputs().linkUp, d.isFlying(), d.motorsOn())
            if (why.isNotEmpty()) return@setOnClickListener blockedDialog("Can't calibrate the compass now", why)
            recorder.event("compass-cal", "start")
            d.startCompassCalibration { ok, m -> runOnUiThread { log("compass calibration: " + if (ok) "started - follow the steps on screen" else "FAILED to start: $m"); paint() } }
        }
        paint()
        val dlg = AlertDialog.Builder(this).setTitle("Pre-flight checks").setView(box).setPositiveButton("Close", null).create()
        checksRefresh = { runOnUiThread { if (dlg.isShowing) paint() } }
        dlg.setOnDismissListener { checksRefresh = null }
        dlg.show()
        dlg.window?.setLayout((resources.displayMetrics.widthPixels * 0.9).toInt(), (resources.displayMetrics.heightPixels * 0.85).toInt())
    }

    private fun autopilotTap() {
        val d = dji ?: return blockedDialog("Autopilot can't start", listOf("Connect the aircraft first"))
        val dp = resources.displayMetrics.density
        val box = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding((20 * dp).toInt(), (8 * dp).toInt(), (20 * dp).toInt(), 0) }
        val row = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        val toggles = FlightProfile.values().map { p -> Button(this).apply { text = p.label; isAllCaps = false } }
        fun paint() { val cur = apProfile; toggles.forEachIndexed { k, b -> val on = FlightProfile.values()[k] == cur
            b.setBackgroundColor(if (on) android.graphics.Color.rgb(0, 120, 215) else android.graphics.Color.rgb(70, 70, 70)); b.setTextColor(android.graphics.Color.WHITE) } }
        toggles.forEachIndexed { k, b ->
            b.setOnClickListener { val p = FlightProfile.values()[k]; apProfile = p; paint()
                if (d.realGate.armed) { pilot.applyProfile(p); recorder.event("real-flight", "profile ${p.name}"); refreshButtons() } }
            row.addView(b, LinearLayout.LayoutParams(0, (52 * dp).toInt(), 1f).apply { setMargins((3 * dp).toInt(), 0, (3 * dp).toInt(), 0) })
        }
        paint(); box.addView(row)
        val guardBtn = Button(this).apply { isAllCaps = false; textSize = 13f; setTextColor(android.graphics.Color.WHITE) }
        fun paintGuard() { val on = apObstacleGuard
            guardBtn.text = ObstacleGuard.LABEL + ": " + (if (on) "ON" else "OFF")
            guardBtn.setBackgroundColor(if (on) android.graphics.Color.rgb(0, 120, 215) else android.graphics.Color.rgb(70, 70, 70)) }
        guardBtn.setOnClickListener { apObstacleGuard = !apObstacleGuard; pilot.realObstacleGuard = apObstacleGuard; paintGuard()   // applies at once
            if (d.realGate.armed) { log(ObstacleGuard.engageLog(true, apObstacleGuard)!!); recorder.event("real-flight", "obstacle guard ${if (apObstacleGuard) "ON" else "OFF"}") } }
        paintGuard(); box.addView(guardBtn, LinearLayout.LayoutParams(-1, (48 * dp).toInt()).apply { topMargin = (8 * dp).toInt() })
        var dlg: AlertDialog? = null
        fun big(label: String, onTap: () -> Unit) = Button(this).apply { text = label; isAllCaps = false; textSize = 17f
            setOnClickListener { dlg?.dismiss(); onTap() } }
        box.addView(big(Autopilot.HOVER_LABEL) { autopilotStart(d, Autopilot.Choice.HOVER, null) }, LinearLayout.LayoutParams(-1, (60 * dp).toInt()).apply { topMargin = (10 * dp).toInt() })
        box.addView(big(Autopilot.ROUTES_LABEL) { pickSavedRoute(d) }, LinearLayout.LayoutParams(-1, (60 * dp).toInt()))
        box.addView(big(Autopilot.CANCEL_LABEL) { }, LinearLayout.LayoutParams(-1, (52 * dp).toInt()))
        dlg = AlertDialog.Builder(this).setTitle(if (d.realGate.armed) "Autopilot is ON" else "Autopilot").setView(box).show()
    }

    /** Loaded map plan first (if it has waypoints), then every saved plan; one tap starts it. */
    private fun pickSavedRoute(d: DjiLink) {
        val store = PlanStore(java.io.File(filesDir, "plans"))
        val saved = runCatching { store.names() }.getOrDefault(emptyList()).mapNotNull { n -> runCatching { store.load(n) }.getOrNull() }
        val rows = Autopilot.routeRows(navPlan, saved)
        if (rows.isEmpty()) return blockedDialog("No saved routes", listOf(Autopilot.NO_ROUTES))
        AlertDialog.Builder(this).setTitle("Fly a saved route (${apProfile.label})")
            .setItems(rows.map { it.label }.toTypedArray()) { _, which -> rows.getOrNull(which)?.let { autopilotStart(d, Autopilot.Choice.ROUTE, it.plan) } }
            .setNegativeButton("Cancel", null).show()
    }

    private fun autopilotStart(d: DjiLink, c: Autopilot.Choice, chosen: RoutePlan?) {
        val plan = chosen?.let { Autopilot.realPlan(it) }
        val why = Autopilot.startBlockers(c, d.realGate, d.realInputs(), plan, pcLink?.engaged == true) +
            Preflight.autopilotBlockers(pfItems(d))   // 0.15.2: red pre-flight items (compass error, DJI warnings) block too
        if (why.isNotEmpty()) return blockedDialog(if (c == Autopilot.Choice.ROUTE) "Can't fly this route" else "Can't hover here", why.distinct())
        if (!d.realGate.armed) {
            val r = d.realGate.arm(d.realInputs())
            if (!r.ok) return blockedDialog("Autopilot can't start", r.blockers)
            val restart = recorder.recording && !recorder.framesWanted
            prefs.edit().putBoolean("recframes", true).apply(); recorder.framesWanted = true
            if (restart) { recorder.stop(); autoRecState.manualStopped() }
            if (!recorder.recording) { recorder.start(); autoRecState.autopilotStarted() }   // 0.15.6: stops itself after landing
            recorder.event("real-flight", "armed (autopilot ${c.name}, ${apProfile.name})")
            realHandler.removeCallbacks(realTick); realHandler.postDelayed(realTick, 500)
        }
        pilot.applyProfile(apProfile)      // profile caps + no horizontal fence for this flight (DJI's limits are the backstop)
        pilot.realObstacleGuard = apObstacleGuard
        ObstacleGuard.engageLog(true, apObstacleGuard)?.let { log(it); recorder.event("real-flight", it) }   // "obstacle guard: OFF (relative guard disabled in real flight)"
        // 0.15.1: autopilot (hover or route) always flies with the camera at the fixed flight angle, same as the training
        // recordings. Gimbal ONLY (DjiLink.setGimbalPitch -> Gimbal.rotate ABSOLUTE_ANGLE); a failure is logged, never blocks.
        recorder.event("gimbal-flight", GimbalPresets.eventInfo(GimbalPresets.FLIGHT_DEG))
        d.setGimbalPitch(GimbalPresets.FLIGHT_DEG) { ok, m -> runOnUiThread { log("AUTOPILOT: camera to ${GimbalPresets.FLIGHT_DEG}\u00b0 " + if (ok) "ok" else "FAILED: $m") } }
        val go = {
            if (c == Autopilot.Choice.ROUTE && plan != null) {
                navPlan = plan; mapPage?.setPlan(plan)          // the map shows what is being flown
                pilot.startRoute(plan) { ok, msg -> runOnUiThread {
                    if (ok) log("AUTOPILOT: flying route '${plan.name}' (${apProfile.label})") else blockedDialog("Can't fly this route", listOf(msg))
                    updateMapRouteUi(); refreshButtons() } }
            } else { pilot.setMode(Mode.HOLD); log("AUTOPILOT: hovering here") }
            refreshButtons()
        }
        if (pilot.engaged) { go(); return }
        pilot.engage { ok, m -> runOnUiThread {
            if (ok) { pilot.applyProfile(apProfile); go() }   // engage() resets the safety slew; re-apply so the profile config is live
            else { d.realGate.disarm("could not take control: $m"); realDisarmShownMs = System.currentTimeMillis(); blockedDialog("Autopilot can't take control", listOf(m)); refreshButtons() }
        } }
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
        val l: FlightLink = if (sim) {
            tex.visibility = View.GONE; simImg.visibility = View.VISIBLE
            SimLink(simHostNow().also { prefs.edit().putString("simHost", it).apply() })   // remembered across launches
        } else {
            tex.visibility = View.VISIBLE; simImg.visibility = View.GONE
            DjiLink(applicationContext).also { d ->
                dji = d
                LiveMap.reset(); LiveMap.recorder = recorder; LiveMap.linked = true       // INT-1: a fresh map for each link
                FlightService.start(this)                         // 0.13.19-field: persistent notification + STOP whenever the aircraft is linked
                pilot.realGate = d.realGate                       // NS-N0 field build: DISARMED at every start
                pilot.onRealRouteDone = { runOnUiThread { FlightService.notifyInfo(this, "Route done - hovering, take the sticks", "Autopilot released the aircraft at the end of the route."); refreshButtons() } }
                d.onRealDisarm = { why -> runOnUiThread { onRealDisarmed(why) } }
                d.onDiagnostics = { list -> recorder.event("diag", if (list.isEmpty()) "none" else list.joinToString(" | ") { "${it.code} ${it.type}: ${it.reason}" }) }
                d.onCompassCal = { st -> recorder.event("compass-cal", st); runOnUiThread { log("compass: " + Preflight.calText(st)); checksRefresh?.invoke() } }
                d.onSimEvent = { kind, latMs, detail ->
                    recorder.simEvent(kind, latMs, detail)
                    Diag.d("sim", "$kind ${latMs}ms: $detail")
                    runOnUiThread { log("fc-sim $kind: $detail") }
                }
                d.onYuv = yuv@{ fmt, buf, w, h ->
                    if (isFinishing || isDestroyed) return@yuv
                    LiveMap.onYuv(buf, w, h)                               // INT-1: grey frame for parallax (cheap, Y plane only; runs off-screen too)
                    // REC-1: frame capture sits BEFORE the preview thermal skip so recording keeps its 5 Hz even when
                    // preview is throttled. frameMs is stamped at arrival (the SDK YUV callback carries no timestamp).
                    if (recorder.framesWanted && recorder.frames.gate()) {
                        val fMs = System.currentTimeMillis()
                        val ff = YuvConverter.toRgb(fmt, buf, w, h, 960, 540) { s -> Diag.d("vision", s) }
                        if (ff != null) recorder.frames.offer(ff, fMs)
                    }
                    val now = System.currentTimeMillis()
                    // preview/vision up to ~20 fps; eased off automatically when the phone reports heat (PowerManager thermal status)
                    if (now - lastFrameMs < (if (thermal >= 3) 140 else if (thermal >= 2) 90 else 50)) return@yuv
                    lastFrameMs = now
                    val f = YuvConverter.toRgb(fmt, buf, w, h, 640, 360) { s -> Diag.d("vision", s) } ?: return@yuv
                    engine.submit(f)
                    // With the SDK's YUV callback on, its own surface stops drawing, so show our converted frame as the preview.
                    showPreview(f)
                }
                if (tex.isAvailable) d.setPreviewSurface(tex.surfaceTexture!!, tex.width, tex.height)
                tex.surfaceTextureListener = object : TextureView.SurfaceTextureListener {
                    override fun onSurfaceTextureAvailable(st: SurfaceTexture, w: Int, h: Int) { d.setPreviewSurface(st, w, h) }
                    override fun onSurfaceTextureSizeChanged(st: SurfaceTexture, w: Int, h: Int) {}
                    // 0.13.19-field: the preview surface dies when the app leaves the screen. Move the decoder to an offscreen
                    // SurfaceTexture first, so the YUV callback (recording frames + vision + depth) keeps running in the background.
                    override fun onSurfaceTextureDestroyed(st: SurfaceTexture): Boolean { d.useOffscreenSurface(); return true }
                    override fun onSurfaceTextureUpdated(st: SurfaceTexture) {}
                }
            }
        }
        l.onLog = { s -> Diag.d("link", s); runOnUiThread { log(s) } }
        l.onSticks = { lx, ly, rx, ry ->
            recorder.sticks(lx, ly, rx, ry)
            if ((pilot.engaged || pcLink?.engaged == true) && maxOf(Math.abs(lx), Math.abs(ly), Math.abs(rx), Math.abs(ry)) > 0.25f) {
                takeoffWaitToken++; pilot.stop("remote stick moved"); pcLink?.stopAll("remote stick moved")
            }
        }
        l.onTelemetry = { t ->
            pilot.tele = t
            if (l === dji) LiveMap.onTelemetry(t)                          // INT-1: real aircraft only
            updateCamRates(t)
            autoRecState.autoRecord(t)   // auto-record each flight (ownership lives in AutoRecordState)
            recorder.telemetry(t)
            // 0.15.0-scale: the capture checklist runs on the SAME telemetry stream, only while SCALE capture is armed.
            if (recorder.framesWanted) {   // 0.15.5: the checklist runs in any frames mode (it showed "--" on REC-1)
                val segGood = segCheck.feed(t)
                if (segGood != null) { recorder.event("segment-good", segGood); runOnUiThread { log("SEGMENT GOOD: $segGood"); updateSegmentUi() } }
            }
            if (now0154(t)) runOnUiThread { updatePassLine() }
            server.publish(t)
            pcLink?.onTelemetry(t)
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
                        "alt %.0f ft  v(N,E,D) %.1f %.1f %.1f mph  yaw %.0f  batt %d%%  gimbal %.0f  sats %d  %s%s\ncmd fwd %.2f right %.2f down %.2f m/s yaw %.0f%s",
                        Units.ft(t.altM), Units.mph(t.velN), Units.mph(t.velE), Units.mph(t.velD), t.yaw, t.batteryPct, t.gimbalPitch, t.sats, if (t.flying) "FLYING" else "on ground", if (t.goingHome) " RTH" else "",
                        pilot.lastCmd.fwd, pilot.lastCmd.right, pilot.lastCmd.down, pilot.lastCmd.yawRate,
                        dji?.let { "   video ${it.videoPackets}" } ?: "")
                    updateFlyChrome(t)
                    updateSegmentUi()   // 0.15.0-scale: checklist readouts ride the same ~5 Hz UI throttle
                }
                refreshButtons()
            }
        }
        l.onFrame = frame@{ bmp ->
            if (isFinishing || isDestroyed) return@frame
            // REC-1: sim frames arrive already decoded — record the Bitmap as-is at arrival time (same 5 Hz gate).
            if (recorder.framesWanted && recorder.frames.gate()) recorder.frames.offer(bmp, System.currentTimeMillis())
            runOnUiThread { simImg.setImageBitmap(bmp) }
            val now = System.currentTimeMillis()
            if (now - lastFrameMs >= 90) { lastFrameMs = now; engine.submit(YuvConverter.fromBitmap(bmp, 640, 360)) }
        }
        link = l; pilot.link = l
        setStatus("${l.name}: starting")
        l.connect()
        statusTv.postDelayed(object : Runnable { override fun run() {
            if (link === l) { autoRecState.watchdog(); updateAnnunciator(); updateChecks(); liveAndVideoTick(); setStatus("${l.name}: ${l.status}" + if (hud == null) "   mode ${pilot.mode}" else ""); updateMapRouteUi(); statusTv.postDelayed(this, 1000) } } }, 1000)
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
        if (dyaw > 180.0) dyaw -= 360.0; if (dyaw < -180.0) dyaw += 360.0
        val a = dt / (dt + 0.5)                                                   // ~500 ms EMA time constant
        camYawRate += (dyaw / dt - camYawRate) * a
        camPitchRate += ((t.gimbalPitch - camRatePitch) / dt - camPitchRate) * a
        camRateYaw = t.yaw; camRatePitch = t.gimbalPitch
        engine.yawRateDegS = camYawRate; engine.gimbalPitchRateDegS = camPitchRate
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
        if (keyCode == KeyEvent.KEYCODE_VOLUME_DOWN || keyCode == KeyEvent.KEYCODE_VOLUME_UP) { takeoffWaitToken++; pilot.stop("volume key"); pcLink?.stopAll("volume key"); return true }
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
        // 0.13.19-field: leaving the screen stops NOTHING (flight, recording, vision via the offscreen decoder, PC link, uploads).
        super.onPause(); autoRecState.pause(); mapPage?.pauseMap()
        val st = lifeState()
        Diag.d("bg", "app left the screen: " + AppLifecycle.onLeaveScreen(st).joinToString())
        val svcUp = if (AppLifecycle.serviceNeeded(st) || awaitingTakeoff) FlightService.start(this).isSuccess else true
        if (pilot.engaged || awaitingTakeoff) {
            Diag.d("bg", "app left the screen while flying (${pilot.mode}) - continuing in background")
            val svc = svcUp
            if (dji?.realGate?.armed == true) when (Autopilot.onLeaveScreen(svc)) {
                // the pilot thread + FlightService (wake lock) keep flying: real autopilot continues, the gate checks keep running at 20 Hz
                Autopilot.LeaveAction.CONTINUE -> log("AUTOPILOT continues in the background (notification STOP available)")
                Autopilot.LeaveAction.HOLD_KEEP_CONTROL -> { pilot.setMode(Mode.HOLD); FlightService.notifyInfo(this, "Autopilot holding - app in background", "Open Drone Relay or move a stick to take over.") }
            }
        }
        // (0.13.19-field: the PC link is NOT stopped here any more; it keeps its own 1 s watchdog)
    }
    /** Back on screen: same Activity instance, so the UI simply reattaches to the running pilot/recorder/links. No re-arm, no restart. */
    override fun onResume() { super.onResume(); mapPage?.resumeMap(); if (Uploads.serviceWanted()) FlightService.start(this); Diag.d("bg", "back on screen: " + AppLifecycle.onReturn(lifeState()).joinToString()); refreshButtons() }

    private fun lifeState() = AppLifecycle.State(linked = dji != null && link === dji, engaged = pilot.engaged || pcLink?.engaged == true,
        recording = recorder.recording, uploading = Uploads.serviceWanted(), armed = dji?.realGate?.armed == true)

    // ---- 0.13.20-field: battery optimisation (Samsung freezes background apps: flight + uploads need "unrestricted")
    private fun batteryUnrestricted(): Boolean = runCatching { (getSystemService(POWER_SERVICE) as android.os.PowerManager).isIgnoringBatteryOptimizations(packageName) }.getOrDefault(false)
    private fun openBatterySettings() {
        val i = if (!batteryUnrestricted()) android.content.Intent(android.provider.Settings.ACTION_REQUEST_IGNORE_BATTERY_OPTIMIZATIONS, android.net.Uri.parse("package:$packageName"))
                else android.content.Intent(android.provider.Settings.ACTION_IGNORE_BATTERY_OPTIMIZATION_SETTINGS)
        runCatching { startActivity(i) }.onFailure { runCatching { startActivity(android.content.Intent(android.provider.Settings.ACTION_IGNORE_BATTERY_OPTIMIZATION_SETTINGS)) } }
    }
    /** One-time prompt on first launch of 0.13.20-field (only if not already exempt). */
    private fun batteryPromptOnce() {
        if (batteryUnrestricted() || prefs.getBoolean("battPrompted", false)) return
        prefs.edit().putBoolean("battPrompted", true).apply()
        AlertDialog.Builder(this).setTitle("Allow background running")
            .setMessage("Drone Relay keeps flying, recording and uploading while you use other apps. Android/Samsung may freeze it unless battery use is 'Unrestricted'.\n\nAllow it now? (You can change it later in Settings > Battery.)")
            .setPositiveButton("Allow") { _, _ -> openBatterySettings() }.setNegativeButton("Not now", null).show()
    }
    override fun onDestroy() { takeoffWaitToken++; pilot.stop("app closing"); pcLink?.stop(); camRecHandler.removeCallbacksAndMessages(null); recorder.stop(); engine.stop(); mapPage?.cancelTileSave(); tone?.release(); if (android.os.Build.VERSION.SDK_INT >= 29) runCatching { thermalListener?.let { (getSystemService(POWER_SERVICE) as android.os.PowerManager).removeThermalStatusListener(it) } }; thermalListener = null; super.onDestroy(); link?.disconnect(); server.stop() }
}
