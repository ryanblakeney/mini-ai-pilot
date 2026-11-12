package com.ryan.dronerelay

import android.Manifest
import android.app.AlertDialog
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
import java.text.SimpleDateFormat
import java.util.*

/**
 * Drone Relay: connection, live video with detections, and the flight controls.
 * Safety design: STOP (on screen, or either volume key) always works, releases the aircraft back to the remote's sticks, and the
 * app also stops if it leaves the screen, loses telemetry, or sees the remote's sticks move. Nothing flies until ENGAGE is confirmed.
 */
class MainActivity : AppCompatActivity() {
    private lateinit var statusTv: TextView
    private lateinit var telemTv: TextView
    private lateinit var visionTv: TextView
    private lateinit var logTv: TextView
    private lateinit var tex: TextureView
    private lateinit var simHost: EditText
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
    private val prefs by lazy { getSharedPreferences("relay", MODE_PRIVATE) }
    private var link: FlightLink? = null
    private var dji: DjiLink? = null
    private var statusBase = ""   // current status line WITHOUT the FC-SIM tag, so refreshButtons can re-render it
    private val server = TelemetryServer()
    private var pcLink: PcLink? = null
    private val logLines = ArrayDeque<String>()
    private var lastUi = 0L
    private var lastFrameMs = 0L
    private lateinit var pilot: Pilot
    private lateinit var engine: PerceptionEngine
    private lateinit var recorder: Recorder
    private var airSince: Long? = null; private var groundSince = 0L; private var autoRec = false; private val autoRecDone = false

    override fun onCreate(b: Bundle?) {
        super.onCreate(b)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.ACCESS_FINE_LOCATION, Manifest.permission.ACCESS_COARSE_LOCATION), 1)
        Range.c = prefs.getFloat("rangeC", Range.c)
        pilot = Pilot({ s -> Diag.d("pilot", s); runOnUiThread { log(s) } }, { refreshButtons() })
        recorder = Recorder(applicationContext) { s -> Diag.d("rec", s); runOnUiThread { log(s) } }
        pilot.recorder = recorder
        pilot.followFt = prefs.getFloat("followFt", 15f)
        pilot.setFenceM(prefs.getFloat("fenceM", 40f))   // stored geofence applied before anything can fly
        pilot.policy = PolicyBehavior(filesDir) { s -> Diag.d("policy", s); runOnUiThread { log(s) } }
        engine = PerceptionEngine(applicationContext, { s -> Diag.d("vision", s); runOnUiThread { log(s) } }) { tracks, dets, ob, stats ->
            pilot.onPerception(tracks, ob)
            overlay.tracks = tracks; overlay.dets = dets; overlay.targetId = pilot.targetId; overlay.goalFt = pilot.followFt
            runOnUiThread { visionTv.text = stats + (ob?.let { "  obstacle F%.2f L%.2f R%.2f".format(it.front, it.left, it.right) } ?: "  (no depth)"); overlay.invalidate() }
        }
        engine.start()

        val root = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(16, 24, 16, 8); setBackgroundColor(Color.rgb(24, 24, 28)) }
        statusTv = TextView(this).apply { textSize = 17f; text = "Drone Relay 0.6.2-dev" ; setTextColor(Color.WHITE) }
        telemTv = TextView(this).apply { textSize = 12f; typeface = android.graphics.Typeface.MONOSPACE; setTextColor(Color.LTGRAY) }
        visionTv = TextView(this).apply { textSize = 12f; setTextColor(Color.LTGRAY) }
        root.addView(statusTv); root.addView(telemTv); root.addView(visionTv)

        val video = AspectFrame(this)
        tex = TextureView(this); video.addView(tex, FrameLayout.LayoutParams(-1, -1))
        simImg = ImageView(this).apply { visibility = View.GONE }; video.addView(simImg, FrameLayout.LayoutParams(-1, -1))
        overlay = Overlay(this) { nx, ny -> pickTarget(nx, ny) }; video.addView(overlay, FrameLayout.LayoutParams(-1, -1))
        overlay.showBoxes = prefs.getBoolean("boxes", true); overlay.showTrack = prefs.getBoolean("track", true)
        root.addView(video, LinearLayout.LayoutParams(-1, -2))

        fun row(vararg v: View) = LinearLayout(this).apply { v.forEach { addView(it, LinearLayout.LayoutParams(0, -2, 1f)) } }
        fun btn(t: String, f: () -> Unit) = Button(this).apply { text = t; textSize = 12f; isAllCaps = false; setOnClickListener { f() } }
        simHost = EditText(this).apply { hint = "laptop IP (sim)"; textSize = 12f }
        val aircraftBtn = btn("Aircraft") { start(false) }
        aircraftBtn.setOnLongClickListener { devSimDialog(); true }   // DEV: FC-simulator bench dialog (props-off only)
        root.addView(row(aircraftBtn, btn("Simulator") { start(true) }, simHost))
        engageBtn = btn("ENGAGE (hover)") { confirmEngage() }
        avoidBtn = btn("Avoid: off") { pilot.avoid = !pilot.avoid; refreshButtons() }
        recBtn = btn("Record: off") { if (recorder.recording) recorder.stop() else recorder.start(); refreshButtons() }
        root.addView(row(engageBtn, btn("Hold") { needEngaged { pilot.setMode(Mode.HOLD) } }, btn("Policy") { needEngaged { pilot.setMode(Mode.POLICY) } }))
        root.addView(row(btn("Follow person") { follow(0) }, btn("Follow bike") { follow(1) }, btn("Follow car") { follow(2) }, btn("Look around") { needEngaged { pilot.setMode(Mode.SCAN) } }))
        rthBtn = btn("Return home") { rth() }
        root.addView(row(btn("Take off") { confirm("Take off?", "The aircraft will take off and hover. Area clear, props on?") { link?.takeoff { ok, m -> log("takeoff: $m") } } },
            btn("Land") { confirm("Land now?", "The aircraft will descend and land where it is.") { pilot.stop("landing"); link?.land { ok, m -> log("land: $m") } } }, rthBtn))
        boxesBtn = btn("Boxes") { overlay.showBoxes = !overlay.showBoxes; prefs.edit().putBoolean("boxes", overlay.showBoxes).apply(); refreshButtons() }
        trackBtn = btn("Track") { toggleTrack() }
        root.addView(row(boxesBtn, trackBtn, avoidBtn, recBtn))
        distTv = TextView(this).apply { textSize = 14f; setTextColor(Color.WHITE); gravity = android.view.Gravity.CENTER }
        root.addView(row(btn("- 5 ft") { setFollowFt(pilot.followFt - 5f) }, distTv, btn("+ 5 ft") { setFollowFt(pilot.followFt + 5f) }, btn("Calibrate range") { calibrateRange() }))
        fenceTv = TextView(this).apply { textSize = 14f; setTextColor(Color.WHITE); gravity = android.view.Gravity.CENTER }
        root.addView(row(btn("-5 m") { setFence(pilot.fenceM - 5f) }, fenceTv, btn("+5 m") { setFence(pilot.fenceM + 5f) }))
        val stop = Button(this).apply {
            text = "STOP  (give control back to the remote)"; textSize = 20f; setTextColor(Color.WHITE); setBackgroundColor(Color.rgb(200, 0, 0))
            setOnClickListener { pilot.stop("STOP pressed"); pcLink?.stopAll("STOP pressed") }
        }
        root.addView(stop, LinearLayout.LayoutParams(-1, 220).apply { topMargin = 12; bottomMargin = 8 })
        logTv = TextView(this).apply { textSize = 10f; setTextColor(Color.GRAY) }
        root.addView(ScrollView(this).apply { addView(logTv) }, LinearLayout.LayoutParams(-1, 600))
        setContentView(ScrollView(this).apply { addView(root) })
        server.start()
        pcLink = PcLink({ link }, { s -> Diag.d("pc", s); runOnUiThread { log(s) } }, { pilot.engaged })
        pcLink!!.start()
        logTv.text = logLines.joinToString("\n")
        Diag.d("ui", "MainActivity created")
        refreshButtons()
    }

    private fun confirm(title: String, msg: String, ok: () -> Unit) {
        AlertDialog.Builder(this).setTitle(title).setMessage(msg).setNegativeButton("Cancel", null).setPositiveButton("Yes") { _, _ -> ok() }.show()
    }
    /** DEV bench (props-off only): start/stop DJI's flight-controller-internal simulator. Long-press the Aircraft button to open. */
    private fun devSimDialog() {
        val d = dji ?: return log("connect the Aircraft link first")
        val t = pilot.tele
        val (preLat, preLon) = when {
            t != null && t.homeSet -> t.homeLat.toString() to t.homeLon.toString()
            t != null && t.sats > 0 && t.lat != 0.0 -> t.lat.toString() to t.lon.toString()
            else -> (prefs.getString("simHomeLat", "") ?: "") to (prefs.getString("simHomeLon", "") ?: "")
        }
        val num = android.text.InputType.TYPE_CLASS_NUMBER or android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL or android.text.InputType.TYPE_NUMBER_FLAG_SIGNED
        val latEt = EditText(this).apply { hint = "home latitude"; inputType = num; setText(preLat) }
        val lonEt = EditText(this).apply { hint = "home longitude"; inputType = num; setText(preLon) }
        val box = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(48, 12, 48, 0); addView(latEt); addView(lonEt) }
        AlertDialog.Builder(this).setTitle("DEV — FC simulator (props-off bench only)").setView(box)
            .setPositiveButton("Start FC sim") { _, _ ->
                val lat = latEt.text.toString().toDoubleOrNull()
                val lon = lonEt.text.toString().toDoubleOrNull()
                if (lat == null || lon == null || lat == 0.0 || lon == 0.0 || lat !in -90.0..90.0 || lon !in -180.0..180.0) {
                    log("DEV FC sim: enter a valid non-zero home latitude and longitude"); return@setPositiveButton
                }
                prefs.edit().putString("simHomeLat", lat.toString()).putString("simHomeLon", lon.toString()).apply()
                d.startSim(lat, lon) { _, m -> runOnUiThread { log(m); refreshButtons() } }
            }
            .setNegativeButton("Stop FC sim") { _, _ -> d.stopSim { _, m -> runOnUiThread { log(m); refreshButtons() } } }
            .setNeutralButton("Cancel", null).show()
    }
    /** The dev bench FC-sim flag appended to the status line whenever the SDK confirmed the simulator running. */
    private fun simTag() = if (dji?.simGate?.simConfirmed == true) "  FC-SIM ON" else ""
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
        if (!overlay.showTrack) return
        val hit = pilot.let { engine; overlay.tracks }.filter { nx in it.box.x1..it.box.x2 && ny in it.box.y1..it.box.y2 }.minByOrNull { it.box.w * it.box.h } ?: return
        pilot.targetId = hit.id; pilot.targetClassWanted = -1; pilot.noteTargetPicked()
        log("target: ${Classes.name(hit.cls)} #${hit.id}")
        if (pilot.engaged) pilot.setMode(Mode.FOLLOW)
    }

    private fun refreshButtons() = runOnUiThread {
        if (!::engageBtn.isInitialized || !::rthBtn.isInitialized || !::fenceTv.isInitialized) return@runOnUiThread
        engageBtn.text = if (pilot.engaged) "ENGAGED: ${pilot.mode}" else "ENGAGE (hover)"
        avoidBtn.text = "Avoid: " + if (pilot.avoid) "ON" else "off"
        recBtn.text = "Record: " + if (recorder.recording) "ON" else "off"
        boxesBtn.text = "Boxes: " + if (overlay.showBoxes) "ON" else "off"
        trackBtn.text = "Track: " + if (overlay.showTrack) "ON" else "off"
        distTv.text = "Follow at ${pilot.followFt.toInt()} ft"
        fenceTv.text = "Fence: ${pilot.fenceM.toInt()} m"
        overlay.postInvalidate()
        rthBtn.text = if (pilot.tele?.goingHome == true) "Cancel return" else "Return home"
        if (::statusTv.isInitialized) statusTv.text = statusBase + simTag()   // keeps "FC-SIM ON" honest on every refresh
    }

    private fun start(sim: Boolean) {
        Diag.d("ui", "tapped " + (if (sim) "Simulator" else "Aircraft"))
        try { startInner(sim) } catch (e: Throwable) { Diag.d("ui", "start FAILED: " + android.util.Log.getStackTraceString(e)); log("start failed: $e") }
    }

    private fun startInner(sim: Boolean) {
        pilot.stop("switching link")
        pcLink?.stopAll("switching link")
        link?.disconnect()
        pcLink?.notifyLinkGone()
        val l: FlightLink = if (sim) {
            tex.visibility = View.GONE; simImg.visibility = View.VISIBLE
            SimLink(simHost.text.toString().trim().ifEmpty { "192.168.0.2" })
        } else {
            tex.visibility = View.VISIBLE; simImg.visibility = View.GONE
            DjiLink(applicationContext).also { d ->
                dji = d
                d.onSimEvent = { kind, latMs, detail ->
                    recorder.simEvent(kind, latMs, detail)
                    Diag.d("sim", "$kind ${latMs}ms: $detail")
                    runOnUiThread { log("fc-sim $kind: $detail") }
                }
                d.onYuv = { fmt, buf, w, h ->
                    val now = System.currentTimeMillis()
                    if (now - lastFrameMs >= 90) { lastFrameMs = now; YuvConverter.toRgb(fmt, buf, w, h, 640, 360) { s -> Diag.d("vision", s) }?.let { f ->
                        engine.submit(f)
                        // With the SDK's YUV callback on, its own surface stops drawing, so show our converted frame as the preview.
                        val bmp = android.graphics.Bitmap.createBitmap(f.argb, f.w, f.h, android.graphics.Bitmap.Config.ARGB_8888)
                        runOnUiThread { simImg.visibility = View.VISIBLE; simImg.setImageBitmap(bmp) }
                    } }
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
            recorder.sticks(lx, ly, rx, ry)
            if ((pilot.engaged || pcLink?.engaged == true) && maxOf(Math.abs(lx), Math.abs(ly), Math.abs(rx), Math.abs(ry)) > 0.25f) {
                pilot.stop("remote stick moved"); pcLink?.stopAll("remote stick moved")
            }
        }
        l.onTelemetry = { t ->
            pilot.tele = t
            // Auto-record each flight: start when airborne, stop + upload 4 s after landing.
            if (t.flying) { airSince = airSince ?: t.tMs; groundSince = 0L; if (!recorder.recording && !autoRecDone) { recorder.start(); autoRec = true } }
            else if (autoRec && recorder.recording) { if (groundSince == 0L) groundSince = t.tMs else if (t.tMs - groundSince > 4000) { recorder.stop(); autoRec = false } }
            recorder.telemetry(t)
            server.publish(t)
            pcLink?.onTelemetry(t)
            val now = System.currentTimeMillis()
            if (now - lastUi > 200) {
                lastUi = now
                runOnUiThread {
                    setStatus("${l.name}: ${l.status}   mode ${pilot.mode}" + (if (pilot.lastReasons.isNotEmpty()) "   [${pilot.lastReasons.joinToString()}]" else "") +
                        (pcLink?.let { "   PC:${if (it.connected) "1" else "0"}${if (it.engaged) "[ENG]" else ""}" } ?: "") +
                        (if (pilot.mode == Mode.SCAN && pilot.rosterEntries.isNotEmpty()) "  here: ${ScanRoster.summary(pilot.rosterEntries)}" else ""))
                    overlay.headingDeg = t.yaw.toFloat(); overlay.fenceM = pilot.fenceM
                    overlay.roster = if (pilot.mode == Mode.SCAN) pilot.rosterEntries else emptyList()
                    telemTv.text = String.format(Locale.US,
                        "alt %.1f m  v(N,E,D) %.1f %.1f %.1f  yaw %.0f  batt %d%%  gimbal %.0f  sats %d  %s%s\ncmd fwd %.2f right %.2f down %.2f yaw %.0f%s",
                        t.altM, t.velN, t.velE, t.velD, t.yaw, t.batteryPct, t.gimbalPitch, t.sats, if (t.flying) "FLYING" else "on ground", if (t.goingHome) " RTH" else "",
                        pilot.lastCmd.fwd, pilot.lastCmd.right, pilot.lastCmd.down, pilot.lastCmd.yawRate,
                        dji?.let { "   video ${it.videoPackets}" } ?: "")
                }
                refreshButtons()
            }
        }
        l.onFrame = { bmp ->
            runOnUiThread { simImg.setImageBitmap(bmp) }
            val now = System.currentTimeMillis()
            if (now - lastFrameMs >= 90) { lastFrameMs = now; engine.submit(YuvConverter.fromBitmap(bmp, 640, 360)) }
        }
        link = l; pilot.link = l
        setStatus("${l.name}: starting")
        l.connect()
        statusTv.postDelayed(object : Runnable { override fun run() {
            if (link === l) { setStatus("${l.name}: ${l.status}   mode ${pilot.mode}"); statusTv.postDelayed(this, 1000) } } }, 1000)
    }

    private fun log(s: String) {
        logLines.addFirst("${SimpleDateFormat("HH:mm:ss", Locale.US).format(Date())} $s")
        while (logLines.size > 60) logLines.removeLast()
        if (::logTv.isInitialized) logTv.text = logLines.joinToString("\n")
    }

    // Either volume key is a hardware STOP.
    override fun onKeyDown(keyCode: Int, e: KeyEvent?): Boolean {
        if (keyCode == KeyEvent.KEYCODE_VOLUME_DOWN || keyCode == KeyEvent.KEYCODE_VOLUME_UP) { pilot.stop("volume key"); pcLink?.stopAll("volume key"); return true }
        return super.onKeyDown(keyCode, e)
    }
    override fun onPause() { super.onPause(); if (pilot.engaged) pilot.stop("app left the screen"); pcLink?.stopAll("app left the screen") }
    override fun onDestroy() { pilot.stop("app closing"); pcLink?.stop(); recorder.stop(); engine.stop(); super.onDestroy(); link?.disconnect(); server.stop() }
}
