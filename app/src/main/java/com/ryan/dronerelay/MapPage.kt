package com.ryan.dronerelay

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.graphics.Point
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.util.Log
import android.view.Gravity
import android.view.MotionEvent
import android.view.View
import android.widget.Button
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import androidx.appcompat.app.AlertDialog
import org.osmdroid.config.Configuration
import org.osmdroid.tileprovider.IRegisterReceiver
import org.osmdroid.tileprovider.MapTileProviderBasic
import org.osmdroid.tileprovider.modules.IArchiveFile
import org.osmdroid.tileprovider.modules.MBTilesFileArchive
import org.osmdroid.tileprovider.modules.MapTileFileArchiveProvider
import org.osmdroid.tileprovider.modules.MapTileFileStorageProviderBase
import org.osmdroid.tileprovider.tilesource.ITileSource
import org.osmdroid.tileprovider.tilesource.TileSourceFactory
import org.osmdroid.tileprovider.tilesource.XYTileSource
import org.osmdroid.util.GeoPoint
import org.osmdroid.util.MapTileIndex
import org.osmdroid.views.MapView
import org.osmdroid.views.Projection
import org.osmdroid.views.overlay.Overlay
import java.io.File
import java.net.HttpURLConnection
import java.net.URL
import java.util.ArrayDeque
import java.util.Locale
import java.util.concurrent.CancellationException
import kotlin.math.abs
import kotlin.math.hypot

/**
 * Button plumbing for the map page (NAV1 §1 + Step C). The Step-B pair (video/stop) keeps its
 * meaning; the Step-C callbacks let MainActivity stay the single source of truth (navPlan, pilot).
 */
data class MapActions(
    val video: () -> Unit,
    val stop: () -> Unit,
    val log: (String) -> Unit = {},
    val planChanged: (RoutePlan?) -> Unit = {},
    val check: () -> Unit = {},
    val activate: () -> Unit = {},
    val pauseToggle: () -> Unit = {},
    val skip: () -> Unit = {},
)

/**
 * The map page (NAV1 Steps B+C): osmdroid tiles underneath, one custom Overlay drawing drone
 * (rotated triangle from yaw), home pin, geofence circle, the planned route polyline (active leg
 * yellow) and the blue track trail; numbered waypoint MARKERS (draggable in edit mode) sit on top.
 * Step C adds the plan editor (+ WP at map centre, drag, long-press bottom strip with clamped
 * height/speed/hover +/- , type cycle, delete, undo, clear, save/open via PlanStore) and the
 * pre-flight Check + two-stage hold-to-activate (1.2 s press, release early = abort).
 * While pilot mode is ROUTE everything edit-related freezes (setRunning). Chrome mirrors the
 * FlyHud style: dark scrims, white shadowed text, >=48dp touch targets, and the SAME big red STOP
 * bottom-centre — every editor row sits ABOVE STOP, which stays free. The MapView is created in
 * runCatching so a headless/broken-tiles environment still gets a working page (chrome only).
 */
class MapPage(ctx: Context, private val actions: MapActions) : FrameLayout(ctx) {
    private val ctx0 = ctx
    companion object {
        const val HOLD_MS = 1200L   // hold-to-activate press duration (NAV1 §6)

        @Volatile private var osmdroidReady = false

        /** Must run BEFORE any MapView is created. Once per process (guarded), never throws. */
        fun initOsmdroid(ctx: Context) {
            if (osmdroidReady) return
            synchronized(this) {
                if (osmdroidReady) return
                runCatching {
                    val cfg = Configuration.getInstance()
                    cfg.load(ctx.applicationContext, ctx.applicationContext.getSharedPreferences("osmdroid", Context.MODE_PRIVATE))
                    cfg.osmdroidTileCache = ctx.applicationContext.cacheDir
                    // OSM tile-usage policy: a real, identifying User-Agent is mandatory.
                    cfg.userAgentValue = "DroneRelay/0.8 (personal non-commercial research app)"
                    osmdroidReady = true
                }.onFailure { Log.w("MapPage", "osmdroid configuration failed: $it") }
            }
        }
    }

    private val dens = ctx.resources.displayMetrics.density
    private fun dp(v: Int) = Math.round(v * dens)
    private fun dp(v: Float) = v * dens
    private var lastInvalidateMs = 0L
    private var centered = false
    private val centerBtn: View
    private var routeLabel = "route --"

    // --- chrome (public so tests and MainActivity can drive them) ---
    val topBar: LinearLayout       // information only (nothing touchable: the remote covers the top edge)
    val dock: LinearLayout         // every control lives here, STOP in the middle
    private val noFixTv: TextView
    private var startCentred = false
    val videoBtn: Button
    val statusTv: TextView
    val batteryTv: TextView
    val satsTv: TextView
    val infoTv: TextView
    val stopBtn: Button
    val mapView: MapView?

    // --- Step C editor chrome (public for tests) ---
    val statsTv: TextView          // live "138 m ~ 5:20"
    val wpStrip: LinearLayout      // per-waypoint strip (shown on tap or long-press of a waypoint)
    val wpInfoTv: TextView
    val hDecBtn: Button; val hIncBtn: Button
    val vDecBtn: Button; val vIncBtn: Button
    val tDecBtn: Button; val tIncBtn: Button
    val typeBtn: Button; val delBtn: Button
    val editBar: LinearLayout      // + WP / Undo / Clear / Save / Open
    val addWpBtn: Button; val undoBtn: Button; val clearBtn: Button; val saveBtn: Button; val openBtn: Button
    val checkBtn: Button           // pre-flight checklist (bottom-right, big)
    val holdBtn: FrameLayout       // HOLD-TO-FLY replaces checkBtn after the checklist passes
    val holdFill: View
    val holdTv: TextView
    val pauseBtn: Button           // Pause/Resume (ROUTE only)
    val skipBtn: Button            // Skip waypoint (ROUTE only)

    // --- Step D offline-tile chrome (public so the render test can see them) ---
    val saveAreaBtn: Button        // "Save area" — download the visible bbox into offline.mbtiles
    val offlineBtn: Button         // "Offline: off/on" — tile source toggle (MBTiles archive ⇄ online)

    private val offlineFile = File(ctx.applicationContext.filesDir, "offline.mbtiles")
    private val offlineTmp = File(ctx.applicationContext.filesDir, "offline.tmp.mbtiles")
    private var offlineToggling = false        // async provider-swap re-entry guard (main thread only)
    // 0.13.22-field (Ryan 11-17): base-map cycle — 0 street (online OSM) · 1 offline MBTiles · 2 Esri satellite.
    // The single button means no invalid "satellite + offline" combination is reachable.
    private var basemap = 0
    // 0.13.22-field: the phone itself on the map — white-ringed blue dot labelled YOU.
    @Volatile private var phoneLat = Double.NaN
    @Volatile private var phoneLon = Double.NaN
    private var locListener: android.location.LocationListener? = null
    @Volatile private var savingTiles = false
    @Volatile private var tileSaveCancelled = false

    private val layer = FlightLayer()

    // --- editor state (single source of truth lives in MainActivity.navPlan; everything flows via setPlan) ---
    private val undo = UndoStack<List<Waypoint>>()
    private var selectedWp = -1
    private var appliedPlan: RoutePlan? = null
    private var running = false
    private var pausedUi = false
    // waypoints are drawn and touched by FlightLayer (large grab area, lifted drag pin), not by osmdroid Markers
    private var addMode = false
    private val hintTv: TextView
    private val storeDir = File(ctx.applicationContext.filesDir, "plans")

    // --- hold-to-activate (1.2 s press; release early = abort) ---
    private val holdHandler = Handler(Looper.getMainLooper())
    private var holdStartMs = 0L
    private var holding = false
    private var holdDone = false
    private val holdW: Int get() = dp(130)
    private fun togglePause() { pausedUi = !pausedUi; pauseBtn.text = if (pausedUi) "Resume" else "Pause"; actions.pauseToggle() }

    init {
        setBackgroundColor(Color.BLACK)
        initOsmdroid(ctx)   // MUST precede MapView creation

        mapView = runCatching {
            // Plain ONLINE provider — it never carries archives; the offline MBTiles provider is
            // built fresh on each toggle (newOfflineTileProvider) and swapped via setTileProvider.
            // 0.13.22-field: a saved satellite preference survives restarts (offline stays session-only, as before).
            basemap = if (ctx.applicationContext.getSharedPreferences("mappage", Context.MODE_PRIVATE).getBoolean("sat", false)) 2 else 0
            val base: ITileSource = if (basemap == 2) ESRI_SAT else TileSourceFactory.MAPNIK
            val provider = MapTileProviderBasic(ctx.applicationContext, base)
            MapView(ctx, provider).apply {
                setTileSource(base)
                setUseDataConnection(true)
                setMultiTouchControls(true)
                controller.setZoom(17.0)
                controller.setCenter(GeoPoint(0.0, 0.0))
                overlays.add(layer)
            }
        }.onFailure { Log.w("MapPage", "MapView unavailable (headless env?): $it") }.getOrNull()
        if (mapView != null) addView(mapView, LayoutParams(-1, -1))

        fun shade(v: TextView, size: Float, color: Int = Color.WHITE): TextView {
            v.textSize = size; v.setTextColor(color)
            v.setShadowLayer(3f, 0f, 1f, Color.argb(200, 0, 0, 0))
            return v
        }
        fun info(t: String, size: Float = 12f) = shade(TextView(ctx), size).apply {
            text = t; setPadding(dp(7), 0, dp(7), 0); typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD); letterSpacing = 0.03f
        }
        fun tile(icon: HudIcon?, label: String, onClick: () -> Unit) = HudButton(ctx, icon, label).apply { setOnClickListener { onClick() } }
        fun divider() = View(ctx).apply { setBackgroundColor(Color.argb(60, 255, 255, 255)) }
        val glass = { r: Int -> GradientDrawable().apply { cornerRadius = dp(r).toFloat(); setColor(Color.argb(150, 8, 10, 14)); setStroke(dp(1), Color.argb(45, 255, 255, 255)) } }

        // ---------- top strip: INFORMATION ONLY (Mavic Mini remote grips the phone's top edge: nothing touchable up here) ----------
        topBar = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            setPadding(dp(14), dp(4), dp(14), dp(10))
            layoutParams = LayoutParams(-1, -2, Gravity.TOP)
            addOnLayoutChangeListener { v, _, _, _, _, _, _, _, _ ->
                if (v.background == null) v.background = GradientDrawable(GradientDrawable.Orientation.TOP_BOTTOM, intArrayOf(Color.argb(190, 0, 0, 0), Color.argb(0, 0, 0, 0)))
            }
        }
        statusTv = info("Map", 12f).apply { maxLines = 1; ellipsize = android.text.TextUtils.TruncateAt.END }
        statsTv = shade(TextView(ctx), 12.5f).apply {                 // live route length / time, centre of the strip
            text = RouteEditor.timeLabel(null); gravity = Gravity.CENTER; maxLines = 1
            typeface = Typeface.create(Typeface.MONOSPACE, Typeface.BOLD)
        }
        batteryTv = info("--%"); satsTv = info("GPS --")
        topBar.addView(statusTv, LinearLayout.LayoutParams(0, -2, 1f))
        topBar.addView(statsTv, LinearLayout.LayoutParams(-2, -2))
        topBar.addView(LinearLayout(ctx).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.END or Gravity.CENTER_VERTICAL; addView(batteryTv); addView(satsTv) },
            LinearLayout.LayoutParams(0, -2, 1f))
        addView(topBar)

        // ---------- trail / route readout ----------
        infoTv = shade(TextView(ctx), 10.5f).apply {
            typeface = Typeface.create(Typeface.MONOSPACE, Typeface.BOLD); text = "trail -- pts  route --"
            setPadding(dp(8), dp(3), dp(10), dp(3)); background = glass(8)
        }
        // second line of the information strip (display only), so nothing sits beside the bottom dock
        run { val lp = LayoutParams(-2, -2, Gravity.TOP or Gravity.START); lp.setMargins(dp(10), dp(32), 0, 0); addView(infoTv, lp) }

        hintTv = shade(TextView(ctx), 12f).apply {
            gravity = Gravity.CENTER; setPadding(dp(14), dp(6), dp(14), dp(6)); background = glass(14); visibility = GONE
            typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD)
        }
        run { val lp = LayoutParams(-2, -2, Gravity.TOP or Gravity.CENTER_HORIZONTAL); lp.topMargin = dp(40); addView(hintTv, lp) }

        // ---------- "no fix yet" notice: an empty blue map (0,0 is open ocean) looked like a broken page ----------
        noFixTv = shade(TextView(ctx), 13f).apply {
            text = "Waiting for GPS from the aircraft…\nThe map centres on it as soon as there is a fix."
            gravity = Gravity.CENTER; setPadding(dp(16), dp(10), dp(16), dp(10)); background = glass(14)
            typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD)
        }
        run { val lp = LayoutParams(-2, -2, Gravity.CENTER); lp.bottomMargin = dp(60); addView(noFixTv, lp) }

        // ---------- editor tiles ----------
        addWpBtn = tile(null, "+ WP") { toggleAddMode() }.apply { setOnLongClickListener { addWaypointAtCentre(); true } }   // long-press: old behaviour, drop one at the map centre
        undoBtn = tile(null, "Undo") { undoClicked() }
        clearBtn = tile(null, "Clear") { clearPlan() }
        saveBtn = tile(null, "Save") { savePlanDialog() }
        openBtn = tile(null, "Open") { openPlanDialog() }
        editBar = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL; setPadding(dp(6), dp(6), dp(6), dp(6)); background = glass(18)
            for (b in listOf(addWpBtn, undoBtn, clearBtn, saveBtn, openBtn)) addView(b, LinearLayout.LayoutParams(dp(60), dp(52)).apply { setMargins(dp(3), 0, dp(3), 0) })
        }

        wpStrip = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            visibility = GONE; setPadding(dp(8), dp(4), dp(8), dp(4)); background = glass(16)
        }
        fun wpBtn(t: String, f: () -> Unit) = tile(null, t) { if (!running) f() }
        wpInfoTv = shade(TextView(ctx), 11f).apply { text = "wp -/-"; setPadding(dp(6), 0, dp(8), 0); typeface = Typeface.create(Typeface.MONOSPACE, Typeface.BOLD) }
        hDecBtn = wpBtn("ALT −") { editWp { RouteEditor.heightStep(it, selectedWp, -1) } }
        hIncBtn = wpBtn("ALT +") { editWp { RouteEditor.heightStep(it, selectedWp, 1) } }
        vDecBtn = wpBtn("SPD −") { editWp { RouteEditor.speedStep(it, selectedWp, -1) } }
        vIncBtn = wpBtn("SPD +") { editWp { RouteEditor.speedStep(it, selectedWp, 1) } }
        tDecBtn = wpBtn("HOLD −") { editWp { RouteEditor.hoverStep(it, selectedWp, -5) } }
        tIncBtn = wpBtn("HOLD +") { editWp { RouteEditor.hoverStep(it, selectedWp, 5) } }
        typeBtn = wpBtn("TYPE") { editWp { RouteEditor.cycledType(it, selectedWp) } }
        delBtn = wpBtn("DELETE") {
            val wps = layer.plan?.waypoints ?: return@wpBtn
            pushUndo(); val next = RouteEditor.removed(wps, selectedWp)
            selectedWp = if (next.isEmpty()) -1 else selectedWp.coerceAtMost(next.size - 1)
            emit(next)
        }
        wpStrip.addView(wpInfoTv)
        for (b in listOf(hDecBtn, hIncBtn, vDecBtn, vIncBtn, tDecBtn, tIncBtn, typeBtn, delBtn))
            wpStrip.addView(b, LinearLayout.LayoutParams(dp(52), dp(48)).apply { setMargins(dp(2), 0, dp(2), 0) })

        // ---------- the dock: EVERY control at the bottom, STOP in the middle (same idea as the Fly screen) ----------
        centerBtn = tile(null, "Center") { recenter() }
        videoBtn = tile(HudIcon.VIDEO, "Video") { actions.video() }
        saveAreaBtn = tile(HudIcon.DOWNLOAD, "Save area") { saveVisibleArea() }
        offlineBtn = tile(HudIcon.CLOUD, when (basemap) { 2 -> "Map: sat"; 1 -> "Map: offline"; else -> "Map: street" }) { cycleBasemap() }
        stopBtn = Button(ctx).apply {
            text = "STOP"; textSize = 19f; isAllCaps = false; setTextColor(Color.WHITE); letterSpacing = 0.14f
            typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD); minWidth = 0; minHeight = 0; setPadding(0, 0, 0, 0)
            background = GradientDrawable().apply { cornerRadius = dp(14).toFloat(); setColor(Color.rgb(205, 28, 28)); setStroke(dp(1), Color.argb(150, 255, 255, 255)) }
            setOnClickListener { actions.stop() }
            contentDescription = "STOP: give the aircraft back to the remote sticks"
        }
        checkBtn = tile(HudIcon.CHECK, "Check") { actions.check() }
        pauseBtn = tile(HudIcon.PAUSE, "Pause") { togglePause() }.apply { visibility = GONE }
        skipBtn = tile(HudIcon.SKIP, "Skip wp") { actions.skip() }.apply { visibility = GONE }
        holdFill = View(ctx).apply { setBackgroundColor(Color.argb(190, 90, 220, 110)) }
        holdTv = shade(TextView(ctx), 12f).apply { text = "HOLD 1.2 s"; gravity = Gravity.CENTER; typeface = Typeface.DEFAULT_BOLD }
        holdBtn = FrameLayout(ctx).apply {
            visibility = GONE; isClickable = true
            background = GradientDrawable().apply { cornerRadius = dp(14).toFloat(); setColor(Color.argb(230, 20, 70, 30)); setStroke(dp(1), Color.argb(170, 255, 255, 255)) }
            addView(holdFill, LayoutParams(0, -1, Gravity.START))
            addView(holdTv, LayoutParams(-1, -1))
            setOnTouchListener { _, ev -> onHoldTouch(ev) }
        }
        dock = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL; setPadding(dp(6), dp(6), dp(6), dp(6)); background = glass(20)
            fun add(v: View, w: Int, mL: Int = 3, mR: Int = 3) = addView(v, LinearLayout.LayoutParams(dp(w), dp(56)).apply { setMargins(dp(mL), 0, dp(mR), 0) })
            add(centerBtn, 64); add(videoBtn, 56); add(saveAreaBtn, 56); add(offlineBtn, 56)
            addView(divider(), LinearLayout.LayoutParams(dp(1), dp(36)).apply { setMargins(dp(5), 0, dp(5), 0) })
            add(stopBtn, 112, 10, 10)
            addView(divider(), LinearLayout.LayoutParams(dp(1), dp(36)).apply { setMargins(dp(5), 0, dp(5), 0) })
            add(checkBtn, 88); add(holdBtn, 130); add(pauseBtn, 64); add(skipBtn, 64)
        }
        // editor column above the dock (stacked: waypoint strip, then the editor bar)
        val editCol = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL; gravity = Gravity.CENTER_HORIZONTAL }
        editCol.addView(wpStrip, LinearLayout.LayoutParams(-2, -2).apply { bottomMargin = dp(6) })
        editCol.addView(editBar, LinearLayout.LayoutParams(-2, -2))
        run { val lp = LayoutParams(-2, -2, Gravity.BOTTOM or Gravity.CENTER_HORIZONTAL); lp.bottomMargin = dp(10 + 68 + 8); addView(editCol, lp) }
        run { val lp = LayoutParams(-2, -2, Gravity.BOTTOM or Gravity.CENTER_HORIZONTAL); lp.bottomMargin = dp(10); addView(dock, lp) }

        // start where the phone is (the aircraft is normally beside it), else the last VALID aircraft spot; never NaN/0,0
        // (2026-11-15: a NaN "no fix" fix was saved and the map opened in Antarctica)
        runCatching {
            val c = phoneLoc() ?: savedLoc()
            if (c != null) { mapView?.controller?.setCenter(c); startCentred = true; noFixTv.visibility = GONE }
        }
    }

    // ---------------------------------------------------------------- public surface

    fun setStatus(s: String) { statusTv.text = s }

    /** Draw (or clear) a planned route. This is the ONLY write path into the page's plan state. */
    fun setPlan(p: RoutePlan?) {
        if (appliedPlan === p) return
        appliedPlan = p
        layer.plan = p
        routeLabel = if (p == null) "route --" else "route ${p.name} (${p.waypoints.size})"
        infoTv.text = "trail ${layer.trailSize()} pts  $routeLabel"
        statsTv.text = RouteEditor.timeLabel(p)
        if (selectedWp >= (p?.waypoints?.size ?: 0)) selectedWp = -1
        refreshWpStrip()
        refreshMarkers()
        updateHint()
        mapView?.postInvalidate()
    }

    fun setActiveLeg(i: Int) { layer.activeLeg = i; mapView?.postInvalidate() }
    fun setGeofenceM(m: Float) { layer.geofenceM = m; mapView?.postInvalidate() }

    /** Call from the telemetry callback on the UI thread, ~5 Hz (own throttle lives in MainActivity). */
    fun onTelemetry(t: Telemetry) {
        val l = layer
        l.droneLat = t.lat; l.droneLon = t.lon; l.yawDeg = t.yaw
        if (t.homeSet) { l.homeKnown = true; l.homeLat = t.homeLat; l.homeLon = t.homeLon }
        l.pushTrail(t.lat, t.lon)
        batteryTv.text = "${t.batteryPct}%"
        satsTv.text = "GPS ${t.sats}"
        infoTv.text = "trail ${l.trailSize()} pts  $routeLabel"
        if (!centered && SimGate.validHome(t.lat, t.lon)) {
            val mv = mapView
            if (mv != null) {
                centered = true
                runCatching { mv.controller.setCenter(GeoPoint(t.lat, t.lon)) }
            }
            noFixTv.visibility = GONE
            runCatching { ctx0.applicationContext.getSharedPreferences("mappage", Context.MODE_PRIVATE).edit().putFloat("lat", t.lat.toFloat()).putFloat("lon", t.lon.toFloat()).apply() }
        }
        val now = System.currentTimeMillis()
        if (now - lastInvalidateMs > 200) { lastInvalidateMs = now; mapView?.postInvalidate() }
    }

    private fun prefs() = ctx0.applicationContext.getSharedPreferences("mappage", Context.MODE_PRIVATE)
    private fun savedLoc(): GeoPoint? = runCatching {
        val sp = prefs(); if (!sp.contains("lat")) return null
        val la = sp.getFloat("lat", 0f).toDouble(); val lo = sp.getFloat("lon", 0f).toDouble()
        if (SimGate.validHome(la, lo)) GeoPoint(la, lo) else { sp.edit().remove("lat").remove("lon").apply(); null }   // drop a saved NaN
    }.getOrNull()
    private fun phoneLoc(): GeoPoint? = runCatching {
        if (androidx.core.content.ContextCompat.checkSelfPermission(ctx0, android.Manifest.permission.ACCESS_COARSE_LOCATION) != android.content.pm.PackageManager.PERMISSION_GRANTED) return null
        val lm = ctx0.getSystemService(Context.LOCATION_SERVICE) as android.location.LocationManager
        lm.getProviders(true).mapNotNull { runCatching { lm.getLastKnownLocation(it) }.getOrNull() }.maxByOrNull { it.time }
            ?.takeIf { SimGate.validHome(it.latitude, it.longitude) }?.let { GeoPoint(it.latitude, it.longitude) }
    }.getOrNull()

    /** Centre on the AIRCRAFT; without a valid aircraft fix, on the phone; else the last valid spot. The map-open rule and the Center button. */
    fun recenter(animate: Boolean = true): Boolean {
        val l = layer
        val g = (if (SimGate.validHome(l.droneLat, l.droneLon)) GeoPoint(l.droneLat, l.droneLon) else null) ?: phoneLoc() ?: savedLoc()
        if (g == null) { actions.log("map: no aircraft or phone position yet"); return false }
        val c = mapView?.controller ?: return false
        if (animate) c.animateTo(g) else c.setCenter(g)
        noFixTv.visibility = GONE
        return true
    }

    /** Forward the activity lifecycle so osmdroid can pause its tile loading (no leaks, no warnings). */
    fun resumeMap() { runCatching { mapView?.onResume() }; startPhoneLoc() }
    fun pauseMap() { stopPhoneLoc(); runCatching { mapView?.onPause() } }

    /**
     * 0.13.22-field: track the PHONE while the map is open (Ryan: drone-only was confusing).
     * Seeded from the last-known fix, then live updates at ~1 s / 2 m. No permission? no-op —
     * the drone marker and centre-on-phone fallback behave exactly as before.
     */
    private fun startPhoneLoc() {
        if (locListener != null) return
        if (androidx.core.content.ContextCompat.checkSelfPermission(ctx0, android.Manifest.permission.ACCESS_COARSE_LOCATION)
                != android.content.pm.PackageManager.PERMISSION_GRANTED) return
        val lm = ctx0.getSystemService(Context.LOCATION_SERVICE) as android.location.LocationManager
        val l = android.location.LocationListener { loc ->
            phoneLat = loc.latitude; phoneLon = loc.longitude
            mapView?.postInvalidate()
        }
        locListener = l
        phoneLoc()?.let { phoneLat = it.latitude; phoneLon = it.longitude }
        // COARSE is enough for NETWORK; GPS additionally needs FINE (unchecked request would throw
        // SecurityException — gated here so the dot still gets network fixes on a coarse-only grant).
        val fine = androidx.core.content.ContextCompat.checkSelfPermission(ctx0, android.Manifest.permission.ACCESS_FINE_LOCATION) ==
            android.content.pm.PackageManager.PERMISSION_GRANTED
        for ((prov, needsFine) in listOf(android.location.LocationManager.GPS_PROVIDER to true,
                                        android.location.LocationManager.NETWORK_PROVIDER to false))
            if (!needsFine || fine)
                runCatching { if (lm.isProviderEnabled(prov)) lm.requestLocationUpdates(prov, 1000L, 2f, l) }
    }

    private fun stopPhoneLoc() {
        val l = locListener ?: return
        locListener = null
        runCatching { (ctx0.getSystemService(Context.LOCATION_SERVICE) as android.location.LocationManager).removeUpdates(l) }
    }

    // ---------------------------------------------------------------- Step D: offline MBTiles (NAV1 §2)

    /**
     * Download the VISIBLE bbox at the current integer zoom into filesDir/offline.mbtiles.
     * Hard cap OfflineTiles.CAP refs (strided subset over-cap, skipped count reported). All network +
     * SQLite work on a daemon thread, 120 ms courtesy delay per tile (OSM tile policy), progress
     * every 50 tiles. Written to a temp file and renamed on success so a half-saved area never
     * replaces a good offline map.
     */
    private fun saveVisibleArea() {
        if (savingTiles) return actions.log("offline save already running")
        val mv = mapView ?: return actions.log("no map: cannot save an area")
        val pr = runCatching { mv.projection }.getOrNull() ?: return actions.log("no map projection yet")
        val tl = runCatching { pr.fromPixels(0, 0) }.getOrNull() ?: return actions.log("no map projection yet")
        val br = runCatching { pr.fromPixels(mv.width.coerceAtLeast(1), mv.height.coerceAtLeast(1)) }.getOrNull()
            ?: return actions.log("no map projection yet")
        val z = mv.zoomLevelDouble.toInt().coerceIn(0, 18)
        // top-left = (latMax, lonMin); bottom-right = (latMin, lonMax)
        val plan = OfflineTiles.bboxPlan(br.latitude, tl.longitude, tl.latitude, br.longitude, z)
        if (plan.refs.isEmpty()) return actions.log("no tiles in view")
        if (plan.skipped > 0) actions.log("area too big: ${plan.requested} tiles — keeping ${plan.refs.size} (stride subset)")
        // %.6f not plain Double.toString: tiny near-zero coords would print as exponential
        // ("8.0E-4") and fail the BOUNDS_RE validation gate in OfflineTiles.createStatements
        val bounds = String.format(Locale.US, "%.6f,%.6f,%.6f,%.6f", tl.longitude, br.latitude, br.longitude, tl.latitude)
        savingTiles = true; saveAreaBtn.isEnabled = false
        actions.log("offline: ${plan.refs.size} tiles at z$z …")
        val t = Thread {
            tileSaveCancelled = false
            var written = 0
            val res = runCatching {
                if (offlineTmp.exists()) offlineTmp.delete()
                val exec = OfflineTiles.androidExec(offlineTmp)
                try {
                    written = OfflineTiles.write(
                        exec = exec, refs = plan.refs, bounds = bounds,
                        fetch = { ref ->
                            // checked BEFORE the write side-effects: a cancelled save leaves the
                            // existing offline.mbtiles untouched (we are still on the tmp file)
                            if (tileSaveCancelled) throw CancellationException("offline save cancelled")
                            fetchTile(ref)
                        },
                        onProgress = { done ->
                            if (done % 50 == 0 || done == plan.refs.size) post { actions.log("offline $done/${plan.refs.size}") }
                        },
                    )
                } finally { exec.close() }
                // rename-first: move the current map aside (.bak) instead of deleting it, so a
                // failed rename of the new file can never leave the user with NO offline map.
                val bak = File(offlineFile.parentFile, "offline.mbtiles.bak")
                runCatching { bak.delete() }
                if (offlineFile.exists() && !offlineFile.renameTo(bak)) error("could not move the existing offline map aside")
                val moved = runCatching { offlineTmp.renameTo(offlineFile) }.getOrNull() == true
                if (!moved) {
                    runCatching { offlineTmp.delete() }
                    if (!bak.renameTo(offlineFile)) error("could not move offline.mbtiles into place; old map in offline.mbtiles.bak")
                    error("could not move offline.mbtiles into place")
                }
                runCatching { bak.delete() }
            }
            res.onFailure { try { offlineTmp.delete() } catch (ignored: Exception) {} }
            post {
                savingTiles = false; saveAreaBtn.isEnabled = true
                res.onSuccess { actions.log("offline saved $written tiles (${plan.skipped} skipped)") }
                    .onFailure { actions.log("offline save failed: ${it.message}") }
            }
        }
        t.isDaemon = true; t.start()
    }

    /** One OSM tile over HTTP with the policy User-Agent; null on any failure (tile simply skipped).
     *  disconnect() is in a finally so a DNS/IO throw can never leak the connection. */
    private fun fetchTile(ref: OfflineTiles.TileRef): ByteArray? = runCatching {
        Thread.sleep(120)   // OSM tile-usage policy: gentle pacing
        val conn = URL("https://tile.openstreetmap.org/${ref.z}/${ref.x}/${ref.y}.png").openConnection() as HttpURLConnection
        try {
            conn.setRequestProperty("User-Agent", Configuration.getInstance().userAgentValue ?: "DroneRelay/0.8")
            conn.connectTimeout = 15_000; conn.readTimeout = 15_000
            if (conn.responseCode == 200) conn.inputStream.use { it.readBytes() } else null
        } finally { conn.disconnect() }
    }.getOrNull()

    /** Stop an in-flight saveVisibleArea download (called from MainActivity.onDestroy). The
     *  worker's fetch lambda throws CancellationException, which fails the runCatching block
     *  BEFORE the rename step, so the existing offline map survives. */
    fun cancelTileSave() { tileSaveCancelled = true }

    override fun onDetachedFromWindow() {
        super.onDetachedFromWindow()
        layer.cancelDrag()   // a teardown mid-drag must stop the 16 ms edge-pan loop (it holds lastMv)
    }

    /**
     * Base-map cycle (0.13.22-field, Ryan 11-17): Map: street -> Map: offline -> Map: sat -> street.
     * street -> offline: the ENTIRE heavy block (SQLite COUNT(*), MBTiles handle open, provider build)
     * runs on a daemon thread and posts back to main to swap the provider — no disk I/O on the
     * UI thread. Any failure logs and falls through to satellite instead. If no offline map exists
     * the press goes straight to satellite so the cycle never dead-ends on "Save area first".
     * osmdroid 6.1.18 GOTCHA: setTileProvider DETACHES the provider it replaces (module executors
     * shut down — non-restartable; archives closed). A detached provider can NEVER be reused, so
     * the init provider must not be restored after offline was installed; a FRESH provider per
     * switch is the leak-free pattern — osmdroid recycles whatever it replaces.
     * The library has NO MBTilesFileProvider tile source (sample-app class); the supported hook
     * is MBTilesFileArchive attached to the archive chain — see OfflineArchivingProvider below.
     */
    private fun cycleBasemap() {
        val mv = mapView ?: return actions.log("no map: tile swap unavailable")
        if (offlineToggling) return
        when (basemap) {
            0 -> {
                val f = offlineFile
                if (!f.exists() || f.length() == 0L) {
                    actions.log("no offline map yet — press Save area first — switching to satellite")
                    if (runCatching { swapOnline(mv, ESRI_SAT) }.isSuccess) { basemap = 2; persistBasemap(); offlineBtn.text = "Map: sat" }
                    else actions.log("satellite swap failed — staying on street map")
                    return
                }
                offlineToggling = true
                offlineBtn.isEnabled = false
                val worker = Thread {
                    // countTilesOnDisk + MBTiles open + provider construction — all off the main thread
                    val res = runCatching {
                        val n = OfflineTiles.countTilesOnDisk(f)
                        if (n <= 0) error("offline.mbtiles holds no tiles")
                        val prov = newOfflineTileProvider(context.applicationContext, f)
                        n to prov
                    }
                    post {
                        offlineToggling = false
                        offlineBtn.isEnabled = true
                        res.onSuccess { (n, prov) ->
                            mv.setTileProvider(prov)
                            mv.setUseDataConnection(false)
                            basemap = 1; persistBasemap(); offlineBtn.text = "Map: offline"
                            actions.log("offline map ON ($n tiles)")
                            mv.postInvalidate()
                        }.onFailure {
                            actions.log("offline map failed: ${it.message} — satellite instead")
                            if (runCatching { swapOnline(mv, ESRI_SAT) }.isSuccess) { basemap = 2; persistBasemap(); offlineBtn.text = "Map: sat" }
                            else actions.log("satellite swap failed — staying on street map")
                        }
                    }
                }
                worker.isDaemon = true; worker.start()
            }
            1 -> {
                if (runCatching { swapOnline(mv, ESRI_SAT) }.isSuccess) { basemap = 2; persistBasemap(); offlineBtn.text = "Map: sat"; mv.postInvalidate() }
                else actions.log("satellite swap failed — staying on offline map")
            }
            else -> {
                if (runCatching { swapOnline(mv, TileSourceFactory.MAPNIK) }.isSuccess) { basemap = 0; persistBasemap(); offlineBtn.text = "Map: street"; mv.postInvalidate() }
                else actions.log("street swap failed — keeping current tiles")
            }
        }
    }

    /** FRESH online provider (never reuse a detached one — see the GOTCHA) with the network on. */
    private fun swapOnline(mv: MapView, src: ITileSource) {
        val online = MapTileProviderBasic(context.applicationContext, src)
        mv.setTileProvider(online)
        mv.setUseDataConnection(true)
    }

    private fun persistBasemap() = prefs().edit().putBoolean("sat", basemap == 2).apply()

    // ---------------------------------------------------------------- editor edits (all via RouteEditor, all undo-pushed)

    /** Exposed for the long-press handler and the render tests. */
    fun showWpEditor(i: Int) { selectedWp = i; refreshWpStrip() }

    // read-only views of the editor state for the render tests
    fun currentPlan(): RoutePlan? = layer.plan
    fun selectedIndex(): Int = selectedWp
    fun isDragging(): Boolean = layer.dragIdx >= 0
    /** Feeds a tap to the layer exactly as osmdroid's confirmed-single-tap path does. */
    internal fun tapForTest(e: MotionEvent): Boolean { val mv = mapView ?: return false; return layer.onSingleTapConfirmed(e, mv) }

    private fun editWp(f: (List<Waypoint>) -> List<Waypoint>) {
        val wps = layer.plan?.waypoints ?: return
        if (selectedWp !in wps.indices) return
        pushUndo(); emit(f(wps))
    }

    private fun addWaypointAtCentre() {
        if (running) return
        val mv = mapView ?: return actions.log("no map: cannot add a waypoint")
        val pr = runCatching { mv.projection }.getOrNull() ?: return
        val c = runCatching { pr.fromPixels(mv.width / 2, mv.height / 2) }.getOrNull() ?: return
        val wps = layer.plan?.waypoints ?: emptyList()
        val next = RouteEditor.added(wps, c.latitude, c.longitude)
            ?: return actions.log("max ${RouteLimits.MAX_WAYPOINTS} waypoints")
        pushUndo(); selectedWp = next.size - 1; emit(next)
    }

    private fun undoClicked() {
        if (running) return
        val prev = undo.pop()
        if (prev == null) { actions.log("nothing to undo"); updateUndoBtn(); return }
        selectedWp = -1; emit(prev)
    }

    private fun clearPlan() {
        if (running) return
        if (layer.plan?.waypoints.isNullOrEmpty()) return
        pushUndo(); selectedWp = -1; emit(emptyList())
    }

    private fun savePlanDialog() {
        if (running) return
        val plan = layer.plan ?: return actions.log("nothing to save")
        if (plan.waypoints.isEmpty()) return actions.log("plan is empty")
        val input = EditText(context).apply { setText(plan.name); hint = "plan name" }
        AlertDialog.Builder(context).setTitle("Save plan").setView(input)
            .setNegativeButton("Cancel", null)
            .setPositiveButton("Save") { _, _ ->
                val name = input.text.toString().trim()
                val p = RoutePlan(name, plan.waypoints)
                runCatching { PlanStore(storeDir).save(p) }
                    .onSuccess { actions.log("saved '$name' (${plan.waypoints.size} wp)") ; emitPlan(p) }
                    .onFailure { actions.log("save failed: ${it.message}") }
            }.show()
    }

    private fun openPlanDialog() {
        if (running) return
        val store = PlanStore(storeDir)
        val names = runCatching { store.names() }.getOrDefault(emptyList())
        if (names.isEmpty()) return actions.log("no saved plans")
        AlertDialog.Builder(context).setTitle("Open plan")
            .setItems(names.toTypedArray()) { _, which ->
                val p = runCatching { store.load(names[which]) }.getOrElse { actions.log("open failed: ${it.message}"); return@setItems }
                pushUndo(); selectedWp = -1; emitPlan(p)
                actions.log("opened '${p.name}' (${p.waypoints.size} wp)")
            }.show()
    }

    private fun pushUndo() { undo.push(layer.plan?.waypoints ?: emptyList()); updateUndoBtn() }
    private fun updateUndoBtn() { undoBtn.text = if (undo.size > 0) "Undo ${undo.size}" else "Undo" }

    /** The one mutation exit: apply locally AND tell MainActivity (navPlan = the new plan). */
    private fun emit(wp: List<Waypoint>) = emitPlan(RoutePlan(layer.plan?.name?.ifEmpty { "Plan" } ?: "Plan", wp))
    private fun emitPlan(p: RoutePlan) { setPlan(p); actions.planChanged(p) }

    private fun refreshWpStrip() {
        val wp = layer.plan?.waypoints.orEmpty()
        if (selectedWp in wp.indices && !running && !addMode) {
            val w = wp[selectedWp]
            wpInfoTv.text = "wp ${selectedWp + 1}/${wp.size}  H ${Units.dist(w.heightM.toDouble())}  " +
                "${Units.speed(w.speedMps.toDouble())}  hover ${w.hoverSec}s" +
                if (w.type != WaypointType.NORMAL) "  ${w.type}" else ""
            wpStrip.visibility = VISIBLE
        } else wpStrip.visibility = GONE
    }

    // ---------------------------------------------------------------- waypoint touch editing (FlightLayer)

    /** Redraw after any plan change (the layer draws the waypoints itself). */
    private fun refreshMarkers() { mapView?.postInvalidate() }

    /** "+ WP" arms ADD mode: every tap on the map drops a waypoint exactly where the finger landed. */
    private fun toggleAddMode() {
        if (running) return
        addMode = !addMode
        addWpBtn.text = if (addMode) "Add: on" else "+ WP"
        if (addMode) selectedWp = -1
        refreshWpStrip()                                   // leaving ADD mode shows the strip for the selected wp
        updateHint(); mapView?.postInvalidate()
    }

    private fun updateHint() {
        val n = layer.plan?.waypoints?.size ?: 0
        val msg = when {
            running -> null
            addMode -> "Tap the map to drop waypoints  ·  tap TAP MAP when done"
            n == 0 -> "Tap + WP, then tap the map to place waypoints"
            else -> null
        }
        hintTv.text = msg ?: ""; hintTv.visibility = if (msg != null) VISIBLE else GONE
    }

    // ---------------------------------------------------------------- hold-to-activate (NAV1 §6 two-step)

    /** Checklist passed -> the Check button becomes the HOLD-TO-FLY button. */
    fun enterHoldToFly() {
        if (running || realMode) return
        checkBtn.visibility = GONE
        holdBtn.visibility = VISIBLE
        resetHoldVisual()
    }

    fun exitHoldToFly() {
        holding = false; holdHandler.removeCallbacks(holdTick)
        holdBtn.visibility = GONE
        if (!running) checkBtn.visibility = VISIBLE
        resetHoldVisual()
    }

    private fun resetHoldVisual() {
        val lp = holdFill.layoutParams; lp.width = 0; holdFill.layoutParams = lp
        holdTv.text = "HOLD 1.2 s"
    }

    private fun onHoldTouch(ev: MotionEvent): Boolean {
        when (ev.actionMasked) {
            MotionEvent.ACTION_DOWN -> if (!holding) { holding = true; holdDone = false; holdStartMs = SystemClock.uptimeMillis(); holdHandler.post(holdTick) }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> if (holding) {
                holding = false; holdHandler.removeCallbacks(holdTick)
                if (!holdDone) actions.log("activation released early")
                exitHoldToFly()
            }
        }
        return true
    }

    private val holdTick = object : Runnable {
        override fun run() {
            if (!holding) return
            val f = (SystemClock.uptimeMillis() - holdStartMs).toFloat() / HOLD_MS
            val lp = holdFill.layoutParams; lp.width = (holdW * f.coerceAtMost(1f)).toInt(); holdFill.layoutParams = lp
            if (f >= 1f) {
                holding = false; holdDone = true
                actions.log("hold complete — activating plan")
                actions.activate()
                exitHoldToFly()
            } else holdHandler.postDelayed(this, 40)
        }
    }

    // ---------------------------------------------------------------- edit freeze while the route runs

    /** MainActivity's poll drives this from pilot.mode. true = ROUTE running: editor frozen, Pause/Skip live. */
    /** 0.13.19-field: on the REAL aircraft the Check/hold-to-fly path is replaced by the one-tap AUTOPILOT chooser (same button, relabelled). */
    @Volatile private var realMode = false
    fun setRealAircraft(real: Boolean) {
        if (real == realMode) return
        realMode = real
        if (real) exitHoldToFly()
        if (!running) checkBtn.text = if (real) "Autopilot" else "Check"
    }

    fun setRunning(r: Boolean, force: Boolean = false) {
        if (running == r && !force) return
        running = r
        val en = !r
        for (b in listOf(addWpBtn, undoBtn, clearBtn, saveBtn, openBtn)) b.isEnabled = en
        checkBtn.isEnabled = en
        checkBtn.text = if (r) "route running" else if (realMode) "Autopilot" else "Check"
        if (r) { selectedWp = -1; exitHoldToFly(); holdBtn.visibility = GONE } else if (checkBtn.visibility != VISIBLE) checkBtn.visibility = VISIBLE
        pauseBtn.visibility = if (r) VISIBLE else GONE
        skipBtn.visibility = if (r) VISIBLE else GONE
        if (r) { addMode = false; addWpBtn.text = "+ WP"; layer.cancelDrag() }
        updateHint(); mapView?.postInvalidate()
        refreshWpStrip()
    }

    /** Keeps the Pause/Resume label honest (MainActivity's poll knows the pilot's true state). */
    fun setPausedUi(p: Boolean) { pausedUi = p; pauseBtn.text = if (p) "Resume" else "Pause" }

    // ---------------------------------------------------------------- the one custom overlay

    /**
     * Draws EVERY map content on each pass: geofence circle, track trail, planned route polyline
     * (active leg yellow), home pin, drone triangle (rotated by yaw). Waypoint circles are drawn
     * here only when there is no real MapView (headless fallback); live pages use draggable Markers.
     * All state is @Volatile / lock-guarded so telemetry threads only need to set fields.
     */
    inner class FlightLayer : Overlay() {
        @Volatile var droneLat = Double.NaN
        @Volatile var droneLon = Double.NaN
        @Volatile var yawDeg = 0.0
        @Volatile var homeKnown = false
        @Volatile var homeLat = 0.0
        @Volatile var homeLon = 0.0
        @Volatile var plan: RoutePlan? = null
        @Volatile var geofenceM = 40f
        @Volatile var activeLeg = -1
        // --- touch editing state (UI thread) ---
        @Volatile var dragIdx = -1                 // waypoint being dragged (drawn at dragLat/dragLon until the finger lifts)
        @Volatile var dragLat = 0.0
        @Volatile var dragLon = 0.0
        @Volatile private var fingerX = 0f
        @Volatile private var fingerY = 0f
        @Volatile private var lift = 0f
        private var gesture = 0                    // 0 none, 1 holding a waypoint, 2 holding a midpoint handle
        private var gIdx = -1
        private var downX = 0f; private var downY = 0f
        private var grabDX = 0f; private var grabDY = 0f   // pin centre minus fingertip at grab time (no hop)
        private var dragging = false
        private var downGrabbed = false            // ACTION_DOWN grabbed a wp/handle: suppress the follow-up tap so it cannot insert again
        private var undoPushed = false
        private var lastMv: MapView? = null
        private var panning = false
        private val panHandler = Handler(Looper.getMainLooper())
        private val slop = android.view.ViewConfiguration.get(ctx0).scaledTouchSlop.toFloat()

        private fun pts(pr: Projection, wps: List<Waypoint>): List<MapHit.P> = wps.map { w -> val q = Point(); pr.toPixels(GeoPoint(w.lat, w.lon), q); MapHit.P(q.x.toFloat(), q.y.toFloat()) }
        private fun haptic(mv: View, kind: Int) { runCatching { mv.performHapticFeedback(kind) } }

        fun cancelDrag() { gesture = 0; dragging = false; dragIdx = -1; gIdx = -1; undoPushed = false; panning = false; panHandler.removeCallbacksAndMessages(null) }

        /** Where the pin should be for the current finger position (offset kept from grab time, lifted above the finger). */
        private fun updatePin(mv: MapView) {
            val pr = runCatching { mv.projection }.getOrNull() ?: return
            var x = fingerX + grabDX; var y = fingerY + grabDY - lift
            x = x.coerceIn(dp(8).toFloat(), (mv.width - dp(8)).toFloat()); y = y.coerceIn(dp(8).toFloat(), mv.height.toFloat())
            val g = runCatching { pr.fromPixels(x.toInt(), y.toInt()) }.getOrNull() ?: return
            dragLat = g.latitude; dragLon = g.longitude; dragIdx = gIdx
            mv.postInvalidate()
        }

        private val panTick = object : Runnable { override fun run() {
            val mv = lastMv ?: return
            if (!dragging || gesture != 1) { panning = false; return }
            val ax = MapHit.edgePan(fingerX, mv.width.toFloat(), dp(MapHit.EDGE_PAN_BAND_DP))
            val ay = MapHit.edgePan(fingerY, mv.height.toFloat(), dp(MapHit.EDGE_PAN_BAND_DP), topBand = dp(MapHit.EDGE_PAN_TOP_DP))
            if (ax != 0f || ay != 0f) { mv.scrollBy((ax * dp(14)).toInt(), (ay * dp(14)).toInt()); updatePin(mv) }
            panHandler.postDelayed(this, 16)
        } }

        override fun onTouchEvent(e: MotionEvent, mv: MapView): Boolean {
            if (running) return false
            val pr = runCatching { mv.projection }.getOrNull() ?: return false
            lastMv = mv
            when (e.actionMasked) {
                MotionEvent.ACTION_DOWN -> {
                    downGrabbed = false
                    val wps = plan?.waypoints ?: return false
                    val p = pts(pr, wps)
                    val i = MapHit.nearest(p, e.x, e.y, dp(MapHit.WP_GRAB_DP))
                    if (i >= 0) {                                   // a waypoint: grab it NOW (68 dp target), select it, drag on movement
                        gesture = 1; gIdx = i; downX = e.x; downY = e.y; fingerX = e.x; fingerY = e.y
                        grabDX = p[i].x - e.x; grabDY = p[i].y - e.y; dragging = false; undoPushed = false; lift = 0f
                        dragLat = wps[i].lat; dragLon = wps[i].lon   // seed at grab: updatePin may never succeed (null projection)
                        selectedWp = i; refreshWpStrip()           // always refresh: the last-added wp is pre-selected while the strip was hidden in ADD mode
                        haptic(mv, android.view.HapticFeedbackConstants.VIRTUAL_KEY); mv.postInvalidate()
                        downGrabbed = true
                        return true
                    }
                    if (wps.size in 2 until RouteLimits.MAX_WAYPOINTS) {   // a midpoint handle: drag it to add a waypoint there
                        val hs = MapHit.midpoints(p, dp(MapHit.MIN_SEGMENT_FOR_HANDLE_DP))
                        var best = -1; var bd = Float.MAX_VALUE
                        for ((k, h) in hs.withIndex()) { val d = hypot(h.second.x - e.x, h.second.y - e.y); if (d <= dp(MapHit.HANDLE_GRAB_DP) && d < bd) { best = k; bd = d } }
                        if (best >= 0) {
                            gesture = 2; gIdx = hs[best].first; downX = e.x; downY = e.y; fingerX = e.x; fingerY = e.y
                            grabDX = hs[best].second.x - e.x; grabDY = hs[best].second.y - e.y; dragging = false; undoPushed = false; lift = 0f
                            haptic(mv, android.view.HapticFeedbackConstants.VIRTUAL_KEY)
                            downGrabbed = true
                            return true
                        }
                    }
                    return false
                }
                MotionEvent.ACTION_MOVE -> {
                    if (gesture == 0) return false
                    if (e.pointerCount > 1) { endGesture(mv, commit = true); return false }
                    fingerX = e.x; fingerY = e.y
                    val moved = hypot(e.x - downX, e.y - downY)
                    if (!dragging && moved > slop) {
                        dragging = true
                        if (gesture == 2) {                           // a handle became a real waypoint: insert at the midpoint, then drag it
                            val wps = plan?.waypoints ?: emptyList()
                            val g = runCatching { pr.fromPixels((fingerX + grabDX).toInt(), (fingerY + grabDY).toInt()) }.getOrNull()
                            val next = if (g != null) RouteEditor.inserted(wps, gIdx, g.latitude, g.longitude) else null
                            if (next == null) { cancelDrag(); return true }
                            pushUndo(); undoPushed = true
                            selectedWp = gIdx + 1; gIdx += 1; gesture = 1
                            emit(next)
                            haptic(mv, android.view.HapticFeedbackConstants.LONG_PRESS)
                        } else if (!undoPushed) { pushUndo(); undoPushed = true; haptic(mv, android.view.HapticFeedbackConstants.LONG_PRESS) }
                        if (!panning) { panning = true; panHandler.postDelayed(panTick, 16) }
                    }
                    if (dragging) { lift = MapHit.lift(moved, dp(MapHit.DRAG_LIFT_DP)); updatePin(mv) }
                    return true
                }
                MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                    if (gesture == 0) return false
                    endGesture(mv, commit = e.actionMasked == MotionEvent.ACTION_UP)
                    return true
                }
            }
            return gesture != 0
        }

        private fun endGesture(mv: MapView, commit: Boolean) {
            val g = gesture; val idx = gIdx; val wasDragging = dragging
            val lat = dragLat; val lon = dragLon; val valid = dragIdx >= 0
            cancelDrag()
            if (commit && wasDragging && g == 1 && valid) {
                val wps = plan?.waypoints
                if (wps != null && idx in wps.indices) emit(RouteEditor.moved(wps, idx, lat, lon))
                haptic(mv, android.view.HapticFeedbackConstants.VIRTUAL_KEY)
            } else if (commit && !wasDragging && g == 2) {        // plain tap on a midpoint handle: insert there
                val wps = plan?.waypoints
                val pr = runCatching { mv.projection }.getOrNull()
                if (wps != null && pr != null && idx in 0 until wps.size - 1) {
                    val a = wps[idx]; val b = wps[idx + 1]
                    val next = RouteEditor.inserted(wps, idx, (a.lat + b.lat) / 2, (a.lon + b.lon) / 2)
                    if (next != null) { pushUndo(); selectedWp = idx + 1; emit(next); haptic(mv, android.view.HapticFeedbackConstants.LONG_PRESS) }
                }
            }
            mv.postInvalidate()
        }

        /** Taps on empty map: ADD mode drops a waypoint at the finger; a tap near the route line inserts one on it; otherwise deselect. */
        override fun onSingleTapConfirmed(e: MotionEvent, mv: MapView): Boolean {
            if (running) return false
            if (downGrabbed) { downGrabbed = false; return false }   // the touch handler already grabbed/committed this gesture
            val pr = runCatching { mv.projection }.getOrNull() ?: return false
            val wps = plan?.waypoints ?: emptyList()
            if (addMode) {
                val g = runCatching { pr.fromPixels(e.x.toInt(), e.y.toInt()) }.getOrNull() ?: return false
                val next = RouteEditor.added(wps, g.latitude, g.longitude)
                if (next == null) { actions.log("max ${RouteLimits.MAX_WAYPOINTS} waypoints"); toggleAddMode(); return true }
                pushUndo(); selectedWp = next.size - 1; emit(next); haptic(mv, android.view.HapticFeedbackConstants.VIRTUAL_KEY)
                return true
            }
            if (wps.size >= 2 && wps.size < RouteLimits.MAX_WAYPOINTS) {
                val hit = MapHit.lineInsertForTap(pts(pr, wps), e.x, e.y, dp(MapHit.LINE_TAP_DP), dp(MapHit.WP_GRAB_DP))
                if (hit != null) {
                    val g = runCatching { pr.fromPixels(hit.x.toInt(), hit.y.toInt()) }.getOrNull()
                    val next = if (g != null) RouteEditor.inserted(wps, hit.segment, g.latitude, g.longitude) else null
                    if (next != null) { pushUndo(); selectedWp = hit.segment + 1; emit(next); haptic(mv, android.view.HapticFeedbackConstants.LONG_PRESS); return true }
                }
            }
            if (selectedWp >= 0) { selectedWp = -1; refreshWpStrip(); mv.postInvalidate(); return true }
            return false
        }

        private val trailLock = Any()
        private val trailDeque = ArrayDeque<GeoPoint>()
        fun trailSize(): Int = synchronized(trailLock) { trailDeque.size }

        fun pushTrail(lat: Double, lon: Double) {
            synchronized(trailLock) {
                val last = trailDeque.lastOrNull()
                if (last == null || abs(last.latitude - lat) > 1e-7 || abs(last.longitude - lon) > 1e-7) {
                    trailDeque.addLast(GeoPoint(lat, lon))
                    while (trailDeque.size > 300) trailDeque.removeFirst()
                }
            }
        }

        private val paint = Paint(Paint.ANTI_ALIAS_FLAG)
        private val txt = Paint(Paint.ANTI_ALIAS_FLAG).apply { textAlign = Paint.Align.CENTER; textSize = dp(10).toFloat().coerceAtLeast(18f) }
        private val path = Path()
        private val p1 = Point()
        private val p2 = Point()
        private val dronePath = Path()

        // osmdroid 6.1.18: the old draw(Canvas, MapView, boolean) forwards to this one (verified
        // against the 6.1.18 artifact bytecode) — override THIS.
        override fun draw(c: Canvas, p: Projection) {
            runCatching { drawSafe(c, p) }.onFailure { Log.w("MapPage", "map layer draw failed: $it") }
        }

        /** Long-press a waypoint (>= edit mode only) -> open the bottom editor strip for it. */
        override fun onLongPress(e: MotionEvent, mv: MapView): Boolean {
            if (running) return false
            val wps = plan?.waypoints ?: return false
            val pr = runCatching { mv.projection }.getOrNull() ?: return false
            var best = -1; var bestD = Float.MAX_VALUE
            for ((i, w) in wps.withIndex()) {
                runCatching { pr.toPixels(GeoPoint(w.lat, w.lon), p1) }
                val d = hypot(p1.x - e.x, p1.y - e.y)
                if (d < dp(MapHit.WP_GRAB_DP) && d < bestD) { best = i; bestD = d }
            }
            if (best < 0) return false
            showWpEditor(best)
            return true
        }

        private val wpTxt = Paint(Paint.ANTI_ALIAS_FLAG).apply { textAlign = Paint.Align.CENTER; typeface = Typeface.DEFAULT_BOLD; color = Color.BLACK }

        /** One waypoint: 32 dp numbered disc (white, ring colour = type), a cyan halo when selected, soft shadow. */
        private fun drawWaypoint(c: Canvas, x: Float, y: Float, n: Int, type: WaypointType, selected: Boolean, scale: Float) {
            val r = dp(16) * scale * (if (selected) 1.12f else 1f)
            paint.style = Paint.Style.FILL; paint.color = Color.argb(80, 0, 0, 0); c.drawCircle(x, y + dp(2) * scale, r + dp(1), paint)
            if (selected) { paint.color = Color.argb(70, 0, 224, 255); c.drawCircle(x, y, r + dp(8), paint) }
            paint.color = Color.argb(245, 255, 255, 255); c.drawCircle(x, y, r, paint)
            paint.style = Paint.Style.STROKE; paint.strokeWidth = dp(3).toFloat()
            paint.color = when (type) { WaypointType.NORMAL -> Color.rgb(200, 40, 40); WaypointType.HOVER -> Color.rgb(240, 160, 0); WaypointType.LANDING -> Color.rgb(30, 160, 90) }
            c.drawCircle(x, y, r - dens * 1.5f, paint)
            if (selected) { paint.strokeWidth = dp(2).toFloat(); paint.color = Color.rgb(0, 190, 220); c.drawCircle(x, y, r + dp(4), paint) }
            wpTxt.textSize = r * 1.0f
            c.drawText(n.toString(), x, y + r * 0.35f, wpTxt)
        }

        private fun drawSafe(c: Canvas, p: Projection) {
            // --- geofence circle (translucent white stroke around home) ---
            if (homeKnown && geofenceM > 0f) {
                p.toPixels(GeoPoint(homeLat, homeLon), p1)
                val r = runCatching { p.metersToPixels(geofenceM) }.getOrDefault(0f)
                if (r > 0f) {
                    paint.style = Paint.Style.STROKE; paint.strokeWidth = dp(2).toFloat()
                    paint.color = Color.argb(110, 255, 255, 255)
                    c.drawCircle(p1.x.toFloat(), p1.y.toFloat(), r, paint)
                }
                // home pin: small white 'H' circle
                paint.style = Paint.Style.FILL; paint.color = Color.WHITE
                c.drawCircle(p1.x.toFloat(), p1.y.toFloat(), dp(7).toFloat(), paint)
                paint.color = Color.BLACK
                txt.color = Color.BLACK; txt.textSize = dp(9).toFloat()
                c.drawText("H", p1.x.toFloat(), p1.y.toFloat() + dp(3).toFloat(), txt)
            }

            // --- planned route: red polyline (+ active leg yellow), then handles + big numbered waypoints ---
            val wp0 = plan?.waypoints.orEmpty()
            // while a waypoint is being dragged it is drawn at the pin position, and the route follows it
            val wp = if (dragIdx in wp0.indices) wp0.mapIndexed { i, w -> if (i == dragIdx) w.copy(lat = dragLat, lon = dragLon) else w } else wp0
            if (wp.isNotEmpty()) {
                paint.style = Paint.Style.STROKE; paint.strokeWidth = dp(3).toFloat()
                if (wp.size >= 2) {
                    path.rewind(); paint.color = Color.argb(230, 255, 60, 60)
                    p.toPixels(GeoPoint(wp[0].lat, wp[0].lon), p1); path.moveTo(p1.x.toFloat(), p1.y.toFloat())
                    for (i in 1 until wp.size) {
                        p.toPixels(GeoPoint(wp[i].lat, wp[i].lon), p1); path.lineTo(p1.x.toFloat(), p1.y.toFloat())
                    }
                    c.drawPath(path, paint)
                    if (activeLeg in 0 until wp.size - 1) {
                        paint.color = Color.argb(255, 255, 220, 0); paint.strokeWidth = dp(4).toFloat()
                        p.toPixels(GeoPoint(wp[activeLeg].lat, wp[activeLeg].lon), p1)
                        p.toPixels(GeoPoint(wp[activeLeg + 1].lat, wp[activeLeg + 1].lon), p2)
                        c.drawLine(p1.x.toFloat(), p1.y.toFloat(), p2.x.toFloat(), p2.y.toFloat(), paint)
                    }
                }
                val sp = pts(p, wp)
                // midpoint handles: drag (or tap) to add a waypoint on that leg. Hidden while running and while a pin is in the air.
                if (!running && dragIdx < 0 && wp.size in 2 until RouteLimits.MAX_WAYPOINTS) {
                    for ((_, h) in MapHit.midpoints(sp, dp(MapHit.MIN_SEGMENT_FOR_HANDLE_DP))) {
                        paint.style = Paint.Style.FILL; paint.color = Color.argb(70, 0, 0, 0); c.drawCircle(h.x, h.y + dp(1), dp(9).toFloat(), paint)
                        paint.color = Color.argb(235, 255, 255, 255); c.drawCircle(h.x, h.y, dp(8).toFloat(), paint)
                        paint.style = Paint.Style.STROKE; paint.strokeWidth = dp(2).toFloat(); paint.color = Color.rgb(200, 40, 40)
                        c.drawLine(h.x - dp(4), h.y, h.x + dp(4), h.y, paint); c.drawLine(h.x, h.y - dp(4), h.x, h.y + dp(4), paint)
                    }
                }
                for ((i, w) in wp.withIndex()) {
                    if (i == dragIdx) continue                      // drawn last, lifted
                    drawWaypoint(c, sp[i].x, sp[i].y, i + 1, w.type, selected = i == selectedWp && !running, scale = 1f)
                }
                if (dragIdx in wp.indices) {                       // the lifted pin, leader line and the finger ring
                    val pin = sp[dragIdx]
                    paint.style = Paint.Style.STROKE; paint.strokeWidth = dp(2).toFloat(); paint.color = Color.argb(170, 255, 255, 255)
                    if (hypot(pin.x - fingerX, pin.y - fingerY) > dp(26)) c.drawLine(fingerX, fingerY, pin.x, pin.y, paint)
                    paint.style = Paint.Style.FILL; paint.color = Color.argb(60, 255, 255, 255); c.drawCircle(fingerX, fingerY, dp(24).toFloat(), paint)
                    paint.style = Paint.Style.STROKE; paint.color = Color.argb(200, 255, 255, 255); c.drawCircle(fingerX, fingerY, dp(24).toFloat(), paint)
                    drawWaypoint(c, pin.x, pin.y, dragIdx + 1, wp[dragIdx].type, selected = true, scale = 1.25f)
                    // exact landing point: four ticks around the pin centre
                    paint.strokeWidth = dp(2).toFloat(); paint.color = Color.argb(230, 0, 224, 255)
                    val r0 = dp(23).toFloat(); val r1 = dp(31).toFloat()
                    c.drawLine(pin.x - r1, pin.y, pin.x - r0, pin.y, paint); c.drawLine(pin.x + r0, pin.y, pin.x + r1, pin.y, paint)
                    c.drawLine(pin.x, pin.y - r1, pin.x, pin.y - r0, paint); c.drawLine(pin.x, pin.y + r0, pin.x, pin.y + r1, paint)
                }
            }

            // --- track trail (blue polyline, last 300 fixes) ---
            val snap = synchronized(trailLock) { ArrayList(trailDeque) }
            if (snap.size >= 2) {
                path.rewind(); paint.style = Paint.Style.STROKE; paint.strokeWidth = dp(3).toFloat()
                paint.color = Color.argb(220, 60, 130, 255)
                p.toPixels(snap[0], p1); path.moveTo(p1.x.toFloat(), p1.y.toFloat())
                for (i in 1 until snap.size) { p.toPixels(snap[i], p1); path.lineTo(p1.x.toFloat(), p1.y.toFloat()) }
                c.drawPath(path, paint)
            }

            // --- phone (0.13.22-field, Ryan): white-ringed blue dot = where YOU are standing, so it can't be
            // mistaken for the cyan drone triangle ---
            if (!phoneLat.isNaN() && !phoneLon.isNaN()) {
                p.toPixels(GeoPoint(phoneLat, phoneLon), p1)
                paint.style = Paint.Style.FILL
                paint.color = Color.argb(80, 0, 120, 255); c.drawCircle(p1.x.toFloat(), p1.y.toFloat(), dp(14).toFloat(), paint)
                paint.color = Color.argb(250, 255, 255, 255); c.drawCircle(p1.x.toFloat(), p1.y.toFloat(), dp(8).toFloat(), paint)
                paint.color = Color.rgb(30, 110, 255); c.drawCircle(p1.x.toFloat(), p1.y.toFloat(), dp(5).toFloat(), paint)
                txt.textSize = dp(9).toFloat(); txt.color = Color.WHITE
                c.drawText("YOU", p1.x.toFloat(), p1.y.toFloat() - dp(13).toFloat(), txt)
            }

            // --- drone: rotated triangle (canvas rotated by telemetry yaw), cyan ---
            if (!droneLat.isNaN() && !droneLon.isNaN()) {
                p.toPixels(GeoPoint(droneLat, droneLon), p1)
                c.save()
                c.translate(p1.x.toFloat(), p1.y.toFloat())
                c.rotate(yawDeg.toFloat())
                val s = dp(10).toFloat()
                dronePath.rewind()
                dronePath.moveTo(0f, -s * 1.4f); dronePath.lineTo(-s, s); dronePath.lineTo(s, s); dronePath.close()
                paint.style = Paint.Style.FILL; paint.color = Color.rgb(0, 230, 230)
                c.drawPath(dronePath, paint)
                paint.style = Paint.Style.STROKE; paint.strokeWidth = dp(1).toFloat(); paint.color = Color.BLACK
                c.drawPath(dronePath, paint)
                c.restore()
            }
        }
    }
}

/**
 * The MapTileProviderBasic that ACTUALLY serves an MBTiles archive in osmdroid 6.1.18.
 * 6.1.18 registers IArchiveFiles ONLY in the MapTileFileArchiveProvider constructor, and the base
 * ctor runs createArchiveProvider BEFORE any subclass property is assigned (the old
 * ArchivingProvider passed `archives` as a ctor property and silently registered none — the
 * offline toggle never served tiles). Fix: capture the ctor args in lateinits (lateinit props have
 * no constructor initializer, so an assignment made during super-init survives), then swap the
 * empty default archive module out of mTileProviderList once the real archive is known.
 */
internal class OfflineArchivingProvider(ctx: Context, src: ITileSource) : MapTileProviderBasic(ctx, src) {
    private lateinit var capReceiver: IRegisterReceiver
    private lateinit var capSource: ITileSource
    private lateinit var defaultArchiveModule: MapTileFileStorageProviderBase
    lateinit var archiveModule: ArchiveModule
        private set

    override fun createArchiveProvider(r: IRegisterReceiver, s: ITileSource): MapTileFileStorageProviderBase =
        super.createArchiveProvider(r, s).also { capReceiver = r; capSource = s; defaultArchiveModule = it }

    fun attachArchives(archs: List<IArchiveFile>) {
        val module = ArchiveModule(capReceiver, capSource, archs.toTypedArray())
        val i = mTileProviderList.indexOf(defaultArchiveModule)
        check(i >= 0) { "archive module missing from provider chain" }
        synchronized(mTileProviderList) { mTileProviderList[i] = module }
        archiveModule = module
    }

    /** JVM-test probe: ask our archive module directly for a tile (synchronous). */
    fun probeArchiveTile(x: Int, y: Int, z: Int): android.graphics.drawable.Drawable? =
        archiveModule.loadFromArchives(MapTileIndex.getTileIndex(z, x, y))
}

/** Archive module pinned to OUR archives (never the base-path scan). ignoreTileSource: our
 *  metadata name is 'offline', not the tile-source name. NOTE: 6.1.18 uses
 *  MapTileIndex.getTileIndex(zoom, x, y) — there is no MapTileIndex.get(...). */
internal class ArchiveModule(r: IRegisterReceiver, s: ITileSource, archs: Array<IArchiveFile>) :
    MapTileFileArchiveProvider(r, s, archs, true) {   // 4th arg = ignoreTileSource
    fun loadFromArchives(idx: Long): android.graphics.drawable.Drawable? = tileLoader.loadTile(idx)
}

/**
 * 0.13.22-field: Esri World Imagery satellite tiles (free for non-commercial use with attribution).
 * osmdroid 6.1.18 packs tile coords into a long and the Esri layout is z/y/x — built explicitly so
 * the placeholder conventions can't bite.
 */
internal val ESRI_SAT: ITileSource = object : XYTileSource(
    "Esri World Imagery", 1, 19, 256, "",
    arrayOf("https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile")
) {
    override fun getTileURLString(pMapTile: Long): String =
        "${baseUrl.trimEnd('/')}/${MapTileIndex.getZoom(pMapTile)}/${MapTileIndex.getY(pMapTile)}/${MapTileIndex.getX(pMapTile)}"
}

/** Fresh offline provider for an MBTiles file. Opens the SQLite handle + spins up provider
 *  threads — call OFF the main thread. getDatabaseFileArchive is platform-nullable and may
 *  throw SQLiteException; callers wrap in runCatching. */
internal fun newOfflineTileProvider(app: Context, mbtiles: File): OfflineArchivingProvider {
    val arch = MBTilesFileArchive.getDatabaseFileArchive(mbtiles)
        ?: error("could not open ${mbtiles.name} as MBTiles")
    arch.setIgnoreTileSource(true)
    return OfflineArchivingProvider(app, TileSourceFactory.MAPNIK)
        .apply { attachArchives(listOf(arch)) }
}
