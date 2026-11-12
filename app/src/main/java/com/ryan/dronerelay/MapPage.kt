package com.ryan.dronerelay

import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.graphics.Point
import android.graphics.Typeface
import android.graphics.drawable.BitmapDrawable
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
import org.osmdroid.util.GeoPoint
import org.osmdroid.util.MapTileIndex
import org.osmdroid.views.MapView
import org.osmdroid.views.Projection
import org.osmdroid.views.overlay.Marker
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
    private var lastInvalidateMs = 0L
    private var centered = false
    private var routeLabel = "route --"

    // --- chrome (public so tests and MainActivity can drive them) ---
    val videoBtn: Button
    val statusTv: TextView
    val batteryTv: TextView
    val satsTv: TextView
    val infoTv: TextView
    val stopBtn: Button
    val mapView: MapView?

    // --- Step C editor chrome (public for tests) ---
    val statsTv: TextView          // live "138 m ~ 5:20"
    val wpStrip: LinearLayout      // per-waypoint strip (shown on long-press)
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
    private var offlineOn = false
    private var offlineToggling = false        // toggle re-entry guard (main thread only)
    @Volatile private var savingTiles = false
    @Volatile private var tileSaveCancelled = false

    private val layer = FlightLayer()

    // --- editor state (single source of truth lives in MainActivity.navPlan; everything flows via setPlan) ---
    private val undo = UndoStack<List<Waypoint>>()
    private var selectedWp = -1
    private var appliedPlan: RoutePlan? = null
    private var running = false
    private var pausedUi = false
    private var wpMarkers = mutableListOf<Marker>()
    private val storeDir = File(ctx.applicationContext.filesDir, "plans")

    // --- hold-to-activate (1.2 s press; release early = abort) ---
    private val holdHandler = Handler(Looper.getMainLooper())
    private var holdStartMs = 0L
    private var holding = false
    private var holdDone = false
    private val holdW: Int get() = dp(130)

    init {
        setBackgroundColor(Color.BLACK)
        initOsmdroid(ctx)   // MUST precede MapView creation

        mapView = runCatching {
            // Plain ONLINE provider — it never carries archives; the offline MBTiles provider is
            // built fresh on each toggle (newOfflineTileProvider) and swapped via setTileProvider.
            val provider = MapTileProviderBasic(ctx.applicationContext, TileSourceFactory.MAPNIK)
            MapView(ctx, provider).apply {
                setTileSource(TileSourceFactory.MAPNIK)
                setUseDataConnection(true)
                setMultiTouchControls(true)
                controller.setZoom(17.0)
                controller.setCenter(GeoPoint(0.0, 0.0))
                overlays.add(layer)
            }
        }.onFailure { Log.w("MapPage", "MapView unavailable (headless env?): $it") }.getOrNull()
        if (mapView != null) addView(mapView, LayoutParams(-1, -1))
        layer.drawWpDots = mapView == null   // markers do the circles when the real map is alive

        fun shade(v: TextView, size: Float, color: Int = Color.WHITE): TextView {
            v.textSize = size; v.setTextColor(color)
            v.setShadowLayer(3f, 0f, 1f, Color.BLACK)
            v.setLayerType(LAYER_TYPE_SOFTWARE, null)
            return v
        }
        fun strip(t: String, size: Float = 10f) = shade(TextView(ctx), size).apply { text = t; setPadding(dp(5), 0, dp(5), 0) }
        fun smallBtn(t: String, size: Float = 9.5f) = Button(ctx).apply {
            text = t; textSize = size; isAllCaps = false; setTextColor(Color.WHITE)
            minWidth = 0; minHeight = 0; setPadding(0, 0, 0, 0)
            background = GradientDrawable().apply {
                cornerRadius = dp(8).toFloat(); setColor(Color.argb(160, 18, 18, 24))
                setStroke(dp(1), Color.argb(180, 255, 255, 255))
            }
            setShadowLayer(2f, 0f, 1f, Color.BLACK); setLayerType(LAYER_TYPE_SOFTWARE, null)
        }

        // ---------- top bar: Video / status / battery / sats ----------
        val topBar = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            setBackgroundColor(Color.argb(150, 0, 0, 0)); setPadding(dp(6), dp(2), dp(6), dp(2))
            layoutParams = LayoutParams(-1, -2, Gravity.TOP)
        }
        videoBtn = Button(ctx).apply {
            text = "Video"; textSize = 8.5f; isAllCaps = false; setTextColor(Color.WHITE)
            minWidth = 0; minHeight = 0; setPadding(0, 0, 0, 0)
            background = GradientDrawable().apply {
                shape = GradientDrawable.OVAL; setColor(Color.argb(150, 18, 18, 24))
                setStroke(dp(2), Color.argb(210, 255, 255, 255))
            }
            setShadowLayer(3f, 0f, 1f, Color.BLACK); setLayerType(LAYER_TYPE_SOFTWARE, null)
            setOnClickListener { actions.video() }
        }
        topBar.addView(videoBtn, LayoutParams(dp(48), dp(48)))
        statusTv = strip("Map", 10.5f).apply { layoutParams = LinearLayout.LayoutParams(0, -2, 1f) }
        batteryTv = strip("--%"); satsTv = strip("GPS --")
        topBar.addView(statusTv); topBar.addView(batteryTv); topBar.addView(satsTv)
        // ---------- Step D offline controls (top bar: never touches STOP, always reachable) ----------
        saveAreaBtn = Button(ctx).apply {
            text = "Save area"; textSize = 8.5f; isAllCaps = false; setTextColor(Color.WHITE)
            minWidth = 0; minHeight = 0; setPadding(0, 0, 0, 0)
            background = GradientDrawable().apply {
                cornerRadius = dp(8).toFloat(); setColor(Color.argb(160, 18, 18, 24))
                setStroke(dp(1), Color.argb(180, 255, 255, 255))
            }
            setShadowLayer(2f, 0f, 1f, Color.BLACK); setLayerType(LAYER_TYPE_SOFTWARE, null)
            setOnClickListener { saveVisibleArea() }
        }
        run { val lp = LayoutParams(dp(64), dp(48)); lp.leftMargin = dp(3); topBar.addView(saveAreaBtn, lp) }
        offlineBtn = Button(ctx).apply {
            text = "Offline: off"; textSize = 8.5f; isAllCaps = false; setTextColor(Color.WHITE)
            minWidth = 0; minHeight = 0; setPadding(0, 0, 0, 0)
            background = GradientDrawable().apply {
                cornerRadius = dp(8).toFloat(); setColor(Color.argb(160, 18, 18, 24))
                setStroke(dp(1), Color.argb(180, 255, 255, 255))
            }
            setShadowLayer(2f, 0f, 1f, Color.BLACK); setLayerType(LAYER_TYPE_SOFTWARE, null)
            setOnClickListener { toggleOffline() }
        }
        run { val lp = LayoutParams(dp(72), dp(48)); lp.leftMargin = dp(3); topBar.addView(offlineBtn, lp) }
        addView(topBar)

        // ---------- bottom-left info strip ----------
        infoTv = shade(TextView(ctx), 10.5f).apply {
            typeface = Typeface.MONOSPACE; text = "trail -- pts  route --"
            setPadding(dp(6), dp(3), dp(8), dp(3)); setBackgroundColor(Color.argb(150, 0, 0, 0))
        }
        run { val lp = LayoutParams(-2, -2, Gravity.BOTTOM or Gravity.START); lp.setMargins(dp(4), 0, 0, dp(6)); addView(infoTv, lp) }

        // ---------- STOP: exactly the FlyHud style/size/position (NAV1 §1) — always free ----------
        stopBtn = Button(ctx).apply {
            text = "STOP"; textSize = 24f; isAllCaps = false; setTextColor(Color.WHITE)
            background = GradientDrawable().apply {
                cornerRadius = dp(12).toFloat(); setColor(Color.rgb(200, 0, 0))
                setStroke(dp(2), Color.argb(200, 255, 255, 255))
            }
            setShadowLayer(3f, 0f, 1f, Color.BLACK); setLayerType(LAYER_TYPE_SOFTWARE, null)
            setOnClickListener { actions.stop() }
        }
        run { val lp = LayoutParams(dp(200), dp(60), Gravity.BOTTOM or Gravity.CENTER_HORIZONTAL); lp.bottomMargin = dp(10); addView(stopBtn, lp) }

        // ================= STEP C: editor column (stats / wp strip / edit bar), stacked ABOVE STOP =================
        val editCol = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL; gravity = Gravity.CENTER_HORIZONTAL
            setBackgroundColor(Color.argb(120, 0, 0, 0))
        }
        statsTv = shade(TextView(ctx), 10f).apply {
            text = RouteEditor.timeLabel(null); gravity = Gravity.CENTER
            typeface = Typeface.MONOSPACE; setPadding(dp(6), dp(2), dp(6), 0)
        }
        editCol.addView(statsTv, LayoutParams(-2, -2))

        wpStrip = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            visibility = GONE; setPadding(dp(2), 0, dp(2), 0)
        }
        fun wpBtn(t: String, f: () -> Unit) = smallBtn(t).apply { setOnClickListener { if (!running) f() } }
        wpInfoTv = shade(TextView(ctx), 9f).apply { text = "wp -/-"; setPadding(dp(4), 0, dp(4), 0) }
        hDecBtn = wpBtn("H−") { editWp { RouteEditor.heightStep(it, selectedWp, -1) } }
        hIncBtn = wpBtn("H+") { editWp { RouteEditor.heightStep(it, selectedWp, 1) } }
        vDecBtn = wpBtn("v−") { editWp { RouteEditor.speedStep(it, selectedWp, -1) } }
        vIncBtn = wpBtn("v+") { editWp { RouteEditor.speedStep(it, selectedWp, 1) } }
        tDecBtn = wpBtn("h−") { editWp { RouteEditor.hoverStep(it, selectedWp, -5) } }
        tIncBtn = wpBtn("h+") { editWp { RouteEditor.hoverStep(it, selectedWp, 5) } }
        typeBtn = wpBtn("type") { editWp { RouteEditor.cycledType(it, selectedWp) } }
        delBtn = wpBtn("del") {
            val wps = layer.plan?.waypoints ?: return@wpBtn
            pushUndo(); val next = RouteEditor.removed(wps, selectedWp)
            selectedWp = if (next.isEmpty()) -1 else selectedWp.coerceAtMost(next.size - 1)
            emit(next)
        }
        wpStrip.addView(wpInfoTv)
        for (b in listOf(hDecBtn, hIncBtn, vDecBtn, vIncBtn, tDecBtn, tIncBtn, typeBtn, delBtn)) {
            val lp = LinearLayout.LayoutParams(dp(48), dp(48)); lp.setMargins(dp(1), 0, dp(1), 0); wpStrip.addView(b, lp)
        }
        editCol.addView(wpStrip, LayoutParams(-2, dp(48)))

        editBar = LinearLayout(ctx).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL; setPadding(dp(2), 0, dp(2), dp(2)) }
        addWpBtn = smallBtn("+ WP").apply { setOnClickListener { addWaypointAtCentre() } }
        undoBtn = smallBtn("Undo").apply { setOnClickListener { undoClicked() } }
        clearBtn = smallBtn("Clear").apply { setOnClickListener { clearPlan() } }
        saveBtn = smallBtn("Save").apply { setOnClickListener { savePlanDialog() } }
        openBtn = smallBtn("Open").apply { setOnClickListener { openPlanDialog() } }
        for (b in listOf(addWpBtn, undoBtn, clearBtn, saveBtn, openBtn)) {
            val lp = LinearLayout.LayoutParams(dp(64), dp(48)); lp.setMargins(dp(2), 0, dp(2), 0); editBar.addView(b, lp)
        }
        editCol.addView(editBar, LayoutParams(-2, dp(48)))
        run { val lp = LayoutParams(-2, -2, Gravity.BOTTOM or Gravity.CENTER_HORIZONTAL); lp.bottomMargin = dp(76); addView(editCol, lp) }

        // ---------- pre-flight Check + hold-to-fly (bottom-right, big, stacked above STOP) ----------
        checkBtn = Button(ctx).apply {
            text = "Check"; textSize = 13f; isAllCaps = false; setTextColor(Color.WHITE)
            background = GradientDrawable().apply {
                cornerRadius = dp(10).toFloat(); setColor(Color.argb(200, 16, 90, 40))
                setStroke(dp(2), Color.argb(210, 255, 255, 255))
            }
            setShadowLayer(3f, 0f, 1f, Color.BLACK); setLayerType(LAYER_TYPE_SOFTWARE, null)
            setOnClickListener { actions.check() }
        }
        run { val lp = LayoutParams(dp(104), dp(56), Gravity.BOTTOM or Gravity.END); lp.bottomMargin = dp(76); lp.rightMargin = dp(6); addView(checkBtn, lp) }

        holdFill = View(ctx).apply { setBackgroundColor(Color.argb(190, 90, 220, 110)) }
        holdTv = shade(TextView(ctx), 12f).apply { text = "HOLD 1.2 s"; gravity = Gravity.CENTER }
        holdBtn = FrameLayout(ctx).apply {
            visibility = GONE; isClickable = true
            background = GradientDrawable().apply {
                cornerRadius = dp(10).toFloat(); setColor(Color.argb(220, 20, 70, 30))
                setStroke(dp(2), Color.argb(220, 255, 255, 255))
            }
            addView(holdFill, LayoutParams(0, -1, Gravity.START))
            addView(holdTv, LayoutParams(-1, -1))
            setOnTouchListener { _, ev -> onHoldTouch(ev) }
        }
        run { val lp = LayoutParams(dp(130), dp(56), Gravity.BOTTOM or Gravity.END); lp.bottomMargin = dp(76); lp.rightMargin = dp(6); addView(holdBtn, lp) }

        pauseBtn = Button(ctx).apply {
            text = "Pause"; textSize = 11f; isAllCaps = false; setTextColor(Color.WHITE); visibility = GONE
            background = GradientDrawable().apply {
                cornerRadius = dp(10).toFloat(); setColor(Color.argb(180, 30, 60, 120))
                setStroke(dp(2), Color.argb(200, 255, 255, 255))
            }
            setShadowLayer(3f, 0f, 1f, Color.BLACK); setLayerType(LAYER_TYPE_SOFTWARE, null)
        }
        pauseBtn.setOnClickListener { pausedUi = !pausedUi; pauseBtn.text = if (pausedUi) "Resume" else "Pause"; actions.pauseToggle() }
        run { val lp = LayoutParams(dp(104), dp(56), Gravity.BOTTOM or Gravity.END); lp.bottomMargin = dp(138); lp.rightMargin = dp(6); addView(pauseBtn, lp) }

        skipBtn = Button(ctx).apply {
            text = "Skip wp"; textSize = 11f; isAllCaps = false; setTextColor(Color.WHITE); visibility = GONE
            background = GradientDrawable().apply {
                cornerRadius = dp(10).toFloat(); setColor(Color.argb(180, 30, 60, 120))
                setStroke(dp(2), Color.argb(200, 255, 255, 255))
            }
            setShadowLayer(3f, 0f, 1f, Color.BLACK); setLayerType(LAYER_TYPE_SOFTWARE, null)
            setOnClickListener { actions.skip() }
        }
        run { val lp = LayoutParams(dp(104), dp(56), Gravity.BOTTOM or Gravity.END); lp.bottomMargin = dp(200); lp.rightMargin = dp(6); addView(skipBtn, lp) }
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
        if (!centered && (t.lat != 0.0 || t.lon != 0.0)) {
            val mv = mapView
            if (mv != null) {
                centered = true
                runCatching { mv.controller.setCenter(GeoPoint(t.lat, t.lon)) }
            }
        }
        val now = System.currentTimeMillis()
        if (now - lastInvalidateMs > 200) { lastInvalidateMs = now; mapView?.postInvalidate() }
    }

    /** Forward the activity lifecycle so osmdroid can pause its tile loading (no leaks, no warnings). */
    fun resumeMap() = runCatching { mapView?.onResume() }
    fun pauseMap() = runCatching { mapView?.onPause() }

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

    /**
     * Tile-source toggle.
     * OFF -> ON: the ENTIRE heavy block (SQLite COUNT(*), MBTiles handle open, provider build)
     * runs on a daemon thread and posts back to main to swap the provider — no disk I/O on the
     * UI thread. Any failure logs and stays online (setUseDataConnection is never touched before
     * the swap succeeds).
     * ON -> OFF: builds a FRESH online provider and swaps that in.
     * osmdroid 6.1.18 GOTCHA: setTileProvider DETACHES the provider it replaces (module executors
     * shut down — non-restartable; archives closed). A detached provider can NEVER be reused, so
     * the init provider must not be restored after offline was installed; a FRESH provider per
     * switch is the leak-free pattern — osmdroid recycles whatever it replaces.
     * The library has NO MBTilesFileProvider tile source (sample-app class); the supported hook
     * is MBTilesFileArchive attached to the archive chain — see OfflineArchivingProvider below.
     */
    private fun toggleOffline() {
        val mv = mapView ?: return actions.log("no map: offline tiles unavailable")
        if (offlineToggling) return
        if (!offlineOn) {
            val f = offlineFile
            if (!f.exists() || f.length() == 0L) return actions.log("no offline map yet — press Save area first")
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
                        offlineOn = true; offlineBtn.text = "Offline: on"
                        actions.log("offline map ON ($n tiles)")
                        mv.postInvalidate()
                    }.onFailure {
                        actions.log("offline map failed: ${it.message} — staying online")
                        // never left setUseDataConnection(false) in any failure path: still online
                    }
                }
            }
            worker.isDaemon = true; worker.start()
        } else {
            runCatching {
                // NEVER restore the init provider — it was detached when offline was installed.
                val online = MapTileProviderBasic(context.applicationContext, TileSourceFactory.MAPNIK)
                mv.setTileProvider(online)
                mv.setUseDataConnection(true)
            }.onFailure { actions.log("restore online provider failed: ${it.message}") }
            offlineOn = false; offlineBtn.text = "Offline: off"
            actions.log("offline map off — online tiles")
            mv.postInvalidate()
        }
    }

    // ---------------------------------------------------------------- editor edits (all via RouteEditor, all undo-pushed)

    /** Exposed for the long-press handler and the render tests. */
    fun showWpEditor(i: Int) { selectedWp = i; refreshWpStrip() }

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
        if (selectedWp in wp.indices && !running) {
            val w = wp[selectedWp]
            wpInfoTv.text = "wp ${selectedWp + 1}/${wp.size}  H ${w.heightM.toInt()}m  " +
                "v%.1fm/s  hover ${w.hoverSec}s".format(w.speedMps) +
                if (w.type != WaypointType.NORMAL) "  ${w.type}" else ""
            wpStrip.visibility = VISIBLE
        } else wpStrip.visibility = GONE
    }

    // ---------------------------------------------------------------- waypoint markers (drag in edit mode)

    private fun wpIcon(n: Int): BitmapDrawable {
        val size = dp(30).coerceAtLeast(24)
        val bmp = Bitmap.createBitmap(size, size, Bitmap.Config.ARGB_8888)
        val c = Canvas(bmp)
        val p = Paint(Paint.ANTI_ALIAS_FLAG)
        p.color = Color.argb(235, 255, 255, 255); c.drawCircle(size / 2f, size / 2f, size / 2f - 1.5f, p)
        p.style = Paint.Style.STROKE; p.strokeWidth = 2f; p.color = Color.rgb(200, 40, 40); c.drawCircle(size / 2f, size / 2f, size / 2f - 2f, p)
        p.style = Paint.Style.FILL; p.color = Color.BLACK
        p.textSize = size * 0.55f; p.textAlign = Paint.Align.CENTER
        c.drawText(n.toString(), size / 2f, size / 2f + size * 0.19f, p)
        return BitmapDrawable(context.resources, bmp).apply { setBounds(0, 0, size, size) }
    }

    private val dragListener = object : Marker.OnMarkerDragListener {
        override fun onMarkerDragStart(m: Marker) { if (!running) pushUndo() }
        override fun onMarkerDrag(m: Marker) {}
        override fun onMarkerDragEnd(m: Marker) {
            if (running) return
            val i = wpMarkers.indexOf(m)
            if (i < 0 || i >= (layer.plan?.waypoints?.size ?: 0)) return
            emit(RouteEditor.moved(layer.plan!!.waypoints, i, m.position.latitude, m.position.longitude))
        }
    }

    /** Rebuilds the draggable numbered markers after every plan change (edit mode) / freezes them (ROUTE). */
    private fun refreshMarkers() {
        val mv = mapView ?: return
        for (m in wpMarkers) mv.overlays.remove(m)
        wpMarkers.clear()
        for ((i, w) in layer.plan?.waypoints.orEmpty().withIndex()) {
            val mk = Marker(mv).apply {
                setIcon(wpIcon(i + 1)); setAnchor(0.5f, 0.5f); setPanToView(false)
                setPosition(GeoPoint(w.lat, w.lon))
                setDraggable(!running)
                setOnMarkerDragListener(dragListener)
            }
            wpMarkers += mk; mv.overlays.add(mk)
        }
        mv.postInvalidate()
    }

    // ---------------------------------------------------------------- hold-to-activate (NAV1 §6 two-step)

    /** Checklist passed -> the Check button becomes the HOLD-TO-FLY button. */
    fun enterHoldToFly() {
        if (running) return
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
    fun setRunning(r: Boolean, force: Boolean = false) {
        if (running == r && !force) return
        running = r
        val en = !r
        for (b in listOf(addWpBtn, undoBtn, clearBtn, saveBtn, openBtn)) b.isEnabled = en
        checkBtn.isEnabled = en
        checkBtn.text = if (r) "route running" else "Check"
        if (r) { selectedWp = -1; exitHoldToFly(); holdBtn.visibility = GONE } else if (checkBtn.visibility != VISIBLE) checkBtn.visibility = VISIBLE
        pauseBtn.visibility = if (r) VISIBLE else GONE
        skipBtn.visibility = if (r) VISIBLE else GONE
        for (m in wpMarkers) runCatching { m.setDraggable(en) }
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
        @Volatile var drawWpDots = false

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
                val d = hypot((p1.x - e.x).toDouble(), (p1.y - e.y).toDouble()).toFloat()
                if (d < dp(30).toFloat() && d < bestD) { best = i; bestD = d }
            }
            if (best < 0) return false
            showWpEditor(best)
            return true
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

            // --- planned route: red polyline (+ active leg yellow), numbered waypoint circles as fallback ---
            val wp = plan?.waypoints.orEmpty()
            if (wp.size >= 1) {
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
                if (drawWpDots) {
                    val rPx = dp(14).toFloat()   // ~28 px diameter on the density-1 test canvas
                    for ((i, w) in wp.withIndex()) {
                        p.toPixels(GeoPoint(w.lat, w.lon), p1)
                        paint.style = Paint.Style.FILL; paint.color = Color.argb(150, 255, 255, 255)
                        c.drawCircle(p1.x.toFloat(), p1.y.toFloat(), rPx, paint)
                        txt.color = Color.BLACK; txt.textSize = rPx
                        c.drawText((i + 1).toString(), p1.x.toFloat(), p1.y.toFloat() + rPx * 0.35f, txt)
                    }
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
