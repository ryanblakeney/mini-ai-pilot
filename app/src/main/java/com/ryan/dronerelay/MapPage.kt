package com.ryan.dronerelay

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.graphics.Point
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.util.Log
import android.view.Gravity
import android.widget.Button
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import org.osmdroid.config.Configuration
import org.osmdroid.tileprovider.tilesource.TileSourceFactory
import org.osmdroid.util.GeoPoint
import org.osmdroid.views.MapView
import org.osmdroid.views.Projection
import org.osmdroid.views.overlay.Overlay
import java.util.ArrayDeque
import kotlin.math.abs

/** Button plumbing for the map page (NAV1 §1). */
data class MapActions(val video: () -> Unit, val stop: () -> Unit)

/**
 * The map page (NAV1 Step B): osmdroid tiles underneath, one custom Overlay drawing drone (rotated
 * triangle from yaw), home pin, geofence circle, planned route (numbered waypoints, active leg
 * yellow) and the blue track trail. Chrome mirrors the FlyHud style: dark scrims, white shadowed
 * text, >=48dp touch targets, and the SAME big red STOP bottom-centre so STOP is always one tap
 * from either page. Everything the layer shows lives in [FlightLayer] @Volatile fields, updated
 * from telemetry; the MapView itself is created inside runCatching so a headless/broken-tiles
 * environment still gets a working page (chrome only).
 */
class MapPage(ctx: Context, private val actions: MapActions) : FrameLayout(ctx) {
    companion object {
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

    private val layer = FlightLayer()

    init {
        setBackgroundColor(Color.BLACK)
        initOsmdroid(ctx)   // MUST precede MapView creation

        mapView = runCatching {
            MapView(ctx).apply {
                setTileSource(TileSourceFactory.MAPNIK)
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
            v.setShadowLayer(3f, 0f, 1f, Color.BLACK)
            v.setLayerType(LAYER_TYPE_SOFTWARE, null)
            return v
        }
        fun strip(t: String, size: Float = 10f) = shade(TextView(ctx), size).apply { text = t; setPadding(dp(5), 0, dp(5), 0) }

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
        addView(topBar)

        // ---------- bottom-left info strip ----------
        infoTv = shade(TextView(ctx), 10.5f).apply {
            typeface = Typeface.MONOSPACE; text = "trail -- pts  route --"
            setPadding(dp(6), dp(3), dp(8), dp(3)); setBackgroundColor(Color.argb(150, 0, 0, 0))
        }
        run { val lp = LayoutParams(-2, -2, Gravity.BOTTOM or Gravity.START); lp.setMargins(dp(4), 0, 0, dp(6)); addView(infoTv, lp) }

        // ---------- STOP: exactly the FlyHud.stopBtn style/size/position (NAV1 §1) ----------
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
    }

    // ---------------------------------------------------------------- public surface

    fun setStatus(s: String) { statusTv.text = s }

    /** Draw (or clear) a planned route. */
    fun setPlan(p: RoutePlan?) {
        layer.plan = p
        routeLabel = if (p == null) "route --" else "route ${p.name} (${p.waypoints.size})"
        infoTv.text = "trail ${layer.trailSize()} pts  $routeLabel"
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

    // ---------------------------------------------------------------- the one custom overlay

    /**
     * Draws EVERY map content on each pass: geofence circle, track trail, planned route (red,
     * numbered circles, active leg yellow), home pin, drone triangle (rotated by yaw). All state
     * is @Volatile / lock-guarded so telemetry threads only need to set fields.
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

            // --- planned route: red polyline + numbered waypoint circles, active leg yellow ---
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
                val rPx = dp(14).toFloat()   // ~28 px diameter on the density-1 test canvas
                for ((i, w) in wp.withIndex()) {
                    p.toPixels(GeoPoint(w.lat, w.lon), p1)
                    paint.style = Paint.Style.FILL; paint.color = Color.argb(150, 255, 255, 255)
                    c.drawCircle(p1.x.toFloat(), p1.y.toFloat(), rPx, paint)
                    txt.color = Color.BLACK; txt.textSize = rPx
                    c.drawText((i + 1).toString(), p1.x.toFloat(), p1.y.toFloat() + rPx * 0.35f, txt)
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
