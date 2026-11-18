package com.ryan.dronerelay.live

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.os.Handler
import android.os.Looper
import android.view.View
import com.ryan.dronerelay.pilot.plan.RoutePoint
import kotlin.math.cos
import kotlin.math.sin

/**
 * INT-1 World view: a cheap Canvas panel (display only, never touchable), redrawn at 2 Hz while visible, OFF by default.
 * Left: top-down occupancy (heading-up, 10/20/40 m rings, aircraft, planned path green, safe backup orange).
 * Right: side strip along the heading (distance ahead x height relative to the aircraft) with metre ticks.
 * Bottom line: nearest obstacle ahead in metres (+ its width/height), speed, stop distance, shadow planner verdict.
 */
class WorldView(ctx: Context, private val snapshot: () -> WorldSnapshot?) : View(ctx) {
    private val dens = ctx.resources.displayMetrics.density
    private val bg = Paint().apply { color = Color.argb(150, 8, 10, 14) }
    private val cellP = Paint().apply { isAntiAlias = false }
    private val ring = Paint().apply { color = Color.argb(70, 255, 255, 255); style = Paint.Style.STROKE; strokeWidth = 1f * dens; isAntiAlias = true }
    private val txt = Paint().apply { color = Color.WHITE; textSize = 11f * dens; isAntiAlias = true }
    private val small = Paint().apply { color = Color.argb(200, 255, 255, 255); textSize = 9f * dens; isAntiAlias = true }
    private val plan = Paint().apply { color = Color.rgb(60, 220, 90); style = Paint.Style.STROKE; strokeWidth = 2.5f * dens; isAntiAlias = true }
    private val backup = Paint().apply { color = Color.rgb(255, 150, 30); style = Paint.Style.STROKE; strokeWidth = 2.5f * dens; isAntiAlias = true }
    private val me = Paint().apply { color = Color.rgb(80, 170, 255); isAntiAlias = true }
    private val h = Handler(Looper.getMainLooper())
    private var snap: WorldSnapshot? = null
    private val tick = object : Runnable { override fun run() {
        if (visibility == VISIBLE) { snap = runCatching { snapshot() }.getOrNull(); invalidate(); h.postDelayed(this, 500L) }
    } }
    init { isClickable = false; isFocusable = false; visibility = GONE }
    fun show(on: Boolean) { visibility = if (on) VISIBLE else GONE; h.removeCallbacks(tick); if (on) h.post(tick) }
    override fun onDetachedFromWindow() { h.removeCallbacks(tick); super.onDetachedFromWindow() }

    private fun heightColor(upM: Float): Int = when { upM < 0.5f -> Color.rgb(120, 120, 120); upM < 2f -> Color.rgb(230, 200, 60); upM < 5f -> Color.rgb(240, 130, 40); else -> Color.rgb(230, 60, 60) }

    override fun onDraw(c: Canvas) {
        val w = width.toFloat(); val hh = height.toFloat()
        c.drawRoundRect(0f, 0f, w, hh, 12f * dens, 12f * dens, bg)
        val s = snap
        val nav = s?.aircraft
        val mapW = w * 0.62f; val footer = 22f * dens
        val cx = mapW / 2; val cy = (hh - footer) * 0.72f
        val range = 40f                                    // metres from the aircraft to the top of the map
        val pxPerM = (cy - 6f * dens) / range
        if (nav == null || s == null) { c.drawText(if (s == null) "World view" else "no aircraft position yet", 10f * dens, 20f * dens, txt); return }
        val yaw = Math.toRadians(nav.yawDeg.toDouble()); val cs = cos(yaw).toFloat(); val sn = sin(yaw).toFloat()
        fun mapX(n: Float, e: Float) = cx + ((-(n - nav.north) * sn + (e - nav.east) * cs)) * pxPerM
        fun mapY(n: Float, e: Float) = cy - (((n - nav.north) * cs + (e - nav.east) * sn)) * pxPerM
        for (r in floatArrayOf(10f, 20f, 40f)) { c.drawCircle(cx, cy, r * pxPerM, ring); c.drawText("${r.toInt()}", cx + 2f * dens, cy - r * pxPerM + 9f * dens, small) }
        // occupied cells (colour = height above the aircraft's take-off datum is shown relative to the aircraft)
        val cells = s.cells; val cellPx = maxOf(2f, 0.25f * pxPerM)
        for (i in 0 until cells.size / 3) {
            val x = mapX(cells[3 * i], cells[3 * i + 1]); val y = mapY(cells[3 * i], cells[3 * i + 1])
            if (x < 0 || x > mapW || y < 0 || y > hh - footer) continue
            cellP.color = heightColor(-cells[3 * i + 2] + 0f)        // height above the take-off level
            c.drawRect(x, y, x + cellPx, y + cellPx, cellP)
        }
        fun path(pts: List<RoutePoint>?, p: Paint) {
            if (pts == null || pts.size < 2) return
            val pa = Path(); pa.moveTo(mapX(pts[0].north, pts[0].east), mapY(pts[0].north, pts[0].east))
            for (k in 1 until pts.size) pa.lineTo(mapX(pts[k].north, pts[k].east), mapY(pts[k].north, pts[k].east)); c.drawPath(pa, p)
        }
        val d = s.decision
        path(d?.backup, backup); path(d?.chosen, plan)
        val tri = Path().apply { moveTo(cx, cy - 8f * dens); lineTo(cx - 5f * dens, cy + 6f * dens); lineTo(cx + 5f * dens, cy + 6f * dens); close() }
        c.drawPath(tri, me)
        // side strip: ahead (0..40 m) x up (-8..+12 m relative to the aircraft), only cells in the 3 m corridor
        val sx0 = mapW + 8f * dens; val sx1 = w - 6f * dens; val sTop = 8f * dens; val sBot = hh - footer - 6f * dens
        c.drawRect(sx0, sTop, sx1, sBot, ring)
        fun sideX(ahead: Float) = sx0 + (ahead / 40f) * (sx1 - sx0)
        val upMin = -8f; val upMax = 12f
        fun sideY(up: Float) = sBot - ((up - upMin) / (upMax - upMin)) * (sBot - sTop)
        for (a in intArrayOf(10, 20, 30)) { c.drawLine(sideX(a.toFloat()), sTop, sideX(a.toFloat()), sBot, ring); c.drawText("$a", sideX(a.toFloat()) + 1f, sBot - 2f, small) }
        c.drawLine(sx0, sideY(0f), sx1, sideY(0f), plan)
        for (i in 0 until cells.size / 3) {
            val b = WorldMath.toBodyFrame(cells[3 * i], cells[3 * i + 1], cells[3 * i + 2], nav.north, nav.east, nav.down, nav.yawDeg)
            if (b[0] < 0f || b[0] > 40f || kotlin.math.abs(b[1]) > WorldMath.CORRIDOR_HALF_WIDTH_M || b[2] < upMin || b[2] > upMax) continue
            cellP.color = heightColor(-cells[3 * i + 2]); val x = sideX(b[0]); val y = sideY(b[2]); c.drawRect(x, y, x + 2f * dens, y + 2f * dens, cellP)
        }
        // readouts
        val ob = WorldMath.nearestAhead(cells, nav.north, nav.east, nav.down, nav.yawDeg)
        val ahead = if (ob == null) "clear 40 m" else "%.1f m ahead  w %.1f  h %.1f (top %+.1f m)".format(ob.distM, ob.widthM, ob.heightM, ob.topAboveAircraftM)
        val v = d?.speedMps ?: nav.groundSpeed; val stop = d?.stopDistM ?: ShadowPlanner.stopDistance(v)
        c.drawText("nearest: $ahead", 8f * dens, hh - 7f * dens, txt)
        val verdict = when { d == null -> "planner: -"; d.wouldBrake -> "WOULD BRAKE"; !d.backupSafe -> "no safe backup"; else -> d.behavior.name }
        c.drawText("v %.1f  stop %.1f m  $verdict".format(v, stop), mapW + 6f * dens, hh - 7f * dens, small)
        // MS-7 shadow scale display (PURE DISPLAY — the fuse decision feeds nothing else here): chosen source + metres at ref, or UNSCALED with every source's claim
        val fit = s.fit
        val dec = s.update?.scaleDecision
        val scaleTxt = if (dec?.uncorroborated == true) {
            // MS-7b: the ONLY claim was the model's own metric prior — say WHY there is no scale (sModel is logged, not adopted)
            "UNSCALED (model prior only" + (dec.sModel?.let { ": ${String.format(java.util.Locale.US, "%.1f", it)} m" } ?: "") + ")"
        } else if (fit != null) {
            if (dec != null && dec.sFused != null) "scale: ${dec.chosen} ${String.format(java.util.Locale.US, "%.1f", dec.sFused)} m" else "scale n=${fit.n}"
        } else {
            val parts = dec?.let { d -> listOfNotNull(
                d.sGround?.let { "gnd " + String.format(java.util.Locale.US, "%.1f", it) + " m" },
                d.sParallax?.let { "par " + String.format(java.util.Locale.US, "%.1f", it) + " m" },
                d.sModel?.let { "mod " + String.format(java.util.Locale.US, "%.1f", it) + " m" }) }
            if (parts.isNullOrEmpty()) "UNSCALED" else "UNSCALED (" + parts.joinToString(" \u2260 ") + ")"
        }
        c.drawText(scaleTxt, 8f * dens, 14f * dens, small)
    }
}
