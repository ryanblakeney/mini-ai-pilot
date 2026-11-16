package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.Telemetry
import com.ryan.dronerelay.pilot.core.Geo

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.DashPathEffect
import android.graphics.Paint
import android.graphics.Path
import android.graphics.RectF
import android.graphics.Typeface
import android.view.View
import java.util.Locale
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * Tactical HUD (Ryan 2026-11-13: "I want that HUD on the app itself"). Drawn live over the camera feed, our own design:
 *  - speed tape (left) and altitude tape with vertical speed (right), heading tape above the control dock with target and
 *    home carets;
 *  - the followed target in corner brackets with a data block (id, class, track state, range, closure, bearing,
 *    elevation), its recent trail and the predicted path +0.5..2 s;
 *  - an off-screen SEARCH arrow when the target has left the frame;
 *  - a north-up top view (home, fence, own track and heading, target estimate).
 * Display only: never clickable, so taps fall through to tap-to-pick and every control above it keeps working.
 * Numbers come from real telemetry and the real tracker; range is the app's existing size-based estimate (Range).
 */
class TacticalHud(ctx: Context) : View(ctx) {
    @Volatile var tele: Telemetry? = null
    @Volatile var tracks: List<Track> = emptyList()
    @Volatile var targetId = -1
    @Volatile var following = false        // engaged in FOLLOW mode (brackets turn green)
    @Volatile var fenceM = 40f
    @Volatile var enabled_ = true
    @Volatile var nowMs: Long = 0L         // 0 = use the wall clock (tests pin it)

    private val dens = ctx.resources.displayMetrics.density
    private fun dp(v: Float) = v * dens
    private val hFov = 71f                 // Mavic Mini, as ScanRoster
    private val vFov = 42f

    private val accent = Color.rgb(0, 224, 255)
    private val lockCol = Color.rgb(40, 230, 140)
    private val warnCol = Color.rgb(255, 176, 32)
    private val ink = Color.argb(235, 255, 255, 255)

    private val line = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = dp(1.4f); color = ink; strokeCap = Paint.Cap.ROUND }
    private val under = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = dp(3.2f); color = Color.argb(120, 0, 0, 0); strokeCap = Paint.Cap.ROUND }
    private val fill = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val glass = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL; color = Color.argb(120, 6, 8, 12) }
    private val num = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = ink; textSize = dp(11f); typeface = Typeface.create(Typeface.MONOSPACE, Typeface.BOLD) }
    private val numHalo = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.argb(170, 0, 0, 0); textSize = dp(11f); typeface = Typeface.create(Typeface.MONOSPACE, Typeface.BOLD); style = Paint.Style.STROKE; strokeWidth = dp(2.5f) }
    private val small = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.argb(200, 255, 255, 255); textSize = dp(8.5f); typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD); letterSpacing = 0.1f }
    private val dash = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = dp(1f); color = Color.argb(150, 0, 224, 255); pathEffect = DashPathEffect(floatArrayOf(dp(3f), dp(3f)), 0f) }
    private val path = Path()

    // per-target history (screen trail, closure estimate)
    private var histId = -1
    private val trail = ArrayDeque<Pair<Float, Float>>()
    private var lastRange = Float.NaN; private var lastRangeMs = 0L; private var closure = Float.NaN
    // own-ship track for the top view (metres north/east of home)
    private val own = ArrayDeque<Pair<Float, Float>>()

    init { isClickable = false; isFocusable = false; importantForAccessibility = IMPORTANT_FOR_ACCESSIBILITY_NO }

    override fun onTouchEvent(e: android.view.MotionEvent?) = false

    /** Feed telemetry (UI thread): keeps the top-view track. */
    fun onTelemetry(t: Telemetry) {
        tele = t
        if (t.homeSet) {
            val (n, e) = Geo.northEast(t.homeLat, t.homeLon, t.lat, t.lon)
            val last = own.lastOrNull()
            if (last == null || abs(last.first - n) + abs(last.second - e) > 0.5f) { own.addLast(n to e); while (own.size > 240) own.removeFirst() }
        }
    }

    private fun text(c: Canvas, s: String, x: Float, y: Float, p: Paint = num, align: Paint.Align = Paint.Align.LEFT) {
        p.textAlign = align; numHalo.textAlign = align; numHalo.textSize = p.textSize; numHalo.typeface = p.typeface
        c.drawText(s, x, y, numHalo); c.drawText(s, x, y, p)
    }
    private fun seg(c: Canvas, x1: Float, y1: Float, x2: Float, y2: Float, p: Paint = line) { c.drawLine(x1, y1, x2, y2, under); c.drawLine(x1, y1, x2, y2, p) }

    override fun onDraw(c: Canvas) {
        if (!enabled_) return
        val w = width.toFloat(); val h = height.toFloat()
        val now = if (nowMs > 0) nowMs else System.currentTimeMillis()
        val t = tele
        // Bands that keep clear of the HUD chrome: info strip + pill + alert on top, control dock + heading tape at the bottom.
        val bandTop = dp(108f)
        val dockTop = h - dp(10f + 68f)
        val tapeY = dockTop - dp(30f)          // heading tape centre line
        val bandBot = tapeY - dp(22f)
        val midY = (bandTop + bandBot) / 2

        boresight(c, w / 2, h / 2)
        if (t != null) {
            val hs = kotlin.math.hypot(t.velN, t.velE).toFloat()
            vTape(c, dp(18f), midY, min(dp(150f), bandBot - bandTop), hs, 1f, 2, "SPD", "m/s", left = true, vmin = 0f)
            vTape(c, w - dp(18f), midY, min(dp(150f), bandBot - bandTop), t.altM.toFloat(), 1f, 5, "ALT", "m", left = false)
            text(c, String.format(Locale.US, "V/S %+.1f", -t.velD), w - dp(18f), midY + min(dp(150f), bandBot - bandTop) / 2 + dp(14f), num, Paint.Align.RIGHT)
        }
        val tgt = tracks.firstOrNull { it.id == targetId }
        val heading = t?.yaw?.toFloat() ?: Float.NaN
        var tgtBearing = Float.NaN
        if (tgt != null) tgtBearing = drawTarget(c, tgt, w, h, now, heading, bandTop, bandBot)
        else { histId = -1; trail.clear() }
        headingTape(c, w / 2, tapeY, min(dp(320f), w * 0.42f), heading, tgtBearing, homeBearing(t))
        topView(c, w, bandBot, tgt, heading, t)
    }

    private fun boresight(c: Canvas, x: Float, y: Float) {
        val r = dp(9f); val g = dp(4f)
        seg(c, x - r - g, y, x - g, y); seg(c, x + g, y, x + r + g, y); seg(c, x, y + g, x, y + r)
        fill.color = ink; c.drawCircle(x, y, dp(1.3f), fill)
    }

    /** Vertical tape: ticks every [step], labels every [labelEvery] steps, current value in a box at the centre. */
    private fun vTape(c: Canvas, edgeX: Float, cy: Float, len: Float, value: Float, step: Float, labelEvery: Int, title: String, unit: String, left: Boolean, vmin: Float = -1e9f) {
        val ppu = dp(12f)                     // pixels per unit
        val dir = if (left) 1f else -1f
        val spine = edgeX + dir * dp(34f)
        seg(c, spine, cy - len / 2, spine, cy + len / 2)
        val first = Math.floor(((value - len / 2 / ppu) / step).toDouble()).toInt()
        val last = Math.ceil(((value + len / 2 / ppu) / step).toDouble()).toInt()
        for (k in first..last) {
            val v = k * step
            if (v < vmin) continue
            val y = cy - (v - value) * ppu
            if (y < cy - len / 2 || y > cy + len / 2) continue
            if (abs(y - cy) < dp(10f)) continue        // keep the value box clean
            val major = k % labelEvery == 0
            seg(c, spine, y, spine - dir * dp(if (major) 9f else 5f), y)
            if (major) text(c, String.format(Locale.US, "%d", v.toInt()), spine - dir * dp(12f), y + dp(4f), num, if (left) Paint.Align.RIGHT else Paint.Align.LEFT)
        }
        // value box
        val bw = dp(46f); val bh = dp(20f)
        val bx = if (left) spine - bw + dp(2f) else spine - dp(2f)
        val r = RectF(bx, cy - bh / 2, bx + bw, cy + bh / 2)
        c.drawRoundRect(r, dp(4f), dp(4f), glass); c.drawRoundRect(r, dp(4f), dp(4f), line)
        num.textSize = dp(12.5f)
        text(c, String.format(Locale.US, "%.1f", value), r.centerX(), cy + dp(4.5f), num, Paint.Align.CENTER)
        num.textSize = dp(11f)
        small.textAlign = if (left) Paint.Align.LEFT else Paint.Align.RIGHT
        c.drawText("$title  $unit", if (left) edgeX else edgeX, cy - len / 2 - dp(6f), small)
    }

    private fun homeBearing(t: Telemetry?): Float {
        if (t == null || !t.homeSet) return Float.NaN
        val (n, e) = Geo.northEast(t.homeLat, t.homeLon, t.lat, t.lon)
        if (abs(n) + abs(e) < 2f) return Float.NaN
        return norm360(Math.toDegrees(Math.atan2(-e.toDouble(), -n.toDouble())).toFloat())
    }

    private fun headingTape(c: Canvas, cx: Float, cy: Float, half: Float, heading: Float, tgtBrg: Float, homeBrg: Float) {
        val ppd = half / 45f                  // +-45 deg visible
        seg(c, cx - half, cy, cx + half, cy)
        if (!heading.isNaN()) {
            val start = Math.floor((heading - 45.0) / 5.0).toInt(); val end = Math.ceil((heading + 45.0) / 5.0).toInt()
            for (k in start..end) {
                val deg = k * 5f
                val x = cx + (deg - heading) * ppd
                if (x < cx - half || x > cx + half) continue
                val d = norm360(deg).toInt()
                val major = d % 30 == 0
                seg(c, x, cy, x, cy - dp(if (major) 8f else 4f))
                if (major && abs(x - cx) > dp(22f)) {
                    val lab = when (d) { 0 -> "N"; 90 -> "E"; 180 -> "S"; 270 -> "W"; else -> (d / 10).toString() }
                    text(c, lab, x, cy - dp(11f), num, Paint.Align.CENTER)
                }
            }
            fun caret(brg: Float, col: Int, label: String) {
                if (brg.isNaN()) return
                var off = brg - heading; while (off > 180) off -= 360; while (off < -180) off += 360
                val x = cx + off.coerceIn(-45f, 45f) * ppd
                path.reset(); path.moveTo(x, cy + dp(2f)); path.lineTo(x - dp(5f), cy + dp(10f)); path.lineTo(x + dp(5f), cy + dp(10f)); path.close()
                fill.color = col; c.drawPath(path, fill)
                small.textAlign = Paint.Align.CENTER; small.color = col; c.drawText(label, x, cy + dp(19f), small); small.color = Color.argb(200, 255, 255, 255)
            }
            caret(homeBrg, warnCol, "H")
            caret(tgtBrg, accent, "TGT")
            // current heading box
            val r = RectF(cx - dp(22f), cy - dp(30f), cx + dp(22f), cy - dp(12f))
            c.drawRoundRect(r, dp(4f), dp(4f), glass); c.drawRoundRect(r, dp(4f), dp(4f), line)
            text(c, String.format(Locale.US, "%03d", norm360(heading).toInt()), cx, r.bottom - dp(4.5f), num, Paint.Align.CENTER)
        } else text(c, "HDG ---", cx, cy - dp(12f), num, Paint.Align.CENTER)
    }

    /** Brackets + trail + prediction + data block. Returns the target's compass bearing (NaN if unknown). */
    private fun drawTarget(c: Canvas, tg: Track, w: Float, h: Float, now: Long, heading: Float, bandTop: Float, bandBot: Float): Float {
        if (histId != tg.id) { histId = tg.id; trail.clear(); lastRange = Float.NaN; closure = Float.NaN }
        val seen = tg.lostMs == 0L
        val b = if (seen) tg.box else tg.predicted(now)
        // boxes are normalised to the CAMERA PICTURE, which is a centred 16:9 rectangle inside this view (AspectFit)
        val vr = AspectFit.rect(w.toInt(), h.toInt(), AspectFit.ASPECT); val vx = vr[0].toFloat(); val vy = vr[1].toFloat(); val vw = vr[2].toFloat(); val vh = vr[3].toFloat()
        val x1 = vx + b.x1 * vw; val y1 = vy + b.y1 * vh; val x2 = vx + b.x2 * vw; val y2 = vy + b.y2 * vh
        val cx = (x1 + x2) / 2; val cy = (y1 + y2) / 2
        val state = when { !seen && tg.lostMs > 1500 -> "SEARCH"; !seen -> "COAST"; tg.hits < 6 -> "ACQUIRE"; else -> "LOCKED" }
        val col = when (state) { "LOCKED" -> if (following) lockCol else accent; "ACQUIRE" -> accent; else -> warnCol }
        // closure from the range estimate (EMA)
        if (!tg.rangeM.isNaN()) {
            if (!lastRange.isNaN() && now > lastRangeMs) {
                val v = -(tg.rangeM - lastRange) / ((now - lastRangeMs) / 1000f)
                if (now - lastRangeMs < 2000) closure = if (closure.isNaN()) v else 0.8f * closure + 0.2f * v
            }
            lastRange = tg.rangeM; lastRangeMs = now
        }
        if (seen) { val l = trail.lastOrNull(); if (l == null || abs(l.first - b.cx) + abs(l.second - b.cy) > 0.004f) { trail.addLast(b.cx to b.cy); while (trail.size > 24) trail.removeFirst() } }

        val bearing = if (heading.isNaN()) Float.NaN else norm360(heading + (b.cx - 0.5f) * hFov)
        val elev = (0.5f - b.cy) * vFov + (tele?.gimbalPitch?.toFloat() ?: 0f)

        if (state == "SEARCH" && (b.cx < 0.02f || b.cx > 0.98f || tg.exitSide != 0f)) {
            // off-screen cue at the edge it left from
            val side = if (tg.exitSide != 0f) tg.exitSide else if (b.cx < 0.5f) -1f else 1f
            val ax = if (side < 0) dp(112f) else w - dp(112f); val ay = bandTop + dp(18f)
            path.reset(); val s = side
            path.moveTo(ax + s * dp(14f), ay); path.lineTo(ax - s * dp(4f), ay - dp(12f)); path.lineTo(ax - s * dp(4f), ay + dp(12f)); path.close()
            fill.color = warnCol; c.drawPath(path, fill)
            small.textAlign = Paint.Align.CENTER; small.color = warnCol
            c.drawText(String.format(Locale.US, "SEARCH  %.0fs", tg.lostMs / 1000f), ax, ay + dp(26f), small); small.color = Color.argb(200, 255, 255, 255)
        }

        // trail
        if (trail.size > 1) {
            var i = 0
            for ((px, py) in trail) { i++; fill.color = Color.argb(40 + 160 * i / trail.size, 0, 224, 255); c.drawCircle(vx + px * vw, vy + py * vh, dp(1.6f), fill) }
        }
        // predicted path +0.5..2 s, only outside the box so it never covers the target
        if (seen) for ((k, s) in listOf(0.5f, 1f, 1.5f, 2f).withIndex()) {
            val px = vx + (b.cx + tg.vx * s) * vw; val py = vy + (b.cy + tg.vy * s) * vh
            if (px in x1..x2 && py in y1..y2) continue
            if (px < 0 || px > w || py < 0 || py > h) continue
            c.drawCircle(px, py, dp(3.2f - k * 0.5f), dash)
        }
        // corner brackets
        val L = max(dp(8f), min(x2 - x1, y2 - y1) * 0.28f)
        line.color = col; line.strokeWidth = dp(2.2f)
        for ((x, y, sx, sy) in listOf(Quad(x1, y1, 1f, 1f), Quad(x2, y1, -1f, 1f), Quad(x1, y2, 1f, -1f), Quad(x2, y2, -1f, -1f))) {
            seg(c, x, y, x + sx * L, y); seg(c, x, y, x, y + sy * L)
        }
        line.color = ink; line.strokeWidth = dp(1.4f)
        fill.color = col; c.drawCircle(cx, cy, dp(2f), fill)

        // data block on the side the target is NOT moving towards
        val rows = listOf(
            String.format(Locale.US, "#%d %s", tg.id, Classes.name(tg.cls).uppercase()),
            String.format(Locale.US, "RNG %s", if (tg.rangeM.isNaN()) "--" else "${(tg.rangeM * Range.FT).toInt()} ft"),
            String.format(Locale.US, "CLS %s", if (closure.isNaN()) "--" else String.format(Locale.US, "%+.1f m/s", closure)),
            String.format(Locale.US, "BRG %s  ELV %+.0f°", if (bearing.isNaN()) "---" else String.format(Locale.US, "%03.0f°", bearing), elev),
            String.format(Locale.US, "ID  %s", if (tg.idScore.isNaN()) "--" else "${(tg.idScore * 100).toInt().coerceIn(0, 100)}% match"),
        )
        val bw = dp(136f); val rowH = dp(13f); val bh = rowH * (rows.size + 1) + dp(8f)
        val toRight = tg.vx <= 0f
        var bx = if (toRight) x2 + dp(10f) else x1 - dp(10f) - bw
        if (bx + bw > w - dp(64f)) bx = x1 - dp(10f) - bw
        if (bx < dp(64f)) bx = x2 + dp(10f)
        bx = bx.coerceIn(dp(64f), w - dp(64f) - bw)
        val by = cy.coerceIn(bandTop + bh / 2, bandBot - bh / 2) - bh / 2
        val r = RectF(bx, by, bx + bw, by + bh)
        c.drawRoundRect(r, dp(6f), dp(6f), glass)
        fill.color = col; c.drawRect(bx, by + dp(4f), bx + dp(2.5f), by + bh - dp(4f), fill)
        small.textAlign = Paint.Align.LEFT; small.color = col
        c.drawText(state, bx + dp(9f), by + rowH, small); small.color = Color.argb(200, 255, 255, 255)
        num.textSize = dp(10.5f)
        rows.forEachIndexed { i, s -> text(c, s, bx + dp(9f), by + rowH * (i + 2), num) }
        num.textSize = dp(11f)
        return bearing
    }

    private data class Quad(val a: Float, val b: Float, val c: Float, val d: Float)

    /** North-up top view: home, fence, own track + heading, target estimate. */
    private fun topView(c: Canvas, w: Float, bandBot: Float, tg: Track?, heading: Float, t: Telemetry?) {
        if (t == null || !t.homeSet) return
        val size = dp(104f)
        val right = w - dp(90f); val bottom = bandBot
        val r = RectF(right - size, bottom - size, right, bottom)
        c.drawRoundRect(r, dp(8f), dp(8f), glass)
        val (n, e) = Geo.northEast(t.homeLat, t.homeLon, t.lat, t.lon)
        var tN = Float.NaN; var tE = Float.NaN
        if (tg != null && !tg.rangeM.isNaN() && !heading.isNaN()) {
            val brg = Math.toRadians((heading + (tg.box.cx - 0.5f) * hFov).toDouble())
            tN = n + tg.rangeM * cos(brg).toFloat(); tE = e + tg.rangeM * sin(brg).toFloat()
        }
        var extent = max(10f, max(abs(n), abs(e)) * 1.3f)
        if (!tN.isNaN()) extent = max(extent, max(abs(tN), abs(tE)) * 1.2f)
        val showFence = fenceM <= extent * 1.6f
        if (showFence) extent = max(extent, fenceM * 1.05f)
        val scale = (size / 2 - dp(8f)) / extent
        val ox = r.centerX(); val oy = r.centerY()
        fun px(ee: Float) = ox + ee * scale
        fun py(nn: Float) = oy - nn * scale
        c.save(); c.clipRect(r)
        if (showFence) c.drawCircle(ox, oy, fenceM * scale, dash)
        // own track
        var prev: Pair<Float, Float>? = null
        for (p in own) { prev?.let { q -> c.drawLine(px(q.second), py(q.first), px(p.second), py(p.first), dash) }; prev = p }
        // home
        small.textAlign = Paint.Align.CENTER; small.color = warnCol; c.drawText("H", ox, oy + dp(3.5f), small); small.color = Color.argb(200, 255, 255, 255)
        // target
        if (!tN.isNaN()) { fill.color = accent; c.drawCircle(px(tE), py(tN), dp(3.5f), fill); seg(c, px(e), py(n), px(tE), py(tN), dash) }
        // own ship
        if (!heading.isNaN()) {
            val a = Math.toRadians(heading.toDouble()); val sx = sin(a).toFloat(); val cy = -cos(a).toFloat()
            val x0 = px(e); val y0 = py(n); val s = dp(7f)
            path.reset(); path.moveTo(x0 + sx * s, y0 + cy * s); path.lineTo(x0 - sx * s * 0.6f - cy * s * 0.55f, y0 - cy * s * 0.6f + sx * s * 0.55f)
            path.lineTo(x0 - sx * s * 0.6f + cy * s * 0.55f, y0 - cy * s * 0.6f - sx * s * 0.55f); path.close()
            fill.color = ink; c.drawPath(path, fill)
        }
        c.restore()
        small.textAlign = Paint.Align.LEFT; c.drawText("TOP VIEW", r.left + dp(6f), r.bottom - dp(5f), small)
        small.textAlign = Paint.Align.RIGHT; c.drawText(String.format(Locale.US, "%.0f m", extent), r.right - dp(6f), r.bottom - dp(5f), small)
        small.textAlign = Paint.Align.CENTER; c.drawText("N", r.centerX(), r.top + dp(11f), small)
    }
}
