package com.ryan.dronerelay

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.view.MotionEvent
import android.view.View
import android.widget.FrameLayout

/** Keeps the video area 16:9 whatever the screen width. */
class AspectFrame(ctx: Context) : FrameLayout(ctx) {
    override fun onMeasure(w: Int, h: Int) {
        val width = MeasureSpec.getSize(w)
        super.onMeasure(MeasureSpec.makeMeasureSpec(width, MeasureSpec.EXACTLY), MeasureSpec.makeMeasureSpec(width * 9 / 16, MeasureSpec.EXACTLY))
    }
}

/**
 * Boxes mode: every detection with class and confidence %. Track mode: the target being followed gets a thick red box with its estimated
 * range and the goal range; other tracked objects only get their id tag. Tapping a box (Track mode) selects it as the target.
 */
class Overlay(ctx: Context, private val onPick: (Float, Float) -> Unit) : View(ctx) {
    @Volatile var tracks: List<Track> = emptyList()
    @Volatile var dets: List<Det> = emptyList()
    @Volatile var targetId = -1
    @Volatile var showBoxes = true
    @Volatile var showTrack = true
    @Volatile var goalFt = 15f
    @Volatile var roster: List<ScanRoster.PersonEntry> = emptyList()   // tiny scan radar (7b): non-empty only in SCAN mode
    @Volatile var headingDeg = 0f
    @Volatile var fenceM = 40f
    @Volatile var hudOwnsTarget = false   // the TacticalHud draws the followed target (brackets + data block) instead
    private val box = Paint().apply { style = Paint.Style.STROKE; strokeWidth = 3f }
    private val txt = Paint().apply { textSize = 28f; color = Color.WHITE; setShadowLayer(4f, 0f, 0f, Color.BLACK) }
    private val big = Paint().apply { textSize = 34f; color = Color.WHITE; isFakeBoldText = true; setShadowLayer(5f, 0f, 0f, Color.BLACK) }
    private val ring = Paint().apply { style = Paint.Style.STROKE; strokeWidth = 2f; color = Color.argb(150, 255, 255, 255) }
    private val dot = Paint().apply { color = Color.GREEN }

    private fun col(c: Int) = when (c) { 0 -> Color.GREEN; 1 -> Color.CYAN; 2 -> Color.YELLOW; else -> Color.rgb(255, 160, 0) }

    override fun onDraw(c: Canvas) {
        val w = width.toFloat(); val h = height.toFloat()
        if (showBoxes) for (d in dets) {
            box.color = col(d.cls); box.strokeWidth = 3f
            c.drawRect(d.x1 * w, d.y1 * h, d.x2 * w, d.y2 * h, box)
            c.drawText("${Classes.name(d.cls)} ${(d.score * 100).toInt()}%", d.x1 * w + 4, (d.y1 * h - 8).coerceAtLeast(28f), txt)
        }
        if (showTrack) for (t in tracks) {
            val b = t.box
            if (t.id == targetId && hudOwnsTarget) continue
            if (t.id == targetId) {
                box.color = Color.RED; box.strokeWidth = 9f
                c.drawRect(b.x1 * w, b.y1 * h, b.x2 * w, b.y2 * h, box)
                val rng = if (t.rangeM.isNaN()) "range ?" else "~${(t.rangeM * Range.FT).toInt()} ft"
                c.drawText("FOLLOWING ${Classes.name(t.cls)} #${t.id}  $rng  (goal ${goalFt.toInt()} ft)", b.x1 * w, (b.y2 * h + 36).coerceAtMost(h - 6), big)
            } else {
                c.drawText("#${t.id}", b.x1 * w + 4, b.y2 * h - 6, txt)
            }
        }
        // tiny scan radar bottom-right: fence-radius circle, one green dot per roster person with a known range (bearing relative to heading)
        if (roster.isNotEmpty()) {
            val cx = w - 70f; val cy = h - 70f; val rad = 56f
            c.drawCircle(cx, cy, rad, ring); c.drawCircle(cx, cy, rad * 0.5f, ring)
            var n = 0
            for (e in roster) {
                if (e.rangeM.isNaN()) continue
                if (n >= 10) break
                n++
                val rel = Math.toRadians(norm360(e.bearingDeg - headingDeg).toDouble())
                val rr = (e.rangeM / fenceM).coerceAtMost(1f) * rad
                c.drawCircle(cx + kotlin.math.sin(rel).toFloat() * rr, cy - kotlin.math.cos(rel).toFloat() * rr, 6f, dot)
            }
        }
    }

    override fun onTouchEvent(e: MotionEvent): Boolean {
        if (e.action == MotionEvent.ACTION_UP) onPick(e.x / width, e.y / height)
        return true
    }
}
