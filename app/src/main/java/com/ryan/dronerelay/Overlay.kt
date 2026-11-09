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

/** Draws tracked boxes over the video. Tapping a box selects it as the follow target. */
class Overlay(ctx: Context, private val onPick: (Float, Float) -> Unit) : View(ctx) {
    @Volatile var tracks: List<Track> = emptyList()
    @Volatile var targetId = -1
    @Volatile var grid: FloatArray? = null
    private val box = Paint().apply { style = Paint.Style.STROKE; strokeWidth = 4f }
    private val txt = Paint().apply { textSize = 30f; color = Color.WHITE; setShadowLayer(4f, 0f, 0f, Color.BLACK) }
    private val cell = Paint()

    override fun onDraw(c: Canvas) {
        val w = width.toFloat(); val h = height.toFloat()
        grid?.let { g -> for (r in 0 until 3) for (k in 0 until 5) {
            cell.color = Color.argb((g[r * 5 + k] * 90).toInt(), 255, 60, 0)
            c.drawRect(k * w / 5, r * h / 3, (k + 1) * w / 5, (r + 1) * h / 3, cell) } }
        for (t in tracks) {
            val b = t.box; val sel = t.id == targetId
            box.color = if (sel) Color.RED else when (t.cls) { 0 -> Color.GREEN; 1 -> Color.CYAN; else -> Color.YELLOW }
            box.strokeWidth = if (sel) 8f else 4f
            c.drawRect(b.x1 * w, b.y1 * h, b.x2 * w, b.y2 * h, box)
            c.drawText("${if (sel) "FOLLOW " else ""}${Classes.name(t.cls)} #${t.id} ${(b.score * 100).toInt()}%", b.x1 * w + 6, b.y1 * h + 32, txt)
        }
    }

    override fun onTouchEvent(e: MotionEvent): Boolean {
        if (e.action == MotionEvent.ACTION_UP) onPick(e.x / width, e.y / height)
        return true
    }
}
