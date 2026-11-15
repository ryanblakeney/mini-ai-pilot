package com.ryan.dronerelay

import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min

/**
 * Touch decisions for the route editor, in SCREEN PIXELS, pure Kotlin so they are JVM-tested (map page review 2026-11-13).
 * Research behind the numbers (Material: touch targets >= 48 dp even when the drawing is smaller; Litchi / ArcGIS: tap to
 * select, drag to move, midpoint handles to insert; touch research: the finger hides what it touches, so a dragged pin is
 * lifted above the fingertip):
 *  - a waypoint is DRAWN 32 dp across but GRABBED from 34 dp around its centre (68 dp target);
 *  - a midpoint handle sits on every segment that is long enough on screen and is grabbed from 28 dp;
 *  - waypoints win over handles, handles win over the route line, the line wins over empty map.
 */
object MapHit {
    const val WP_DRAW_DP = 32f
    const val WP_GRAB_DP = 34f
    const val HANDLE_GRAB_DP = 28f
    const val LINE_TAP_DP = 22f
    const val MIN_SEGMENT_FOR_HANDLE_DP = 76f     // shorter segments get no handle (they would sit on the waypoints)
    const val DRAG_LIFT_DP = 56f                  // how far above the fingertip a dragged pin rides
    const val EDGE_PAN_BAND_DP = 40f
    const val EDGE_PAN_TOP_DP = 90f

    data class P(val x: Float, val y: Float)
    data class SegHit(val segment: Int, val t: Float, val x: Float, val y: Float, val dist: Float)

    /** Index of the point nearest to (x, y) within [radius], or -1. */
    fun nearest(points: List<P>, x: Float, y: Float, radius: Float): Int {
        var best = -1; var bestD = Float.MAX_VALUE
        for ((i, p) in points.withIndex()) {
            val d = hypot(p.x - x, p.y - y)
            if (d <= radius && d < bestD) { best = i; bestD = d }
        }
        return best
    }

    /** Midpoint of every segment longer than [minLen] px: (segment index i = between waypoint i and i+1, position). */
    fun midpoints(points: List<P>, minLen: Float): List<Pair<Int, P>> {
        val out = ArrayList<Pair<Int, P>>()
        for (i in 0 until points.size - 1) {
            val a = points[i]; val b = points[i + 1]
            if (hypot(b.x - a.x, b.y - a.y) >= minLen) out += Pair(i, P((a.x + b.x) / 2f, (a.y + b.y) / 2f))
        }
        return out
    }

    /** Closest point to (x, y) on any segment, if within [tol]. */
    fun nearestOnSegments(points: List<P>, x: Float, y: Float, tol: Float): SegHit? {
        var best: SegHit? = null
        for (i in 0 until points.size - 1) {
            val a = points[i]; val b = points[i + 1]
            val dx = b.x - a.x; val dy = b.y - a.y
            val len2 = dx * dx + dy * dy
            val t = if (len2 <= 1e-6f) 0f else (((x - a.x) * dx + (y - a.y) * dy) / len2).coerceIn(0f, 1f)
            val px = a.x + t * dx; val py = a.y + t * dy
            val d = hypot(px - x, py - y)
            if (d <= tol && (best == null || d < best.dist)) best = SegHit(i, t, px, py, d)
        }
        return best
    }

    /**
     * Where a tap should insert a route waypoint: the nearest point on the polyline, but ONLY
     * if the tap is outside the existing waypoints' grab radius — a tap on a waypoint is a
     * grab/select already handled by onTouchEvent, never an insert (regression guard: taps on
     * a midpoint handle / on a waypoint were inserted twice).
     */
    fun lineInsertForTap(points: List<P>, x: Float, y: Float, lineTol: Float, grabRadius: Float): SegHit? {
        if (nearest(points, x, y, grabRadius) >= 0) return null
        return nearestOnSegments(points, x, y, lineTol)
    }

    /** The pin lifts smoothly with the drag (no hop): fully lifted after the finger has moved ~[maxLift]/1.6 px. */
    fun lift(movedPx: Float, maxLift: Float): Float = min(maxLift, max(0f, movedPx) * 1.6f)

    /** How hard to scroll the map when the finger is within [band] of an edge: 0..1 (1 = at/over the edge). */
    fun edgePan(pos: Float, size: Float, band: Float, topBand: Float = band): Float {
        if (pos < topBand) return ((topBand - pos) / topBand).coerceIn(0f, 1f) * -1f
        if (pos > size - band) return ((pos - (size - band)) / band).coerceIn(0f, 1f)
        return 0f
    }
}
