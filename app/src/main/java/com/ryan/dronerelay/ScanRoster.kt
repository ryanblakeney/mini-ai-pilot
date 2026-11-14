package com.ryan.dronerelay

import java.util.Locale
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.max
import kotlin.math.tan

/** Angle wrapped into [0, 360): 369 -> 9, -10 -> 350. */
internal fun norm360(deg: Float): Float {
    val d = deg % 360f
    return if (d < 0f) d + 360f else d
}

/** Smallest absolute difference between two bearings, degrees (0..180). */
internal fun bearingGap(a: Float, b: Float): Float {
    val d = norm360(a - b)
    return minOf(d, 360f - d)
}

/**
 * "Who is here" memory for [ScanBehavior] (7b look-around): distinct people seen during a yaw sweep, each with an absolute
 * bearing (camera centre-line mapped through the Mini's hFOV onto the compass), a rough range (EMA of [Track.rangeM]) and the
 * best appearance fingerprint seen. A fresh person track merges into an existing entry when it is NEARBY IN ANGLE and either
 * the fingerprints agree (sim >= [mergeSim], same bar as re-lock) or neither side has a fingerprint and the bearings AND rough
 * ranges are compatible. Pure Kotlin, JVM-tested; the sweep itself lives in [ScanBehavior], the wiring in [Pilot].
 */
class ScanRoster(
    private val hFOVdeg: Float = 71f,          // Mavic Mini camera is ~71 deg horizontal (documented constant)
    private val mergeSim: Float = ReID.matchMin,
    private val mergeBearingDeg: Float = 30f,  // window inside which an embedding match may merge entries
    private val mergeNoEmbBearingDeg: Float = 15f, // tighter window for the no-fingerprint fallback
    private val expiryMs: Long = 20000,
) {
    data class PersonEntry(
        val key: Int,
        var bearingDeg: Float,             // absolute, 0 = N, clockwise; EMA-smoothed
        var rangeM: Float,                 // EMA of track.rangeM while usable; NaN until a usable box is seen
        var bestSimEmb: FloatArray?,       // fingerprint from the LARGEST box seen for this person
        var lastMs: Long,
        var hits: Int,
        var boxH: Float,                   // largest box height (normalised) seen
    )

    private val entries = ArrayList<PersonEntry>()
    private var nextKey = 1

    /** Absolute compass bearing of a detection: heading + off-axis angle, x mapped through tan(hFOV/2) across the frame width. */
    fun bearingOf(d: Det, headingDeg: Float): Float =
        norm360(headingDeg + Math.toDegrees(atan(2.0 * (d.cx - 0.5) * tan(Math.toRadians(hFOVdeg / 2.0)))).toFloat())

    /** Fold this tick's fresh person tracks into the roster; returns per-entry snapshot copies sorted by most-recently-seen first (expired dropped). The snapshots are safe to hand to the UI thread: the pilot thread keeps mutating only its own internal entries. */
    fun update(personTracks: List<Track>, headingDeg: Float, nowMs: Long): List<PersonEntry> {
        for (t in personTracks) {
            val b = bearingOf(t.box, headingDeg)
            val e = t.embedding
            // candidate 1: close in bearing AND the fingerprints agree (or entry has no fingerprint yet to take this one)
            var hit: PersonEntry? = null; var bestSim = mergeSim - 1f
            for (c in entries) {
                if (bearingGap(b, c.bearingDeg) > mergeBearingDeg) continue
                val ce = c.bestSimEmb
                if (e != null && ce != null) {
                    val s = ReID.similarity(ce, e)
                    if (s >= (if (ReID.isDeep(e)) ReID.deepMatchMin else mergeSim) && s > bestSim) { bestSim = s; hit = c }
                } else if (bearingGap(b, c.bearingDeg) <= mergeNoEmbBearingDeg && rangesCompatible(c.rangeM, t.rangeM)) {
                    if (hit == null) hit = c   // a fingerprint is missing on one side: only a tight angle+range agreement may merge
                }
            }
            if (hit != null) {
                // EMA on the SHORTEST arc so 358° + 4° smooths through north, not through south
                val delta = norm360(b - hit.bearingDeg).let { if (it > 180f) it - 360f else it }
                hit.bearingDeg = norm360(hit.bearingDeg + 0.3f * delta)
                hit.rangeM = if (t.rangeM.isNaN()) hit.rangeM else if (hit.rangeM.isNaN()) t.rangeM else 0.7f * hit.rangeM + 0.3f * t.rangeM
                if (t.box.h > hit.boxH) { hit.boxH = t.box.h; if (e != null) hit.bestSimEmb = e }  // keep the fingerprint from the bigger box
                hit.hits++; hit.lastMs = nowMs
            } else {
                entries += PersonEntry(nextKey++, b, t.rangeM, e, nowMs, 1, t.box.h)
            }
        }
        entries.removeAll { nowMs - it.lastMs > expiryMs }
        return entries.sortedByDescending { it.lastMs }.map { it.copy() }
    }

    /** Rough-range agreement: both unknown, or within 40 % of each other (monocular range is +-20-30 % even when good). */
    private fun rangesCompatible(a: Float, b: Float): Boolean =
        (a.isNaN() && b.isNaN()) || (!a.isNaN() && !b.isNaN() && abs(a - b) <= 0.4f * max(a, b))

    fun reset() { entries.clear(); nextKey = 1 }

    companion object {
        /** Compact status line: 'here: 034° 8.2m  121° 15m  267° ?m' (top entries, '?' = range unknown). */
        fun summary(es: List<ScanRoster.PersonEntry>, top: Int = 3): String =
            es.take(top).joinToString("  ") { String.format(Locale.US, "%03.0f°", it.bearingDeg) + if (it.rangeM.isNaN()) " ?m" else String.format(Locale.US, " %.1fm", it.rangeM) }
    }
}
