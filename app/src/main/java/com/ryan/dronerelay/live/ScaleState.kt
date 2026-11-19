package com.ryan.dronerelay.live

import kotlin.math.abs

/**
 * PIVOT audit fix 3 (2026-11-19): how much the live metric scale can be trusted, by the age of the newest scale MEASUREMENT
 * (ground or parallax pairs), not the age of the smoothed fit (the fit is recomputed every frame from a 6 s pair window, so it
 * always looks new). Before this, a lost ultrasonic kept mapping on old pairs for up to ~16 s with nothing flagged, then went blind.
 *  FRESH  newest pairs <= [FRESH_MS] old: map as measured.
 *  HELD   <= [HELD_MS]: keep mapping with the last fit, but every distance is reported [HELD_BIAS] closer (a stale scale must never
 *         make obstacles look farther: reading too FAR is the crash direction).
 *  STALE  older, or no fit at all: stop mapping; the shadow planner's decision becomes "hover" (shadow mode: nothing is sent).
 */
enum class ScaleState { FRESH, HELD, STALE;
    companion object {
        const val FRESH_MS = 1_000L
        const val HELD_MS = 5_000L
        const val HELD_BIAS = 0.85f
        fun of(hasFit: Boolean, lastMeasureMs: Long?, nowMs: Long): ScaleState {
            if (!hasFit || lastMeasureMs == null) return STALE
            val age = nowMs - lastMeasureMs
            return when { age <= FRESH_MS -> FRESH; age <= HELD_MS -> HELD; else -> STALE }
        }
    }
}

/**
 * PIVOT audit fix 3b: ultrasonic plausibility. Height above ground can only change as fast as the aircraft climbs/sinks unless the
 * ground itself changed (a bush, tall grass, a step). A reading that disagrees with the last accepted one plus the integrated vertical
 * speed by more than [tolerance] is rejected; if the new level holds consistently for [confirmMs] it is accepted as the new ground
 * (flew onto a deck / over a hedge for a while). After a gap longer than [resetMs] the next reading is taken fresh.
 */
class UltrasonicGate(private val confirmMs: Long = 1_000L, private val resetMs: Long = 2_000L) {
    private var lastM = Float.NaN; private var lastT = 0L
    private var candM = Float.NaN; private var candT = 0L; private var candLastT = 0L
    var rejected = 0; private set

    // sensor noise + integration error of velDown; tight enough that a ~1 m bush top at 3.5 m height is rejected (test caught 0.30+0.15h+0.5dt passing it)
    private fun tolerance(h: Float, dtS: Float) = 0.25f + 0.05f * h + 0.3f * dtS

    /** [velDown] m/s, NED (+ = descending). Returns true when [us] may be used as height above ground at [tMs]. */
    fun accept(tMs: Long, us: Float, velDown: Float): Boolean {
        if (!us.isFinite()) return false
        if (lastM.isNaN() || tMs - lastT > resetMs) { take(tMs, us); return true }
        val dt = (tMs - lastT).coerceAtLeast(0) / 1000f
        val predicted = lastM - (if (velDown.isFinite()) velDown else 0f) * dt
        if (abs(us - predicted) <= tolerance(lastM, dt)) { take(tMs, us); return true }
        // implausible jump: start or continue a candidate level
        if (candM.isNaN() || abs(us - (candM - (if (velDown.isFinite()) velDown else 0f) * (tMs - candLastT) / 1000f)) > tolerance(candM, (tMs - candLastT) / 1000f)) {
            candM = us; candT = tMs; candLastT = tMs
        } else { candM = us; candLastT = tMs }
        if (tMs - candT >= confirmMs) { take(tMs, us); return true }   // the new level held: it is the ground now
        rejected++
        return false
    }

    private fun take(tMs: Long, us: Float) { lastM = us; lastT = tMs; candM = Float.NaN }
}
