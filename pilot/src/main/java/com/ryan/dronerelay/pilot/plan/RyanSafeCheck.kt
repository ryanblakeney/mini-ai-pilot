package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * RYAN-SAFE — the stop-safety checker (SAFE_GUIDE.md steps 1-4).
 *
 * Contract (identical in BackupChecker.kt, SAFE_GUIDE.md and PlanTestSupport.kt): the braking
 * path is the STRAIGHT line along the commit heading of length d = v*L + v²/(2a) (L = 0.4 s,
 * a = 2.0 m/s², read from PlanConfig), sampled every <= 0.1 m; every cell whose CENTRE lies
 * within brakingCheckRadius (0.3 m) of a sample must query FREE — UNKNOWN counts as unsafe.
 *
 * The sampling and the centre-scan below mirror brakingLineSamples()/brakingContractViolation()
 * in PlanTestSupport.kt exactly (same double arithmetic, same 5x5 centre scan, same 0.3 + 1e-4
 * gate), so the step-4 property test agrees with this checker by construction.
 */
class RyanSafeCheck : BackupChecker {
    private val cfg = PlanConfig()

    override fun backupSafe(grid: GridView, commitN: Float, commitE: Float, commitD: Float,
                            velN: Float, velE: Float, velD: Float, nowMs: Long): Boolean {
        val v = hypot(velN.toDouble(), velE.toDouble())
        val d = v * cfg.latencyS.toDouble() + v * v / (2.0 * cfg.brakeAccel.toDouble())
        if (d <= 1e-6) {
            // stop line is degenerate: the start cell neighbourhood alone must be free
            return sampleClean(grid, commitN, commitE, commitD, nowMs)
        }
        val ux = velN / v
        val ue = velE / v
        val steps = ceil(d / 0.1).toInt()
        for (s in 0..steps) {
            val t = minOf(d, s * 0.1)
            val sn = commitN + (t * ux).toFloat()
            val se = commitE + (t * ue).toFloat()
            if (!sampleClean(grid, sn, se, commitD, nowMs)) return false
        }
        return true
    }

    /**
     * True iff every cell whose centre is within brakingCheckRadius + 1e-4 of (sn, se) queries
     * FREE at the commit down. The 5x5 centre scan around the containing cell covers the full
     * 0.3 m disc at 0.25 m cells, and uses the same float arithmetic as the test helper.
     */
    private fun sampleClean(grid: GridView, sn: Float, se: Float, down: Float, nowMs: Long): Boolean {
        val cell = cfg.cell
        val ci = floor(sn / cell).toInt()
        val cj = floor(se / cell).toInt()
        for (di in -2..2) for (dj in -2..2) {
            val cn = (ci + di) * cell + cell / 2f
            val ce = (cj + dj) * cell + cell / 2f
            if (hypot((cn - sn).toDouble(), (ce - se).toDouble()) <= cfg.brakingCheckRadius + 1e-4 &&
                grid.query(cn, ce, down, nowMs) != CellState.FREE) {
                return false
            }
        }
        return true
    }

    override fun maxSafeSpeed(grid: GridView, north: Float, east: Float, down: Float,
                              headingDeg: Float, nowMs: Long): Float {
        // headingDeg is clockwise from north: direction = (cos, sin) in (north, east).
        val rad = Math.toRadians(headingDeg.toDouble())
        val ux = cos(rad)
        val ue = sin(rad)
        val step = cfg.cell / 4.0
        var free = 20.0
        var t = 0.0
        while (t <= 20.0) {
            if (grid.query(north + (t * ux).toFloat(), east + (t * ue).toFloat(), down, nowMs)
                != CellState.FREE) {
                free = t
                break
            }
            t += step
        }
        val headroom = free - cfg.speedRuleMargin
        if (headroom <= 0.0) return 0f
        // speed rule inverse (SAFE_GUIDE step 3): v = (−1.6 + √(2.56 + 16·(free − margin))) / 4
        val v = (-1.6 + sqrt(2.56 + 16.0 * headroom)) / 4.0
        return if (v < 0.0) 0f else v.toFloat()
    }
}
