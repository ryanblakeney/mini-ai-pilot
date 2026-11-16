package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.GridView

/**
 * Layer 3 seam (PLAN3DA_DECISIONS): the "can I still stop safely?" question that gates every
 * committed candidate. RYAN-SAFE implements this in RyanSafeCheck.kt.
 *
 * BRAKING-PATH CONTRACT (documented everywhere, same rule in SAFE_GUIDE and the tests):
 * the braking path is the STRAIGHT line along the commit heading from the commit point, of
 * length `d = v*L + v*v/(2a)` with L = 0.4 s total latency and a = 2.0 m/s^2 (PlanConfig),
 * and EVERY grid cell whose centre is within the 0.3 m drone-radius margin of that line
 * (sampled every <= 0.1 m) must be FREE — FREE only, UNKNOWN counts as unsafe.
 */
interface BackupChecker {
    /** braking path from (commitN/E/D) with world velocity to a full hover lies entirely in known-free cells */
    fun backupSafe(grid: GridView, commitN: Float, commitE: Float, commitD: Float,
                   velN: Float, velE: Float, velD: Float, nowMs: Long): Boolean

    /** max horiz speed allowed by the speed rule given seen-free distance ahead */
    fun maxSafeSpeed(grid: GridView, north: Float, east: Float, down: Float, headingDeg: Float, nowMs: Long): Float
}

/**
 * Placeholder checker: deliberately the dumb SAFE behaviour — never safe, zero speed allowed.
 * Everything downstream stays testable (worst case the pilot hovers) until RYAN-SAFE lands.
 */
class AlwaysBrakeBackup : BackupChecker {
    override fun backupSafe(grid: GridView, commitN: Float, commitE: Float, commitD: Float,
                            velN: Float, velE: Float, velD: Float, nowMs: Long): Boolean = false

    override fun maxSafeSpeed(grid: GridView, north: Float, east: Float, down: Float, headingDeg: Float, nowMs: Long): Float = 0f
}
