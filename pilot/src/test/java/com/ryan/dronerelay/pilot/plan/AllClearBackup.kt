package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.GridView

/**
 * Shared permissive test fake (PLAN3DA_DECISIONS test-ownership split): the backup layer says
 * yes to everything at 3 m/s so selection/behaviour tests exercise everything EXCEPT the gate.
 * The gate itself is tested with the real AlwaysBrakeBackup placeholder (fog test) and by Ryan's
 * RyanSafeCheck tests.
 */
class AllClearBackup : BackupChecker {
    override fun backupSafe(grid: GridView, commitN: Float, commitE: Float, commitD: Float,
                            velN: Float, velE: Float, velD: Float, nowMs: Long): Boolean = true

    override fun maxSafeSpeed(grid: GridView, north: Float, east: Float, down: Float, headingDeg: Float, nowMs: Long): Float = 3f
}
