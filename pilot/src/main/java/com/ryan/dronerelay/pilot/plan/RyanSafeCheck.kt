package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.GridView

/**
 * RYAN owns this file — work it step by step with SAFE_GUIDE.md
 * (~/.hermes/plans/fpv-vision/ryan/SAFE_GUIDE.md). Each step's test is red until the step
 * lands; the red TODO wall is the scoreboard. Do not rename the methods — BackupChecker is
 * the locked seam (PlanTypes/BackupChecker.kt).
 */
class RyanSafeCheck : BackupChecker {
    override fun backupSafe(grid: GridView, commitN: Float, commitE: Float, commitD: Float,
                            velN: Float, velE: Float, velD: Float, nowMs: Long): Boolean =
        TODO("RYAN-SAFE step 1 — see SAFE_GUIDE.md")

    override fun maxSafeSpeed(grid: GridView, north: Float, east: Float, down: Float, headingDeg: Float, nowMs: Long): Float =
        TODO("RYAN-SAFE step 3 — see SAFE_GUIDE.md")
}
