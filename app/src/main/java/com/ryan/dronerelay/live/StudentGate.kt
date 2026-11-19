package com.ryan.dronerelay.live

import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.plan.BackupChecker
import com.ryan.dronerelay.pilot.plan.RyanSafeCheck
import com.ryan.dronerelay.pilot.ports.RobotState
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin

/**
 * Twin action (a0, a1 in -1..1) -> body-frame VelCmd, exactly the twin's action semantics
 * (planner2 / avoid_twin2_env): fwd m/s = 0.35 + 0.65*a0, right = 0, down = 0 (the student can
 * NEVER command lateral or vertical), yaw rate = a1 * YAW_RATE_MAX(0.5 rad/s) in deg/s rounded to 0.1.
 */
fun studentActionToCmd(a: FloatArray): VelCmd {
    val a0 = a.getOrElse(0) { 0f }.coerceIn(-1f, 1f)
    val a1 = a.getOrElse(1) { 0f }.coerceIn(-1f, 1f)
    val yawDps = Math.round(a1 * 0.5 * 180.0 / Math.PI * 10.0) / 10.0
    return VelCmd(0.35f + 0.65f * a0, 0f, 0f, yawDps.toFloat())
}

/** The gate's verdict: the student command if accepted, otherwise the planner's command as fallback. */
data class GateResult(val accepted: Boolean, val reason: String, val cmd: VelCmd)

/**
 * IMIT-2b supervisor gate (pure): decides whether the student's PROPOSED command would pass
 * safety. SHADOW ONLY — nothing here sends anything; the result only feeds the log.
 * Check order (first failing vetoes, fallback = plannerCmd):
 *   1) stopActive            -> "stop-active"          (a real STOP always wins)
 *   2) !plannerBackupSafe    -> "planner-no-safe-backup"
 *   3) RYAN-SAFE on the student's own braking line (SAFE-1 contract, UNKNOWN unsafe) -> "student-stop-line"
 *   4) corridor clearance along the heading within stopDistance(max(speedNow, studentSpeed)) + 1 m
 *      (same corridor rule as ShadowPlanner.clearanceAhead, max 40 m)                   -> "clearance"
 * Clamped bounds (fwd in [0,1], |yawRate| <= 30 deg/s) are asserted before any return.
 */
class StudentGate(private val safeCheck: BackupChecker = RyanSafeCheck()) {
    fun decide(student: VelCmd, s: RobotState, grid: GridView, nowMs: Long, plannerBackupSafe: Boolean,
               stopActive: Boolean, plannerCmd: VelCmd): GateResult {
        val cmd = VelCmd(student.fwd.coerceIn(0f, 1f), 0f, 0f, student.yawRate.coerceIn(-30f, 30f))
        if (stopActive) return GateResult(false, "stop-active", plannerCmd)
        if (!plannerBackupSafe) return GateResult(false, "planner-no-safe-backup", plannerCmd)
        val yawRad = Math.toRadians(s.yawDeg.toDouble())
        val velN = (cmd.fwd * cos(yawRad)).toFloat()
        val velE = (cmd.fwd * sin(yawRad)).toFloat()
        if (!safeCheck.backupSafe(grid, s.north, s.east, s.down, velN, velE, 0f, nowMs))
            return GateResult(false, "student-stop-line", plannerCmd)
        val speed = max(hypot(s.velN, s.velE), hypot(cmd.fwd, 0f))
        val stop = ShadowPlanner.stopDistance(speed)
        val clear = ShadowPlanner(grid).clearanceAhead(s, nowMs)
        if (clear.isFinite() && clear <= stop + ShadowPlanner.BRAKE_MARGIN_M) return GateResult(false, "clearance", plannerCmd)
        return GateResult(true, "ok", cmd)
    }
}
