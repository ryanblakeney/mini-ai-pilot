package com.ryan.dronerelay.live

import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.map.SpeckleView
import com.ryan.dronerelay.pilot.plan.Behavior
import com.ryan.dronerelay.pilot.plan.PilotPlanner
import com.ryan.dronerelay.pilot.plan.PlanConfig
import com.ryan.dronerelay.pilot.plan.RoutePoint
import com.ryan.dronerelay.pilot.plan.RyanAstar
import com.ryan.dronerelay.pilot.plan.RyanSafeCheck
import com.ryan.dronerelay.pilot.ports.RobotState
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/** What the planner WOULD do this cycle. Pure data: there is no command channel anywhere in this file. */
data class ShadowDecision(
    val tMs: Long,
    val behavior: Behavior,
    val wouldCmd: VelCmd,                 // body-frame command the planner would send (NEVER sent)
    val chosen: List<RoutePoint>?,        // planned path (green on the World view)
    val backup: List<RoutePoint>?,        // safe-backup stop path (orange); null = no safe backup found
    val backupSafe: Boolean,
    val clearanceAheadM: Float,           // nearest occupied cell along the heading (40 m max), +Inf = none
    val speedMps: Float,                  // current ground speed
    val stopDistM: Float,                 // v * 0.4 + v^2 / (2 * 2)
    val wouldBrake: Boolean,              // clearance <= stop distance + margin
    val tag: String?,
) {
    fun toJson(): String = """{"k":"sp","t":$tMs,"beh":"${behavior.name}","fwd":${f(wouldCmd.fwd)},"right":${f(wouldCmd.right)},"down":${f(wouldCmd.down)},"yaw":${f(wouldCmd.yawRate)},""" +
        """"clear":${if (clearanceAheadM.isFinite()) f(clearanceAheadM) else "null"},"v":${f(speedMps)},"stop":${f(stopDistM)},"brake":$wouldBrake,"backup":$backupSafe,"tag":${if (tag == null) "null" else "\"${tag.replace("\"", "'")}\""}}"""
    private fun f(x: Float) = String.format(java.util.Locale.US, "%.2f", x)
}

/**
 * INT-1 shadow mode: runs PLAN-3Da (PilotPlanner + RYAN-A* + RYAN-SAFE backup check) on the live map every cycle and reports the decision.
 * It owns NO CommandSink / FlightLink: it cannot move the aircraft. The real autopilot is unchanged.
 */
class ShadowPlanner(private val grid: GridView, cfg: PlanConfig = defaultConfig()) {
    private var clock = 0L
    private val view = SpeckleView(grid, 1, (grid as? com.ryan.dronerelay.pilot.map.RollingGrid)?.let { g -> { k: Long -> g.speckleRadiusCells(k) } } ?: { 1 })
    private val planner = PilotPlanner(view, cfg, RyanAstar(), RyanSafeCheck()) { clock }

    companion object {
        const val LATENCY_S = 0.4f
        const val BRAKE_MPS2 = 2.0f
        const val LOOKAHEAD_M = 40f
        const val BRAKE_MARGIN_M = 1.0f
        /** The shadow planner may consider the real autopilot's speed range (Normal = 3 m/s), far above the sim default 1.5 m/s. */
        fun defaultConfig() = PlanConfig(speedCap = 3.0f, fwdSpeeds = listOf(0f, 0.8f, 1.5f, 2.2f, 3.0f))
        fun stopDistance(v: Float): Float = v * LATENCY_S + v * v / (2f * BRAKE_MPS2)
    }

    /**
     * Nearest occupied (speckle-filtered) cell inside the drone's corridor ahead, in metres; +Inf when none within [maxM]. The corridor widens with range
     * (0.4 m + 3 % of the range sideways, +-0.5 m vertically) because far returns are a sparse lattice: a thin centre line would slip between the dots.
     */
    fun clearanceAhead(s: RobotState, nowMs: Long, maxM: Float = LOOKAHEAD_M): Float {
        val rg = grid as? RollingGrid
        val keys = rg?.occupiedKeys(nowMs, 1) ?: return Float.POSITIVE_INFINITY
        val c = grid.cfg.cell; val h = Math.toRadians(s.yawDeg.toDouble()); val cs = cos(h); val sn = sin(h)
        var best = Float.POSITIVE_INFINITY
        for (k in keys) {
            val n = (VoxelKeys.idxN(k) + 0.5f) * c - s.north; val e = (VoxelKeys.idxE(k) + 0.5f) * c - s.east; val d = (VoxelKeys.idxD(k) + 0.5f) * c - s.down
            val ahead = (n * cs + e * sn).toFloat(); if (ahead < 0.2f || ahead > maxM || ahead >= best) continue
            val side = (-n * sn + e * cs).toFloat()
            if (kotlin.math.abs(side) <= 0.4f + 0.03f * ahead && kotlin.math.abs(d) <= 0.5f) best = ahead
        }
        return best
    }

    /** One shadow cycle. [goal] defaults to 25 m straight ahead at the current height (no route needed to see what it would do). */
    fun step(s: RobotState, nowMs: Long, goalN: Float? = null, goalE: Float? = null, goalD: Float? = null): ShadowDecision? {
        if (!s.valid) return null
        clock = nowMs
        val h = Math.toRadians(s.yawDeg.toDouble())
        val gN = goalN ?: (s.north + 25f * cos(h).toFloat()); val gE = goalE ?: (s.east + 25f * sin(h).toFloat()); val gD = goalD ?: s.down
        val out = planner.planDetailed(s, gN, gE, gD, nowMs)
        val v = hypot(s.velN, s.velE)
        val clear = clearanceAhead(s, nowMs)
        val stop = stopDistance(v)
        return ShadowDecision(nowMs, out.behavior, out.cmd, out.chosen, out.backup, out.backup != null, clear, v, stop, clear <= stop + BRAKE_MARGIN_M && v > 0.3f, out.tag)
    }
}
