package com.ryan.dronerelay

import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min

/** Closeness of obstacles ahead, 0 = clear .. 1 = very close. RELATIVE (monocular depth has no true scale). */
data class ObstacleInfo(val front: Float, val left: Float, val right: Float, val tMs: Long)

data class SafetyConfig(
    val maxHoriz: Float = 1.0f,        // m/s, matches the +-1 m/s the pilot trained with
    val maxUp: Float = 0.5f,
    val maxDown: Float = 0.5f,
    val maxYaw: Float = 30f,           // deg/s
    val accelHoriz: Float = 1.0f,      // m/s^2 slew limit so a jumpy policy cannot jerk the airframe
    val accelVert: Float = 0.7f,
    val accelYaw: Float = 60f,
    val cmdTimeoutMs: Long = 600,      // command older than this -> hover
    val telemTimeoutMs: Long = 1000,   // telemetry older than this -> hover + give control back
    val maxAltM: Float = 30f,          // above takeoff point
    val minAltM: Float = 1.2f,         // no descending below this under AI control (landing is a separate command)
    val maxRadiusM: Float = 40f,       // geofence around the home point
    val batteryRthPct: Int = 25,
    val obstacleStop: Float = 0.75f,
    val obstacleSlow: Float = 0.5f,
    val obstacleMaxAgeMs: Long = OBSTACLE_MAX_AGE_MS, // stale depth is ignored (and reported)
) {
    companion object { const val OBSTACLE_MAX_AGE_MS = 1500L }   // one number: the HUD freshness gate (MainActivity) must match the safety layer
}

enum class SafetyAction { NONE, HOVER, RTH }

class SafetyInput(
    val nowMs: Long, val cmdMs: Long, val telemMs: Long,
    val altM: Float, val northM: Float, val eastM: Float, val headingDeg: Float,
    val batteryPct: Int, val obstacle: ObstacleInfo?,
    val homeKnown: Boolean,
)

class SafetyResult(val cmd: VelCmd, val action: SafetyAction, val reasons: List<String>)

/**
 * The last line of defence: whatever the AI proposes passes through here before it reaches the aircraft.
 * It can only REDUCE or REFUSE motion, never add it (except asking for hover / return-to-home).
 * Pure Kotlin, no Android types, unit-tested on the JVM.
 */
class SafetyLayer(val cfg: SafetyConfig = SafetyConfig()) {
    private var prev = VelCmd.ZERO
    private var prevMs = 0L

    fun reset() { prev = VelCmd.ZERO; prevMs = 0L }

    /** Clamp stored forward slew state >= 0 (called on Mode.POLICY entry so legacy FOLLOW reverse cannot bleed into POLICY ticks). */
    fun clampPrevForwardNonNegative() { if (prev.fwd < 0f) prev = VelCmd(0f, prev.right, prev.down, prev.yawRate) }

    fun filter(proposed: VelCmd, s: SafetyInput): SafetyResult {
        val why = ArrayList<String>()
        var action = SafetyAction.NONE
        var c = proposed

        if (s.nowMs - s.telemMs > cfg.telemTimeoutMs) { why += "telemetry lost"; action = SafetyAction.HOVER; c = VelCmd.ZERO }
        if (s.nowMs - s.cmdMs > cfg.cmdTimeoutMs) { why += "command stale"; c = VelCmd.ZERO }
        if (s.batteryPct in 0..cfg.batteryRthPct) { why += "battery ${s.batteryPct}%"; action = SafetyAction.RTH; c = VelCmd.ZERO }

        // clip
        var fwd = c.fwd; var right = c.right; var down = c.down; var yaw = c.yawRate
        val hz = hypot(fwd, right)
        if (hz > cfg.maxHoriz) { val k = cfg.maxHoriz / hz; fwd *= k; right *= k; why += "speed clipped" }
        down = down.coerceIn(-cfg.maxUp, cfg.maxDown)
        yaw = yaw.coerceIn(-cfg.maxYaw, cfg.maxYaw)

        // altitude band
        if (s.altM >= cfg.maxAltM && down < 0f) { down = 0f; why += "ceiling" }
        if (s.altM <= cfg.minAltM && down > 0f) { down = 0f; why += "floor" }

        // geofence: outside the radius, remove any outward motion
        if (s.homeKnown) {
            val r = hypot(s.northM, s.eastM)
            if (r > cfg.maxRadiusM && r > 0.1f) {
                val (vn, ve) = Geo.bodyToNe(fwd, right, s.headingDeg)
                val outward = (vn * s.northM + ve * s.eastM) / r
                if (outward > 0f) {
                    val vn2 = vn - outward * s.northM / r; val ve2 = ve - outward * s.eastM / r
                    val (f2, r2, _) = Geo.nedToBody(vn2, ve2, 0f, s.headingDeg)
                    fwd = f2; right = r2; why += "geofence"
                }
            }
        }

        // obstacles (relative closeness). Only slows/stops motion toward the obstacle.
        val ob = s.obstacle
        if (ob != null && s.nowMs - ob.tMs <= cfg.obstacleMaxAgeMs) {
            if (ob.front >= cfg.obstacleStop) { if (fwd > 0f) { fwd = 0f; why += "obstacle ahead" } }
            else if (ob.front > cfg.obstacleSlow && fwd > 0f) { fwd *= (cfg.obstacleStop - ob.front) / (cfg.obstacleStop - cfg.obstacleSlow); why += "obstacle slowing" }
            if (ob.right >= cfg.obstacleStop && right > 0f) { right = 0f; why += "obstacle right" }
            if (ob.left >= cfg.obstacleStop && right < 0f) { right = 0f; why += "obstacle left" }
        }

        // slew limiter (relative to the last thing we actually sent)
        val dt = if (prevMs == 0L) 0.05f else ((s.nowMs - prevMs).coerceIn(1L, 500L)) / 1000f
        fun slew(target: Float, last: Float, rate: Float) = last + (target - last).coerceIn(-rate * dt, rate * dt)
        var out = VelCmd(slew(fwd, prev.fwd, cfg.accelHoriz), slew(right, prev.right, cfg.accelHoriz),
            slew(down, prev.down, cfg.accelVert), slew(yaw, prev.yawRate, cfg.accelYaw))
        // an emergency (stale/telemetry/battery) is a hard stop, not a ramp
        if (action != SafetyAction.NONE || "command stale" in why) out = VelCmd.ZERO
        prev = out; prevMs = s.nowMs
        return SafetyResult(out, action, why)
    }
}
