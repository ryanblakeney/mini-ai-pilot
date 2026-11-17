package com.ryan.dronerelay

import kotlin.math.abs
import kotlin.math.hypot

/** One leg in home-relative metres: n/e target, up = metres above the engage point (telemetry altM, same datum — treat equal). */
data class FlightLeg(val n: Float, val e: Float, val up: Float, val speedMps: Float, val hoverSec: Long, val type: WaypointType)

/**
 * Fly a plan (NAV1 §4): plain proportional per leg, run inside the 20 Hz Pilot loop so SafetyLayer filters every command.
 * CRUISE -> DWELL (hover hoverSec) -> next leg -> ... FINISHED. finished + finishedLand -> the Pilot lands; finished
 * otherwise -> hover. pause/resume/skip are volatile flags read on the pilot thread; pause = propose ZERO, no timers move.
 * Heading (Ryan 2026-11-15: "it never turned, it flew sideways"): the nose turns to face the next waypoint (yaw rate
 * P on the bearing error, SafetyLayer clamps to 30 deg/s) and the drone only moves while roughly facing it - more than
 * TURN_IN_PLACE_DEG off -> turn on the spot first; in between, speed scales with cos(error). The camera (and later the
 * avoidance) therefore always looks where the drone is going. Within FACE_MIN_DIST_M of the waypoint the heading is
 * held (no spinning on arrival). Honest: "reached" means within REACH_M (metres-accurate GPS at best).
 */
class RouteBehavior(private val legs: List<FlightLeg>, private val onLog: (String) -> Unit = {}) : Behavior {
    override val name = "route"

    enum class Phase { CRUISE, DWELL, FINISHED }

    @Volatile var phase = Phase.CRUISE; private set
    @Volatile var waypointIndex = 0; private set
    @Volatile var finishedLand = false; private set
    @Volatile var paused = false
    /** 0.13.18-field real autopilot speed profile; null = the legacy sim/bench behaviour, unchanged (<= 1 m/s, 1 m gate). */
    @Volatile var profile: FlightProfile? = null
    override val finished get() = phase == Phase.FINISHED

    private var prevMs = 0L
    private var dwellMs = 0L
    private var nearMs = 0L     // time spent inside NEAR_M of the current waypoint without reaching REACH_M
    private val kP = 0.3f   // m/s per metre of horizontal error
    private val kYaw = 1.5f // deg/s per degree of heading error (SafetyLayer caps at 30 deg/s)

    init { if (legs.isEmpty()) phase = Phase.FINISHED }

    companion object {
        const val TURN_IN_PLACE_DEG = 60f
        const val FACE_MIN_DIST_M = 2f
        /** Signed smallest angle a->b in degrees, -180..180 (0 = north, clockwise +). */
        fun angleDiff(target: Float, current: Float): Float { var d = (target - current) % 360f; if (d > 180f) d -= 360f; if (d < -180f) d += 360f; return d }

        /** Convert a plan to home-relative legs once at activation (same home point the geofence uses). */
        fun forPlan(plan: RoutePlan, homeLat: Double, homeLon: Double, onLog: (String) -> Unit = {}): RouteBehavior =
            RouteBehavior(plan.waypoints.map {
                val (n, e) = Geo.northEast(homeLat, homeLon, it.lat, it.lon)
                FlightLeg(n, e, it.heightM, it.speedMps, it.hoverSec.toLong(), it.type)
            }, onLog)
    }

    fun pause() { paused = true }
    fun resume() { paused = false }

    /** UI thread: jump to the next waypoint now (e.g. bored of a dwell). */
    fun skip() { if (phase != Phase.FINISHED) { onLog("wp $waypointIndex skipped"); advance() } }

    override fun step(o: Observation): VelCmd {
        val now = o.nowMs
        val dtMs = (now - prevMs).coerceIn(0L, 500L)
        prevMs = now
        if (phase == Phase.FINISHED || paused) return VelCmd.ZERO
        val leg = legs[waypointIndex]
        if (phase == Phase.DWELL) {
            dwellMs += dtMs
            if (dwellMs >= leg.hoverSec * 1000L) advance()
            return VelCmd.ZERO
        }
        val t = o.tele ?: return VelCmd.ZERO
        val errN = leg.n - o.northM
        val errE = leg.e - o.eastM
        val distH = hypot(errN, errE)
        val dUp = leg.up - t.altM.toFloat()
        val p = profile
        val cruise = if (p == null) minOf(leg.speedMps, 1f) else FlightProfile.cruise(p, leg.speedMps)
        val reach = if (p == null) RouteLimits.REACH_M else FlightProfile.reachM(cruise)
        val near = if (p == null) RouteLimits.NEAR_M else FlightProfile.nearM(cruise)
        if (distH <= near) nearMs += dtMs else nearMs = 0L
        val gpsLimit = nearMs >= RouteLimits.NEAR_TIMEOUT_MS
        if ((distH <= reach || gpsLimit) && abs(dUp) <= RouteLimits.ALT_BAND_M) {
            onLog("wp $waypointIndex reached" + if (distH > reach) " (GPS limit: %.1f m after %d s close by)".format(distH, nearMs / 1000) else " (%.1f m)".format(distH))
            nearMs = 0L
            if (leg.hoverSec <= 0L) advance() else { phase = Phase.DWELL; dwellMs = 0L }
            return VelCmd.ZERO
        }
        var speed = minOf(kP * distH, cruise)
        // profile: brake v^2/2a before the point (aims at half the arrival radius so it still arrives, never stalls outside)
        if (p != null) speed = minOf(speed, FlightProfile.brakeSpeed(distH, reach * 0.5f))
        val yawCap = p?.maxYaw ?: 30f
        var yawRate = 0f
        if (distH > FACE_MIN_DIST_M) {
            val bearing = Math.toDegrees(kotlin.math.atan2(errE.toDouble(), errN.toDouble())).toFloat()
            val err = angleDiff(bearing, o.headingDeg)
            yawRate = (kYaw * err).coerceIn(-yawCap, yawCap)
            speed *= if (abs(err) > TURN_IN_PLACE_DEG) 0f else kotlin.math.cos(Math.toRadians(err.toDouble())).toFloat()
        }
        val vCap = p?.maxV ?: 0.5f
        val vUp = (0.25f * dUp).coerceIn(-vCap, vCap)
        // far: nose-first only (pure pursuit - the yaw steers it onto the line, no crabbing); near: plain NE P (fine positioning)
        if (distH > FACE_MIN_DIST_M) return VelCmd(speed, 0f, -vUp, yawRate)
        val vN = if (distH < 0.01f) 0f else speed * errN / distH
        val vE = if (distH < 0.01f) 0f else speed * errE / distH
        val (fwd, right, down) = Geo.nedToBody(vN, vE, -vUp, o.headingDeg)   // VelCmd.down is +down
        return VelCmd(fwd, right, down, yawRate)
    }

    private fun advance() {
        dwellMs = 0L
        waypointIndex++
        if (waypointIndex >= legs.size) {
            phase = Phase.FINISHED
            finishedLand = legs.isNotEmpty() && legs.last().type == WaypointType.LANDING
            onLog(if (finishedLand) "route finished (landing)" else "route finished (hover)")
        } else phase = Phase.CRUISE
    }
}
