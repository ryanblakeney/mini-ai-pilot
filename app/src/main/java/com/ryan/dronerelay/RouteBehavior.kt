package com.ryan.dronerelay

import kotlin.math.abs
import kotlin.math.hypot

/** One leg in home-relative metres: n/e target, up = metres above the engage point (telemetry altM, same datum — treat equal). */
data class FlightLeg(val n: Float, val e: Float, val up: Float, val speedMps: Float, val hoverSec: Long, val type: WaypointType)

/**
 * Fly a plan (NAV1 §4): plain proportional per leg, run inside the 20 Hz Pilot loop so SafetyLayer filters every command.
 * CRUISE -> DWELL (hover hoverSec) -> next leg -> ... FINISHED. finished + finishedLand -> the Pilot lands; finished
 * otherwise -> hover. pause/resume/skip are volatile flags read on the pilot thread; pause = propose ZERO, no timers move.
 * Yaw untouched (0 deg/s) — no fancy turning until it's needed. Honest: "reached" means within REACH_M (metres-accurate GPS at best).
 */
class RouteBehavior(private val legs: List<FlightLeg>, private val onLog: (String) -> Unit = {}) : Behavior {
    override val name = "route"

    enum class Phase { CRUISE, DWELL, FINISHED }

    @Volatile var phase = Phase.CRUISE; private set
    @Volatile var waypointIndex = 0; private set
    @Volatile var finishedLand = false; private set
    @Volatile var paused = false
    override val finished get() = phase == Phase.FINISHED

    private var prevMs = 0L
    private var dwellMs = 0L
    private val kP = 0.3f   // m/s per metre of horizontal error

    init { if (legs.isEmpty()) phase = Phase.FINISHED }

    companion object {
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
        if (distH <= RouteLimits.REACH_M && abs(dUp) <= RouteLimits.ALT_BAND_M) {
            onLog("wp $waypointIndex reached")
            if (leg.hoverSec <= 0L) advance() else { phase = Phase.DWELL; dwellMs = 0L }
            return VelCmd.ZERO
        }
        val speed = minOf(kP * distH, minOf(leg.speedMps, 1f))
        val vN = if (distH < 0.01f) 0f else speed * errN / distH
        val vE = if (distH < 0.01f) 0f else speed * errE / distH
        val vUp = (0.25f * dUp).coerceIn(-0.5f, 0.5f)
        val (fwd, right, down) = Geo.nedToBody(vN, vE, -vUp, o.headingDeg)   // VelCmd.down is +down
        return VelCmd(fwd, right, down, 0f)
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
