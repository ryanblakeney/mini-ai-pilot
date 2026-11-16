package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.Telemetry
import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.route.RouteLimits
import com.ryan.dronerelay.pilot.route.RoutePlan

import kotlin.math.hypot

/** One line on the pre-flight checklist. manual items start red and only Ryan's tick can green them (NAV1 §5). */
data class PreflightItem(val id: String, val label: String, val pass: Boolean, val manual: Boolean = false)

/** Pre-flight for a route: pure, ordered, everything auto-computed except the one airspace tick. */
object RoutePreflight {
    fun check(plan: RoutePlan, tele: Telemetry?, homeKnown: Boolean, fenceM: Float, maxDistM: Float,
              batteryMinPct: Int, nowMs: Long): List<PreflightItem> {
        val fresh = tele != null && nowMs - tele.tMs <= 2000
        val home = tele?.takeIf { it.homeSet }
        val limit = minOf(fenceM, maxDistM)
        // without home coords the fence cannot be computed — the home-set item is the blocker then, don't double-fail
        val fenceOk = home == null || plan.waypoints.all {
            val (n, e) = Geo.northEast(home.homeLat, home.homeLon, it.lat, it.lon)
            hypot(n, e) <= limit
        }
        return listOf(
            PreflightItem("waypoints-not-empty", "Plan has at least one waypoint", plan.waypoints.isNotEmpty()),
            PreflightItem("link-live", "Telemetry live (last 2 s)", fresh),
            PreflightItem("gps-lock", "GPS lock: ${tele?.sats ?: 0} sats (sats are the only accuracy signal we have)", tele != null && tele.sats >= RouteLimits.MIN_SATS),
            PreflightItem("home-set", "Home point set", homeKnown),
            PreflightItem("battery-ok", "Battery ${tele?.batteryPct ?: 0}% >= $batteryMinPct% to start (in-flight RTH at 25% still wins)", tele != null && tele.batteryPct >= batteryMinPct),
            PreflightItem("heights-ok", "All waypoints <= ${RouteLimits.HEIGHT_MAX.toInt()} m", plan.waypoints.all { it.heightM <= RouteLimits.HEIGHT_MAX }),
            PreflightItem("fence-ok", "All waypoints <= ${limit.toInt()} m of home (fence & line-of-sight)", fenceOk),
            PreflightItem("count-ok", "At most ${RouteLimits.MAX_WAYPOINTS} waypoints", plan.waypoints.size <= RouteLimits.MAX_WAYPOINTS),
            PreflightItem("airspace", "Airspace checked TODAY with B4UFLY / FAA UAS Find (Maxwell AFB Class D nearby)", false, manual = true),
        )
    }

    /** Fly button: true only when every item (including the manual tick, once flipped) passes. */
    fun allClear(items: List<PreflightItem>): Boolean = items.all { it.pass }
}
