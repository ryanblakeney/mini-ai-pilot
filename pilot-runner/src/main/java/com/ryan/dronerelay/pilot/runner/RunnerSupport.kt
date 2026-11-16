package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.core.Telemetry
import com.ryan.dronerelay.pilot.ports.PoseSource
import com.ryan.dronerelay.pilot.ports.RobotState
import com.ryan.dronerelay.pilot.route.FlightLeg
import com.ryan.dronerelay.pilot.route.WaypointType
import org.json.JSONObject

/** Pure, socket-free helpers of the headless runner — everything here is unit-tested. */

/**
 * Parse the bridge 'T' payload into a pilot [Telemetry] stamped with the LOCAL receive time
 * (same lesson as the phone: the bridge clock skews and trips "telemetry lost").
 * Field names verified against nav1_simlink.py telemetry_loop:
 * t, pitch, roll, yaw, lat, lon, alt, vn, ve, vd, batt, gimbal, flying, sats, homeSet, homeLat, homeLon.
 */
fun parseTelemetryJson(js: String, recvMs: Long): Telemetry {
    val j = JSONObject(js)
    return Telemetry(
        recvMs, "sim",
        j.optDouble("pitch"), j.optDouble("roll"), j.optDouble("yaw"),
        j.optDouble("lat"), j.optDouble("lon"), j.optDouble("alt"),
        j.optDouble("vn"), j.optDouble("ve"), j.optDouble("vd"),
        j.optInt("batt", 100), j.optDouble("gimbal"),
        j.optBoolean("flying", false), j.optInt("sats", 12),
        homeLat = j.optDouble("homeLat", 0.0), homeLon = j.optDouble("homeLon", 0.0),
        homeSet = j.optBoolean("homeSet", false),
    )
}

/** Telemetry -> NED RobotState relative to the home fix (down = -alt; the bridge vd is already +down). */
fun robotOf(t: Telemetry, homeLat: Double, homeLon: Double): RobotState {
    val (n, e) = Geo.northEast(homeLat, homeLon, t.lat, t.lon)
    return RobotState(
        t.tMs, n, e, (-t.altM).toFloat(),
        t.velN.toFloat(), t.velE.toFloat(), t.velD.toFloat(), t.yaw.toFloat(),
    )
}

/** PoseSource view over the latest telemetry (the runner's [com.ryan.dronerelay.pilot.ports] adapter). */
class TelemPoseSource(private val tele: () -> Telemetry?) : PoseSource {
    @Volatile var homeLat = Double.NaN
    @Volatile var homeLon = Double.NaN
    override fun latest(): RobotState? {
        val t = tele() ?: return null
        if (!homeLat.isFinite() || !homeLon.isFinite()) return null
        return robotOf(t, homeLat, homeLon)
    }
}

/**
 * `--route "n,e[,up[,speed[,TYPE]]];..."` — home-relative NED metres, up = metres above home
 * (the same datum as telemetry altM). Defaults: up 5 m, speed = --leg-speed, type NORMAL.
 */
fun parseRoute(spec: String, legSpeed: Float, upDefault: Float = 5f): List<FlightLeg> {
    val legs = spec.split(';').map { it.trim() }.filter { it.isNotEmpty() }.map { entry ->
        val f = entry.split(',').map { it.trim() }
        require(f.size in 2..5) { "route entry '$entry': n,e[,up[,speed[,TYPE]]]" }
        val n = f[0].toFloatOrNull() ?: throw IllegalArgumentException("route entry '$entry': n not a number")
        val e = f[1].toFloatOrNull() ?: throw IllegalArgumentException("route entry '$entry': e not a number")
        val up = if (f.size > 2) f[2].toFloatOrNull() ?: throw IllegalArgumentException("route entry '$entry': up not a number") else upDefault
        val sp = if (f.size > 3) f[3].toFloatOrNull() ?: throw IllegalArgumentException("route entry '$entry': speed not a number") else legSpeed
        val type = if (f.size > 4) runCatching { WaypointType.valueOf(f[4].uppercase()) }
            .getOrElse { throw IllegalArgumentException("route entry '$entry': unknown type '${f[4]}'") } else WaypointType.NORMAL
        FlightLeg(n, e, up, sp.coerceIn(0.3f, 1f), 0L, type)
    }
    require(legs.isNotEmpty()) { "--route is empty" }
    return legs
}

/** The frozen step-0 rehearsal route (home-relative metres; last leg is a LANDING point). */
fun defaultRoute(legSpeed: Float): List<FlightLeg> = listOf(
    FlightLeg(-11.7f, -3.0f, 5f, legSpeed, 0L, WaypointType.NORMAL),
    FlightLeg(8.9f, -19.4f, 5f, legSpeed, 0L, WaypointType.NORMAL),
    FlightLeg(21.4f, 4.9f, 5f, legSpeed, 0L, WaypointType.LANDING),
)

private val ARRIVAL_RE = Regex("wp (\\d+) reached \\((?:GPS limit: )?([0-9]+\\.[0-9]+) m")

/**
 * Pull (waypointIndex, reached-distance-m) out of a RouteBehavior onLog line — either format:
 * "wp 0 reached (0.8 m)" / "wp 1 reached (GPS limit: 1.9 m after 8 s close by)". Null for any other line.
 */
fun arrivalFromLog(line: String): Pair<Int, Double>? {
    val m = ARRIVAL_RE.find(line) ?: return null
    return m.groupValues[1].toInt() to m.groupValues[2].toDouble()
}
