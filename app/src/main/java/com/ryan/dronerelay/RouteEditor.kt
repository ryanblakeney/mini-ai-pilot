package com.ryan.dronerelay

import kotlin.math.roundToInt

/**
 * Pure plan-editor operations (NAV1 C). Every editor mutation goes through here so the clamps, the
 * type cycle and the live length/time label are JVM-testable without a map view. MapPage owns the
 * UndoStack and calls push(oldList) BEFORE each operation; these functions never mutate in place.
 */
object RouteEditor {
    const val NEW_WP_SPEED = 0.7f      // calm default for a freshly dropped waypoint (inside 0.3..1.0)

    /** "+ WP": append a waypoint at the map centre. 0.13.22-field (Ryan 11-17): a new point INHERITS the height and
     * speed of the previous waypoint — drop a whole route without re-editing every point. Empty route: calm defaults.
     * null = already at MAX_WAYPOINTS. */
    fun added(list: List<Waypoint>, lat: Double, lon: Double): List<Waypoint>? {
        if (list.size >= RouteLimits.MAX_WAYPOINTS) return null
        val last = list.lastOrNull()
        val w = if (last == null) Waypoint(lat, lon, RouteLimits.HEIGHT_DEFAULT, NEW_WP_SPEED)
                else Waypoint(lat, lon, last.heightM, last.speedMps)
        return list + RouteLimits.clamp(w)
    }

    /**
     * Insert a waypoint INSIDE the route, after waypoint [after] (i.e. on the segment after..after+1), taking the average
     * height and speed of its two neighbours so the legs on either side keep their character. null = at MAX_WAYPOINTS.
     */
    fun inserted(list: List<Waypoint>, after: Int, lat: Double, lon: Double): List<Waypoint>? {
        if (list.size >= RouteLimits.MAX_WAYPOINTS || after !in 0 until list.size - 1) return null
        val a = list[after]; val b = list[after + 1]
        val w = RouteLimits.clamp(Waypoint(lat, lon, (a.heightM + b.heightM) / 2f, (a.speedMps + b.speedMps) / 2f))
        return list.subList(0, after + 1) + w + list.subList(after + 1, list.size)
    }

    /** Per-waypoint edit (height/speed/hover +/-): always clamped through RouteLimits, the single source of truth. */
    fun edit(list: List<Waypoint>, index: Int, f: (Waypoint) -> Waypoint): List<Waypoint> {
        if (index !in list.indices) return list
        return list.mapIndexed { i, w -> if (i == index) RouteLimits.clamp(f(w)) else w }
    }

    fun heightStep(list: List<Waypoint>, index: Int, d: Int) = edit(list, index) { it.copy(heightM = it.heightM + d) }   // 1 m steps

    fun speedStep(list: List<Waypoint>, index: Int, d: Int) = edit(list, index) {                       // 0.1 m/s steps
        it.copy(speedMps = ((it.speedMps * 10).roundToInt() + d) / 10f)
    }

    fun hoverStep(list: List<Waypoint>, index: Int, d: Int) = edit(list, index) { it.copy(hoverSec = it.hoverSec + d) }  // 5 s steps

    /** type cycle button: NORMAL -> HOVER -> LANDING -> NORMAL. */
    fun cycledType(list: List<Waypoint>, index: Int): List<Waypoint> = edit(list, index) {
        it.copy(type = when (it.type) {
            WaypointType.NORMAL -> WaypointType.HOVER
            WaypointType.HOVER -> WaypointType.LANDING
            WaypointType.LANDING -> WaypointType.NORMAL
        })
    }

    fun removed(list: List<Waypoint>, index: Int): List<Waypoint> =
        if (index in list.indices) list.filterIndexed { i, _ -> i != index } else list

    /** Marker drag end: only the coordinates move, height/speed/hover/type untouched. */
    fun moved(list: List<Waypoint>, index: Int, lat: Double, lon: Double): List<Waypoint> =
        if (index in list.indices) list.mapIndexed { i, w -> if (i == index) w.copy(lat = lat, lon = lon) else w } else list

    /** The live label under the strip: "138 m ~ 5:20". */
    fun timeLabel(p: RoutePlan?): String {
        if (p == null || p.waypoints.isEmpty()) return "0 ft ~ 0:00"
        val ft = (p.lengthM() * Units.FT_PER_M).roundToInt()   // 0.15.7: US units on screen
        val s = p.estTimeS().roundToInt()
        return "$ft ft ~ ${s / 60}:${"%02d".format(s % 60)}"
    }
}
