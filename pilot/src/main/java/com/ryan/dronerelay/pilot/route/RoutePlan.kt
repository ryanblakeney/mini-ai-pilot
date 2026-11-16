package com.ryan.dronerelay.pilot.route

import com.ryan.dronerelay.pilot.core.Geo
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import kotlin.math.hypot

enum class WaypointType { NORMAL, HOVER, LANDING }

/**
 * One point on a ground plan. lat/lon degrees, heightM metres above the takeoff/engage point (same datum as tele.altM),
 * speedMps cruise cap for the leg ENDING here, hoverSec dwell after arrival. Pure Kotlin, JVM-tested.
 */
data class Waypoint(
    val lat: Double, val lon: Double,
    val heightM: Float = RouteLimits.HEIGHT_DEFAULT,
    val speedMps: Float = RouteLimits.SPEED_MAX,
    val hoverSec: Int = 0,
    val type: WaypointType = WaypointType.NORMAL,
)

/** The envelope every waypoint must live in — single source of truth for the editor, preflight and behaviour (NAV1 §3). */
object RouteLimits {
    const val HEIGHT_DEFAULT = 5f
    const val HEIGHT_MIN = 1f
    const val HEIGHT_MAX = 30f          // == SafetyConfig.maxAltM
    const val SPEED_MIN = 0.3f          // the +-1 m/s the pilot and SafetyLayer allow (lower bound keeps legs sane)
    const val SPEED_MAX = 1.0f
    const val HOVER_MAX = 120
    const val MAX_WAYPOINTS = 30
    const val REACH_M = 1.0f            // Ryan 2026-11-15: pass over the point (was 2.5). Real GPS is ~1-2 m off, hence NEAR_*:
    const val NEAR_M = 2.5f             // within this for NEAR_TIMEOUT_MS without making 1 m -> counted reached ("GPS limit")
    const val NEAR_TIMEOUT_MS = 8000L
    const val ALT_BAND_M = 1f
    const val MAX_DIST_DEFAULT_M = 100f // line-of-sight pref default
    const val MIN_SATS = 10             // sats are the only accuracy signal telemetry carries
    const val BATTERY_ACTIVATE_MIN = 40 // activation floor; the in-flight RTH at 25 % still wins

    /** Force a waypoint inside the envelope (the editor calls this after every edit). */
    fun clamp(wp: Waypoint) = wp.copy(
        heightM = wp.heightM.coerceIn(HEIGHT_MIN, HEIGHT_MAX),
        speedMps = wp.speedMps.coerceIn(SPEED_MIN, SPEED_MAX),
        hoverSec = wp.hoverSec.coerceIn(0, HOVER_MAX),
    )
}

/** A named route. lengthM/estTimeS are shown live in the editor; JSON round-trips losslessly (plans stay on the phone only). */
data class RoutePlan(val name: String, val waypoints: List<Waypoint>) {

    /** Sum of legs, flat-earth — the SAME metre convention as Geo.northEast / the geofence math. */
    fun lengthM(): Double {
        var d = 0.0
        for (i in 1 until waypoints.size) {
            val (n, e) = Geo.northEast(waypoints[i - 1].lat, waypoints[i - 1].lon, waypoints[i].lat, waypoints[i].lon)
            d += hypot(n.toDouble(), e.toDouble())
        }
        return d
    }

    /** Rough flight time: each leg flown at the DESTINATION waypoint's speed, plus every hover. */
    fun estTimeS(): Double {
        var t = 0.0
        for (i in 1 until waypoints.size) {
            val (n, e) = Geo.northEast(waypoints[i - 1].lat, waypoints[i - 1].lon, waypoints[i].lat, waypoints[i].lon)
            t += hypot(n.toDouble(), e.toDouble()) / waypoints[i].speedMps
        }
        return t + waypoints.sumOf { it.hoverSec }
    }

    fun toJson(): JSONObject = JSONObject()
        .put("name", name)
        .put("waypoints", JSONArray().apply {
            for (w in waypoints) put(JSONObject()
                .put("lat", w.lat).put("lon", w.lon)
                .put("heightM", w.heightM.toDouble()).put("speedMps", w.speedMps.toDouble())
                .put("hoverSec", w.hoverSec).put("type", w.type.name))
        })

    companion object {
        fun fromJson(j: JSONObject): RoutePlan {
            val arr = j.optJSONArray("waypoints") ?: JSONArray()
            val wps = ArrayList<Waypoint>(arr.length())
            for (i in 0 until arr.length()) {
                val w = arr.getJSONObject(i)
                wps += Waypoint(
                    w.getDouble("lat"), w.getDouble("lon"),
                    w.getDouble("heightM").toFloat(), w.getDouble("speedMps").toFloat(),
                    w.getInt("hoverSec"),
                    runCatching { WaypointType.valueOf(w.getString("type")) }.getOrDefault(WaypointType.NORMAL),
                )
            }
            return RoutePlan(j.getString("name"), wps)
        }
    }
}

/** Snapshots of the waypoint list for the editor's undo (max entries, oldest dropped). */
class UndoStack<T>(private val max: Int = 20) {
    private val items = ArrayDeque<T>()
    val size get() = items.size
    fun push(v: T) { items.addLast(v); if (items.size > max) items.removeFirst() }
    fun pop(): T? = if (items.isEmpty()) null else items.removeLast()
    fun clear() { items.clear() }
}

/** Named plans on the phone only (filesDir/plans). The app never uploads plans anywhere. */
class PlanStore(private val dir: File) {

    /** File-safe: [A-Za-z0-9 _-] only; the original name lives inside the JSON. Throws on empty / path-y names. */
    fun sanitize(name: String): String {
        require(name.isNotBlank() && !name.contains('/') && !name.contains('\\') && !name.contains("..")) { "bad plan name '$name'" }
        val s = name.trim().replace(Regex("[^A-Za-z0-9 _-]"), "_").replace(Regex("[ _]+"), "_").trim('_')
        require(s.isNotEmpty()) { "plan name '$name' has no safe characters" }
        return s
    }

    private fun file(name: String) = File(dir, sanitize(name) + ".json")

    fun save(plan: RoutePlan): File {
        val f = file(plan.name)
        dir.mkdirs()
        f.writeText(plan.toJson().toString(2))
        return f
    }

    fun load(name: String): RoutePlan {
        val f = file(name)
        require(f.exists()) { "no plan '$name'" }
        return RoutePlan.fromJson(JSONObject(f.readText()))
    }

    fun names(): List<String> = dir.listFiles()?.filter { it.isFile && it.name.endsWith(".json") }
        ?.map { it.name.removeSuffix(".json") }?.sorted() ?: emptyList()

    fun delete(name: String): Boolean = file(name).delete()
}
