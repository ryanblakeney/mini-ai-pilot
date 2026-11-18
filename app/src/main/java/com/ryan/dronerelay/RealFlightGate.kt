package com.ryan.dronerelay

import kotlin.math.hypot

/** Everything the gate needs to know, sampled at ONE instant. Built by DjiLink from the freshest telemetry. */
data class RealInputs(
    val nowMs: Long,
    val telemMs: Long,            // wall-clock ms of the last telemetry sample (0 = never)
    val linkUp: Boolean,          // aircraft link connected
    val sats: Int,
    val homeSet: Boolean,
    val batteryPct: Int,          // -1/unknown fails closed
    val altM: Double,             // metres above the take-off point (same datum as Telemetry.altM)
    val lat: Double, val lon: Double,
    val flying: Boolean,
    val simConfirmed: Boolean,    // FC simulator running (props-off bench) -> real flight must be off
    val controlOn: Boolean,       // virtual stick currently enabled
    val homeLat: Double = 0.0, val homeLon: Double = 0.0,   // DJI home point (the fence centre since 0.13.18-field)
)

/** One waypoint as the gate sees it (kept pure so the gate has no dependency on RoutePlan / org.json). */
data class WpCheck(val lat: Double, val lon: Double, val heightM: Float, val landing: Boolean)

class ArmResult(val ok: Boolean, val blockers: List<String>)

/**
 * REAL-FLIGHT gate (NS-N0 field build, 0.13.17-field). Fail-closed by design, the real-aircraft sibling of [SimGate].
 *
 *  - DISARMED on every app start; never persisted. Arming is a deliberate two-step UI (button + confirm dialog) and is
 *    refused unless EVERY arm condition holds.
 *  - While armed, [check] runs at the send rate (20 Hz from DjiLink) and on a 500 ms UI timer; the first violated
 *    condition DISARMS (sticky: a fresh two-step arm is needed) and returns the reason. Any exception disarms too.
 *  - Take-off is NOT part of this gate: take-off stays locked to the FC simulator. The pilot takes off by remote.
 *  - The gate only opens the virtual-stick path for the PILOT (route/hold). The PC link keeps requiring the FC simulator.
 *  - [cap] clips every real command to the active [FlightProfile] (Normal: 3 m/s, 1 m/s, 30 deg/s), whatever the route asks.
 * Pure Kotlin (Geo only), unit-tested on the JVM.
 */
class RealFlightGate {
    companion object {
        const val MIN_SATS_ARM = 10
        const val MIN_SATS_FLY = 8
        const val MIN_BATT_ARM = 40
        const val MIN_BATT_FLY = 25          // strictly below this -> disarm
        const val MIN_ARM_ALT_M = 1.5        // airborne at least this high to arm (0.13.19-field; was 2.0)
        const val ALT_MIN_M = 1.0            // in-flight floor: below this for FLOOR_SUSTAIN_MS -> release (0.13.19-field; was 2.0, instant)
        const val FLOOR_SUSTAIN_MS = 500L    // baro noise around the floor must not release control
        // 0.13.18-field (Ryan): NO horizontal fence, NO waypoint distance check, NO in-flight ceiling. DJI's own max distance /
        // max height settings on the aircraft are the backstop. Waypoint heights come from RouteLimits (clamped, never refused).
        const val REAL_WP_MIN_H = 1.5f       // real routes: only waypoints below this are lifted to it (Ryan flies at 2-3 m; floor release is < 1.0 m)
        const val LINK_LOSS_MS = 1000L       // telemetry older than this = link lost
        const val ARM_EXPIRY_MS = 60_000L    // armed but never took control for this long -> disarm

        /** Static view of the stick decision (tests target this entry point). Real arm OR sim, AND control on. */
        fun permitStick(simConfirmed: Boolean, realArmed: Boolean, controlOn: Boolean): Boolean = (simConfirmed || realArmed) && controlOn

        private fun finite(d: Double) = !d.isNaN() && !d.isInfinite()

        /** Plain-words problems with a real route (empty = flyable). Only an empty plan, a broken position or a LANDING point
         *  refuse it: distance and height never do (heights/speeds are clamped; DJI's max distance/height are the backstop). */
        fun routeProblems(wps: List<WpCheck>): List<String> {
            val why = ArrayList<String>()
            if (wps.isEmpty()) { why += "The route has no waypoints - add some on the map"; return why }
            wps.forEachIndexed { k, w ->
                if (!validPos(w.lat, w.lon)) why += "Waypoint ${k + 1} has no valid position"
                if (w.landing) why += "Waypoint ${k + 1} is a landing point - the app never lands the real aircraft; make it a normal point and land by remote"
            }
            return why
        }
        private fun validPos(lat: Double, lon: Double) = finite(lat) && finite(lon) && lat in -90.0..90.0 && lon in -180.0..180.0 && !(lat == 0.0 && lon == 0.0)
    }

    @Volatile var armed = false; private set
    /** Active autopilot speed profile: [cap] clips to its limits (0.13.18-field; default Normal = 3 m/s, 1 m/s, 30 deg/s). */
    @Volatile var profile: FlightProfile = FlightProfile.DEFAULT
    @Volatile var armedAtMs = 0L; private set
    @Volatile var engageLat = 0.0; private set
    @Volatile var engageLon = 0.0; private set
    /** Fence centre = the DJI home point captured at arm time (stays fixed while armed). */
    @Volatile var fenceLat = 0.0; private set
    @Volatile var fenceLon = 0.0; private set
    /** Why the gate last closed (shown on the HUD). Cleared by a successful arm. */
    @Volatile var lastDisarmReason = ""; private set
    private var everControlled = false
    private var belowFloorSinceMs = 0L

    /** Same decision as the companion, for the current armed state. */
    fun permitStick(simConfirmed: Boolean, controlOn: Boolean) = permitStick(simConfirmed, armed, controlOn)

    /** What currently prevents arming (empty = armable). Pure, no state change. */
    fun blockers(i: RealInputs): List<String> {
        val why = ArrayList<String>()
        try {
            if (i.simConfirmed) why += "The FC simulator is on - turn it off for a real flight"
            if (!i.linkUp) why += "The aircraft link is down - connect the aircraft"
            else if (i.telemMs <= 0L || i.nowMs - i.telemMs > LINK_LOSS_MS) why += "No fresh telemetry from the aircraft"
            if (i.sats < MIN_SATS_ARM) why += "GPS sees ${i.sats} satellites - need $MIN_SATS_ARM"
            if (!i.homeSet || !validPos(i.homeLat, i.homeLon)) why += "Home point not recorded yet - wait for the DJI home point"
            if (i.batteryPct < 0) why += "Battery level unknown"
            else if (i.batteryPct < MIN_BATT_ARM) why += "Battery ${i.batteryPct}% - need $MIN_BATT_ARM%"
            if (!i.flying) why += "Aircraft is not flying - take off by remote first"
            if (!finite(i.altM) || i.altM < MIN_ARM_ALT_M) why += "Aircraft is below ${Units.dist(MIN_ARM_ALT_M)} - climb a little higher by remote (about 10-15 ft)"
            if (!validPos(i.lat, i.lon)) why += "No valid GPS position"
        } catch (t: Throwable) { why += "internal error: ${t.javaClass.simpleName}" }
        return why
    }

    /** Arm if (and only if) nothing blocks it. Records the arm point and home point (informational: there is no fence since 0.13.18-field). */
    fun arm(i: RealInputs): ArmResult {
        val b = blockers(i)
        if (b.isNotEmpty()) return ArmResult(false, b)
        engageLat = i.lat; engageLon = i.lon; fenceLat = i.homeLat; fenceLon = i.homeLon; armedAtMs = i.nowMs; everControlled = i.controlOn
        lastDisarmReason = ""; belowFloorSinceMs = 0L; armed = true
        return ArmResult(true, emptyList())
    }

    /** Close the gate. Idempotent; the first reason sticks until the next arm. */
    fun disarm(reason: String) {
        if (!armed) return
        armed = false; lastDisarmReason = reason
    }

    /**
     * Evaluate every disarm condition. Returns the reason if the gate is (now) closed because of a violation, else null.
     * Disarmed gates return null: nothing to report. Fail closed: any exception disarms.
     */
    fun check(i: RealInputs): String? {
        if (!armed) return null
        val reason: String? = try {
            if (i.controlOn) everControlled = true
            val low = finite(i.altM) && i.altM < ALT_MIN_M
            if (!low) belowFloorSinceMs = 0L else if (belowFloorSinceMs == 0L) belowFloorSinceMs = i.nowMs
            when {
                i.simConfirmed -> "FC simulator started"
                !i.linkUp -> "link lost"
                i.telemMs <= 0L || i.nowMs - i.telemMs > LINK_LOSS_MS -> "link lost (telemetry ${if (i.telemMs <= 0L) "never" else "${(i.nowMs - i.telemMs) / 1000.0}s old"})"
                i.batteryPct < 0 -> "battery level unknown"
                i.batteryPct < MIN_BATT_FLY -> "battery ${i.batteryPct}% (below $MIN_BATT_FLY%)"
                i.sats < MIN_SATS_FLY -> "GPS ${i.sats} satellites (below $MIN_SATS_FLY)"
                !i.flying -> "aircraft not flying"
                !validPos(i.lat, i.lon) -> "GPS position lost"
                !finite(i.altM) -> "altitude unknown"
                low && i.nowMs - belowFloorSinceMs >= FLOOR_SUSTAIN_MS -> "altitude ${Units.dist(i.altM)} (below ${Units.dist(ALT_MIN_M)} for ${"%.1f".format((i.nowMs - belowFloorSinceMs) / 1000.0)} s)"
                !everControlled && i.nowMs - armedAtMs > ARM_EXPIRY_MS -> "armed ${ARM_EXPIRY_MS / 1000} s without taking control (expired)"
                else -> null
            }
        } catch (t: Throwable) { "internal error ${t.javaClass.simpleName}" }
        if (reason != null) disarm(reason)
        return reason
    }

    /** THE per-command decision for the real aircraft (DjiLink.sendVel calls exactly this): armed AND control on AND every check still passes. */
    fun allowsSend(controlOn: Boolean, i: RealInputs, onDisarm: (String) -> Unit = {}): Boolean {
        if (!permitStick(false, controlOn)) return false
        val why = check(i)
        if (why != null) { onDisarm(why); return false }
        return armed
    }

    /** Taking the virtual stick for the pilot (before control is on): armed AND every check passes. */
    fun allowsEnable(i: RealInputs, onDisarm: (String) -> Unit = {}): Boolean {
        if (!armed) return false
        val why = check(i)
        if (why != null) { onDisarm(why); return false }
        return armed
    }

    /** Clip a command to the real-flight caps. Never adds motion; NaN fails closed to zero. */
    fun cap(c: VelCmd): VelCmd {
        fun ok(x: Float) = !x.isNaN() && !x.isInfinite()
        if (!ok(c.fwd) || !ok(c.right) || !ok(c.down) || !ok(c.yawRate)) return VelCmd.ZERO
        var f = c.fwd; var r = c.right
        val h = hypot(f, r)
        val p = profile
        if (h > p.maxH) { val k = p.maxH / h; f *= k; r *= k }
        return VelCmd(f, r, c.down.coerceIn(-p.maxV, p.maxV), c.yawRate.coerceIn(-p.maxYaw, p.maxYaw))
    }

    /**
     * A route may only be flown for real if it has waypoints with valid positions
     * and none is a LANDING waypoint (the app never lands the real aircraft; Ryan lands it by remote). Empty = fine.
     */
    fun planProblems(wps: List<WpCheck>): List<String> {
        val why = ArrayList<String>()
        if (!armed) { why += "Real flight is not armed"; return why }
        return routeProblems(wps)
    }
}
