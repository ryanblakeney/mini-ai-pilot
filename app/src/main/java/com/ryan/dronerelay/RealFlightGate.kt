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
 *  - [cap] clips every real command to 1.0 m/s horizontal, 0.5 m/s vertical, 20 deg/s yaw, whatever the route asks.
 * Pure Kotlin (Geo only), unit-tested on the JVM.
 */
class RealFlightGate {
    companion object {
        const val MIN_SATS_ARM = 10
        const val MIN_SATS_FLY = 8
        const val MIN_BATT_ARM = 40
        const val MIN_BATT_FLY = 25          // strictly below this -> disarm
        const val MIN_ARM_ALT_M = 2.0        // airborne at least this high to arm
        const val ALT_MIN_M = 2.0            // disarm below
        const val ALT_MAX_M = 10.0           // disarm above
        const val RADIUS_M = 25.0            // disarm outside this radius of the arm point
        const val PLAN_RADIUS_M = 22.0       // plans must stay 3 m inside the radius
        const val PLAN_H_MIN = 3f
        const val PLAN_H_MAX = 9f
        const val LINK_LOSS_MS = 1000L       // telemetry older than this = link lost
        const val ARM_EXPIRY_MS = 60_000L    // armed but never took control for this long -> disarm
        const val MAX_HORIZ = 1.0f
        const val MAX_VERT = 0.5f
        const val MAX_YAW = 20f

        /** Static view of the stick decision (tests target this entry point). Real arm OR sim, AND control on. */
        fun permitStick(simConfirmed: Boolean, realArmed: Boolean, controlOn: Boolean): Boolean = (simConfirmed || realArmed) && controlOn

        private fun finite(d: Double) = !d.isNaN() && !d.isInfinite()
        private fun validPos(lat: Double, lon: Double) = finite(lat) && finite(lon) && lat in -90.0..90.0 && lon in -180.0..180.0 && !(lat == 0.0 && lon == 0.0)
    }

    @Volatile var armed = false; private set
    @Volatile var armedAtMs = 0L; private set
    @Volatile var engageLat = 0.0; private set
    @Volatile var engageLon = 0.0; private set
    /** Why the gate last closed (shown on the HUD). Cleared by a successful arm. */
    @Volatile var lastDisarmReason = ""; private set
    private var everControlled = false

    /** Same decision as the companion, for the current armed state. */
    fun permitStick(simConfirmed: Boolean, controlOn: Boolean) = permitStick(simConfirmed, armed, controlOn)

    /** What currently prevents arming (empty = armable). Pure, no state change. */
    fun blockers(i: RealInputs): List<String> {
        val why = ArrayList<String>()
        try {
            if (i.simConfirmed) why += "FC simulator is ON (turn it off: real flight is for the real aircraft only)"
            if (!i.linkUp) why += "aircraft link is down"
            else if (i.telemMs <= 0L || i.nowMs - i.telemMs > LINK_LOSS_MS) why += "no fresh telemetry"
            if (i.sats < MIN_SATS_ARM) why += "GPS ${i.sats} satellites (need $MIN_SATS_ARM)"
            if (!i.homeSet) why += "home point not recorded"
            if (i.batteryPct < 0) why += "battery level unknown"
            else if (i.batteryPct < MIN_BATT_ARM) why += "battery ${i.batteryPct}% (need $MIN_BATT_ARM%)"
            if (!i.flying) why += "aircraft not flying (take off by remote first)"
            if (!finite(i.altM) || i.altM < MIN_ARM_ALT_M) why += "altitude below ${MIN_ARM_ALT_M.toInt()} m (climb to about 5 m by remote)"
            else if (i.altM > ALT_MAX_M) why += "altitude above ${ALT_MAX_M.toInt()} m"
            if (!validPos(i.lat, i.lon)) why += "no valid GPS position"
        } catch (t: Throwable) { why += "internal error: ${t.javaClass.simpleName}" }
        return why
    }

    /** Arm if (and only if) nothing blocks it. The arm point becomes the centre of the 25 m radius. */
    fun arm(i: RealInputs): ArmResult {
        val b = blockers(i)
        if (b.isNotEmpty()) return ArmResult(false, b)
        engageLat = i.lat; engageLon = i.lon; armedAtMs = i.nowMs; everControlled = i.controlOn
        lastDisarmReason = ""; armed = true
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
                i.altM < ALT_MIN_M -> "altitude %.1f m (below %d m)".format(i.altM, ALT_MIN_M.toInt())
                i.altM > ALT_MAX_M -> "altitude %.1f m (above %d m)".format(i.altM, ALT_MAX_M.toInt())
                else -> {
                    val (n, e) = Geo.northEast(engageLat, engageLon, i.lat, i.lon)
                    val r = hypot(n.toDouble(), e.toDouble())
                    when {
                        !finite(r) -> "distance unknown"
                        r > RADIUS_M -> "left the %d m radius (%.0f m out)".format(RADIUS_M.toInt(), r)
                        !everControlled && i.nowMs - armedAtMs > ARM_EXPIRY_MS -> "armed ${ARM_EXPIRY_MS / 1000} s without taking control (expired)"
                        else -> null
                    }
                }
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
        if (h > MAX_HORIZ) { val k = MAX_HORIZ / h; f *= k; r *= k }
        return VelCmd(f, r, c.down.coerceIn(-MAX_VERT, MAX_VERT), c.yawRate.coerceIn(-MAX_YAW, MAX_YAW))
    }

    /**
     * A route may only be flown for real if every waypoint is inside the plan radius around the arm point, 3-9 m up,
     * and none is a LANDING waypoint (the app never lands the real aircraft; Ryan lands it by remote). Empty = fine.
     */
    fun planProblems(wps: List<WpCheck>): List<String> {
        val why = ArrayList<String>()
        if (!armed) { why += "real flight is not armed"; return why }
        wps.forEachIndexed { k, w ->
            val (n, e) = Geo.northEast(engageLat, engageLon, w.lat, w.lon)
            val r = hypot(n.toDouble(), e.toDouble())
            if (!finite(r) || r > PLAN_RADIUS_M) why += "waypoint ${k + 1} is %.0f m from here (max %d m)".format(r, PLAN_RADIUS_M.toInt())
            if (w.heightM < PLAN_H_MIN || w.heightM > PLAN_H_MAX) why += "waypoint ${k + 1} height %.0f m (allowed %d-%d m)".format(w.heightM, PLAN_H_MIN.toInt(), PLAN_H_MAX.toInt())
            if (w.landing) why += "waypoint ${k + 1} is a LANDING point (the app never lands the real aircraft: use a normal waypoint and land by remote)"
        }
        return why
    }
}
