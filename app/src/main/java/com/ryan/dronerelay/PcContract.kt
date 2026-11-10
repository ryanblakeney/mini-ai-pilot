package com.ryan.dronerelay

/**
 * The contract for the PC control link (WebSocket server on [PC_PORT]). All limits live here in one place so the
 * app, the tests and the README never drift apart. Pure Kotlin, no Android types — everything here is unit-testable.
 */
object PcContract {
    /** Max north velocity, m/s. */
    const val VN_MAX = 1.0f
    /** Max east velocity, m/s. */
    const val VE_MAX = 1.0f
    /** Max vertical velocity, m/s (DOWN positive). */
    const val VD_MAX = 0.5f
    /** Max yaw rate, deg/s clockwise. */
    const val YAW_MAX = 30f
    /** How often the phone re-sends the last command to the flight controller (DJI needs fresh virtual-stick data continuously). */
    const val RESEND_HZ = 20
    /** No PC message for this long while engaged -> release virtual stick (hover / RC takes over). */
    const val WATCHDOG_MS = 1000L
    /** Still no PC message this long after a watchdog release -> auto-land. */
    const val LAND_AFTER_MS = 10000L
    /** While engaged and the battery is at or below this percent: release + land. */
    const val LOW_BATT_PCT = 30
    /** TCP port the PC connects to (ws://<phone-tailscale-ip>:8721). */
    const val PC_PORT = 8721

    /** Clamp each axis of a NED command to the limits above. */
    fun clamp(v: NedVel): NedVel = NedVel(
        v.vn.coerceIn(-VN_MAX, VN_MAX),
        v.ve.coerceIn(-VE_MAX, VE_MAX),
        v.vd.coerceIn(-VD_MAX, VD_MAX),
        v.yawRate.coerceIn(-YAW_MAX, YAW_MAX)
    )

    /**
     * NED velocity -> DJI virtual-stick fields [roll, pitch, yaw, throttle].
     * From DJI's official Flight Controller virtual-stick guide table, row
     * "Ground | Velocity: Roll+ -> Go North, Pitch+ -> Go East":
     * with FlightCoordinateSystem.GROUND + RollPitchControlMode.VELOCITY, positive Roll moves the aircraft NORTH and
     * positive Pitch moves it EAST. VerticalControlMode.VELOCITY: positive throttle = UP, and our NED vd is DOWN-positive,
     * hence throttle = -vd. Yaw field is deg/s, positive clockwise — same sign as our yawRate.
     */
    fun toDjiFields(v: NedVel): FloatArray = floatArrayOf(v.vn, v.ve, v.yawRate, -v.vd)

    /**
     * Simple satellite-quality level reported to the PC:
     * 0 = fewer than 4 sats (no reliable fix), 1 = 4-6, 2 = 7-9, 3 = 10 or more. Documented in the README.
     */
    fun gpsLevel(sats: Int): Int = when {
        sats >= 10 -> 3
        sats >= 7 -> 2
        sats >= 4 -> 1
        else -> 0
    }
}

/**
 * A velocity command in the world NORTH/EAST/DOWN frame (AirSim NED convention):
 * vn = m/s north, ve = m/s east, vd = m/s DOWN (positive = descending), yawRate = deg/s clockwise.
 */
data class NedVel(val vn: Float, val ve: Float, val vd: Float, val yawRate: Float)

/** Result of one [PcWatchdog.step] tick. */
enum class PcEvent { NONE, RELEASE, LAND }

/**
 * Watchdog state machine for the PC link, with an injectable clock so it is trivially testable:
 *  - while engaged and the PC has been silent for more than [PcContract.WATCHDOG_MS] -> [PcEvent.RELEASE] (once per silence period)
 *  - a RELEASE fired and [PcContract.LAND_AFTER_MS] more elapse with no message -> [PcEvent.LAND] (once)
 *  - any [onMessage] cancels a pending LAND; a later silence then fires a fresh RELEASE.
 *  - [onClientGone] while engaged performs the release immediately and arms the LAND countdown (returns true when it did).
 */
class PcWatchdog(private val nowFn: () -> Long) {
    @Volatile var hasClient = false; private set
    @Volatile var engaged = false; private set
    private var lastMsgMs = 0L
    private var armedForLand = false
    private var landed = false
    private var releasedAtMs = 0L

    /** Any byte from the PC counts as "alive": stamps the clock and cancels a pending LAND. */
    @Synchronized fun onMessage(t: Long) { lastMsgMs = t; hasClient = true; armedForLand = false; landed = false }

    /** The PC's socket went away. If engaged: release now (caller does the disable) and arm the LAND countdown. */
    @Synchronized fun onClientGone(t: Long): Boolean {
        hasClient = false
        if (!engaged) return false
        engaged = false; armedForLand = true; releasedAtMs = t
        return true
    }

    @Synchronized fun setEngaged(b: Boolean) {
        engaged = b; armedForLand = false; landed = false
        if (b) lastMsgMs = nowFn()
    }

    /** Advance the machine; returns the event (if any) that just fired. */
    @Synchronized fun step(t: Long): PcEvent {
        if (engaged && !armedForLand && !landed && t - lastMsgMs > PcContract.WATCHDOG_MS) {
            armedForLand = true; releasedAtMs = t
            return PcEvent.RELEASE
        }
        if (armedForLand && t - releasedAtMs > PcContract.LAND_AFTER_MS) {
            armedForLand = false; landed = true
            return PcEvent.LAND
        }
        return PcEvent.NONE
    }
}
