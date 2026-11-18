package com.ryan.dronerelay

/**
 * 0.15.2 PRE-FLIGHT checks (Ryan 2026-11-18: "when I go to the DJI app I have to clean up compass calibration and all these
 * other things ... add those requirements to make me aware of them in our application").
 * Pure decisions only (JVM-tested). DjiLink fills [PfInputs] from the MSDK 4.18 callbacks; MainActivity shows the list.
 * DISPLAY + BLOCKERS ONLY: nothing here sends a flight command. Compass calibration is a separate, ground-only action.
 */
object Preflight {
    enum class Level { OK, WARN, BAD, UNKNOWN }
    data class Item(val key: String, val label: String, val level: Level, val text: String, val fix: String = "")
    /** One DJI health message (DJIDiagnostics): the same warnings DJI Fly shows, with DJI's own reason + solution. */
    data class Diag(val code: Int, val type: String, val reason: String, val solution: String)

    data class PfInputs(
        val linkUp: Boolean,
        val sats: Int,                     // -1 unknown
        val gpsLevel: Int,                 // DJI GPSSignalLevel LEVEL_n (0..10), -1 unknown/NONE
        val homeSet: Boolean,
        val batteryPct: Int,               // -1 unknown
        val batteryTempC: Float,           // NaN unknown
        val compassError: Boolean?,        // null unknown
        val compassCalibrating: Boolean,
        val calState: String,              // CompassCalibrationState name, "" unknown
        val imuPreheating: Boolean?,       // null unknown
        val gimbalPitch: Double,           // NaN unknown
        val diags: List<Diag>,
        val diagsSeen: Boolean,            // the diagnostics callback has fired at least once
        /** VID-1a: last drone-camera recording problem this session (SD missing/full, unsupported API, failed call) — null = none. */
        val camProblem: String? = null,
    )

    const val MIN_SATS = RealFlightGate.MIN_SATS_ARM
    const val MIN_BATT = RealFlightGate.MIN_BATT_ARM
    const val BATT_COLD_C = 15f            // DJI: warm the battery above ~15 C before take-off
    const val BATT_HOT_C = 50f

    fun items(i: PfInputs): List<Item> {
        val out = ArrayList<Item>()
        if (!i.linkUp) {
            out += Item("link", "Aircraft link", Level.BAD, "Not connected", "Turn on the remote and the aircraft; plug the phone into the remote")
            i.camProblem?.let { out += camItem(it) }
            return out
        }
        out += Item("link", "Aircraft link", Level.OK, "Connected")
        out += when {
            i.compassCalibrating -> Item("compass", "Compass", Level.WARN, "Calibrating: ${calText(i.calState)}")
            i.compassError == null -> Item("compass", "Compass", Level.UNKNOWN, "No compass reading yet")
            i.compassError -> Item("compass", "Compass", Level.BAD, "Compass error", "Calibrate the compass (button below), away from metal, cars and rebar")
            else -> Item("compass", "Compass", Level.OK, "Normal")
        }
        out += when (i.imuPreheating) {
            null -> Item("imu", "IMU", Level.UNKNOWN, "No IMU reading yet")
            true -> Item("imu", "IMU", Level.WARN, "Warming up - wait before take-off")
            false -> Item("imu", "IMU", Level.OK, "Ready")
        }
        out += when {
            i.sats < 0 -> Item("gps", "GPS", Level.UNKNOWN, "No GPS reading yet")
            i.sats < MIN_SATS -> Item("gps", "GPS", Level.BAD, "${i.sats} satellites (need $MIN_SATS)" + lvl(i.gpsLevel), "Wait in the open, away from trees and the house")
            i.gpsLevel in 0..2 -> Item("gps", "GPS", Level.WARN, "${i.sats} satellites, weak signal" + lvl(i.gpsLevel), "Wait a minute for a stronger signal")
            else -> Item("gps", "GPS", Level.OK, "${i.sats} satellites" + lvl(i.gpsLevel))
        }
        out += if (i.homeSet) Item("home", "Home point", Level.OK, "Recorded")
               else Item("home", "Home point", Level.BAD, "Not recorded yet", "Wait for GPS; DJI records home when the signal is good")
        out += when {
            i.batteryPct < 0 -> Item("batt", "Battery", Level.UNKNOWN, "No battery reading yet")
            i.batteryPct < MIN_BATT -> Item("batt", "Battery", Level.BAD, "${i.batteryPct}% (need $MIN_BATT% for autopilot)" + temp(i.batteryTempC), "Swap or charge the battery")
            i.batteryTempC.isFinite() && i.batteryTempC < BATT_COLD_C -> Item("batt", "Battery", Level.WARN, "${i.batteryPct}%" + temp(i.batteryTempC) + " - cold", "Warm it up (hover low for a minute) before flying hard")
            i.batteryTempC.isFinite() && i.batteryTempC > BATT_HOT_C -> Item("batt", "Battery", Level.WARN, "${i.batteryPct}%" + temp(i.batteryTempC) + " - hot", "Let it cool before the next flight")
            else -> Item("batt", "Battery", Level.OK, "${i.batteryPct}%" + temp(i.batteryTempC))
        }
        out += if (i.gimbalPitch.isFinite()) Item("gimbal", "Camera", Level.OK, "Pitch %.0f° (autopilot sets %d°)".format(i.gimbalPitch, GimbalPresets.FLIGHT_DEG))
               else Item("gimbal", "Camera", Level.UNKNOWN, "No gimbal reading yet")
        // DJI's own health messages: exactly what DJI Fly would warn about. Anything from DJI counts as a warning, and as BAD when
        // it names the compass, IMU, motor, ESC, propeller, sensor error or calibration.
        if (i.diags.isEmpty()) out += Item("dji", "DJI warnings", if (i.diagsSeen) Level.OK else Level.UNKNOWN, if (i.diagsSeen) "None" else "Waiting for the aircraft's health report")
        else i.diags.forEach { d -> out += Item("dji:${d.code}", "DJI: ${d.type.lowercase().replace('_', ' ')}", if (serious(d)) Level.BAD else Level.WARN, d.reason.ifBlank { "code ${d.code}" }, d.solution) }
        // VID-1a: an amber reminder when the drone's own video recording failed (WARN on purpose: it must never block the autopilot).
        i.camProblem?.let { out += camItem(it) }
        out += Item("djifly", "Needs DJI Fly", Level.OK, "Only for firmware updates, fly-zone unlocks and IMU calibration")
        return out
    }

    private fun camItem(problem: String) = Item("camrec", "Drone camera video", Level.WARN, problem,
        "Check the SD card in the drone (present, not full); the next recording retries automatically")

    private val SERIOUS = Regex("compass|imu|motor|esc|propeller|calibrat|sensor error|magnetic|interference|overheat", RegexOption.IGNORE_CASE)
    fun serious(d: Diag): Boolean = SERIOUS.containsMatchIn(d.reason) || SERIOUS.containsMatchIn(d.solution)

    /** BAD items in plain words, for the autopilot start blockers (link/GPS/home/battery are already covered by the gate). */
    fun autopilotBlockers(items: List<Item>): List<String> =
        items.filter { it.level == Level.BAD && it.key !in setOf("link", "gps", "home", "batt") }.map { "${it.label}: ${it.text}" + if (it.fix.isNotBlank()) " - ${it.fix}" else "" }

    /** Text for the CHECKS button: "CHECKS ✓" when nothing is red or amber, else the count. */
    fun buttonText(items: List<Item>): String {
        val bad = items.count { it.level == Level.BAD }; val warn = items.count { it.level == Level.WARN }
        return when { bad > 0 -> "CHECKS: $bad RED"; warn > 0 -> "CHECKS: $warn"; items.any { it.level == Level.UNKNOWN } -> "CHECKS …"; else -> "ALL CLEAR" }
    }
    fun worst(items: List<Item>): Level = when {
        items.any { it.level == Level.BAD } -> Level.BAD; items.any { it.level == Level.WARN } -> Level.WARN
        items.any { it.level == Level.UNKNOWN } -> Level.UNKNOWN; else -> Level.OK }

    // ---------- compass calibration (ground only, motors off) ----------
    /** Why calibration may not start right now (empty = allowed). */
    fun calibrationBlockers(linkUp: Boolean, flying: Boolean, motorsOn: Boolean): List<String> {
        val why = ArrayList<String>()
        if (!linkUp) why += "Connect the aircraft first"
        if (flying) why += "Land first - compass calibration is on the ground only"
        if (motorsOn) why += "Turn the motors off first"
        return why
    }
    fun calText(state: String): String = when (state) {
        "HORIZONTAL" -> "STEP 1: hold the aircraft LEVEL and turn around slowly, a full 360°"
        "VERTICAL" -> "STEP 2: hold the aircraft NOSE DOWN and turn around slowly, a full 360°"
        "SUCCESSFUL" -> "Compass calibrated ✓"
        "FAILED" -> "Calibration FAILED - move away from metal, cars and buildings and try again"
        "NOT_CALIBRATING" -> "Not calibrating"
        else -> "Waiting for the aircraft…"
    }

    private fun lvl(l: Int) = if (l >= 0) " (signal level $l)" else ""
    private fun temp(t: Float) = if (t.isFinite()) ", " + Units.temp(t.toDouble()) else ""
}
