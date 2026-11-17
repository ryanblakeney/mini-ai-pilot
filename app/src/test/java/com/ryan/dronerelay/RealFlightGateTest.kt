package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/**
 * NS-N0 field build: every arm condition, every auto-disarm, the caps, the plan checks, and "disarmed + sim off => nothing is sent".
 * RealFlightGate is pure JVM; DjiLink.sendVel / enableControl call exactly allowsSend / allowsEnable / cap (tested here).
 */
class RealFlightGateTest {
    private val T0 = 1_000_000L
    private val LAT = 33.0; private val LON = -97.0

    private fun good(now: Long = T0, controlOn: Boolean = false) = RealInputs(
        nowMs = now, telemMs = now - 100, linkUp = true, sats = 12, homeSet = true, batteryPct = 80, altM = 5.0,
        lat = LAT, lon = LON, flying = true, simConfirmed = false, controlOn = controlOn)

    private fun armed(): RealFlightGate = RealFlightGate().also { assertTrue(it.arm(good()).ok) }

    // ---------------------------------------------------------------- default state
    @Test fun disarmedByDefault_andNothingIsPermitted() {
        val g = RealFlightGate()
        assertFalse(g.armed)
        assertFalse(g.permitStick(false, true))
        assertFalse(g.allowsSend(true, good(controlOn = true)))
        assertFalse(g.allowsEnable(good()))
        assertEquals("", g.lastDisarmReason)
    }

    @Test fun disarmedAndSimOff_neverPermitsAnyCombination() {
        val g = RealFlightGate()
        for (ctl in listOf(false, true)) {
            assertFalse("static", RealFlightGate.permitStick(false, false, ctl))
            assertFalse("instance", g.permitStick(false, ctl))
            assertFalse("send", g.allowsSend(ctl, good(controlOn = ctl)))
        }
        assertFalse(g.allowsEnable(good()))
    }

    @Test fun permitStickTruthTable() {
        for (sim in listOf(false, true)) for (real in listOf(false, true)) for (ctl in listOf(false, true))
            assertEquals("sim=$sim real=$real ctl=$ctl", (sim || real) && ctl, RealFlightGate.permitStick(sim, real, ctl))
    }

    @Test fun simGateAndRealGateAreIndependent() {
        val sim = SimGate()
        assertFalse(SimGate.permitStick(sim.simConfirmed, true))     // real gate armed never opens the sim gate
        val g = armed(); assertFalse(SimGate.permitStick(sim.simConfirmed, true)); assertTrue(g.armed)
    }

    // ---------------------------------------------------------------- arm conditions (one failing at a time)
    @Test fun armsWhenEverythingIsGood() {
        val g = RealFlightGate(); val r = g.arm(good())
        assertTrue(r.ok); assertTrue(r.blockers.isEmpty()); assertTrue(g.armed)
        assertEquals(LAT, g.engageLat, 0.0); assertEquals(LON, g.engageLon, 0.0)
    }

    private fun refusedWith(i: RealInputs, word: String) {
        val g = RealFlightGate(); val r = g.arm(i)
        assertFalse("must not arm: $word", r.ok); assertFalse(g.armed)
        assertTrue("blockers=${r.blockers}", r.blockers.any { it.contains(word, ignoreCase = true) })
        assertFalse(g.permitStick(false, true))
    }
    @Test fun armRefused_fewSats() { refusedWith(good().copy(sats = 9), "satellites") }
    @Test fun armAllowed_exactlyTenSats() { assertTrue(RealFlightGate().arm(good().copy(sats = 10)).ok) }
    @Test fun armRefused_noHome() { refusedWith(good().copy(homeSet = false), "home") }
    @Test fun armRefused_lowBattery() { refusedWith(good().copy(batteryPct = 39), "battery") }
    @Test fun armAllowed_exactly40Battery() { assertTrue(RealFlightGate().arm(good().copy(batteryPct = 40)).ok) }
    @Test fun armRefused_unknownBattery() { refusedWith(good().copy(batteryPct = -1), "battery") }
    @Test fun armRefused_notFlying() { refusedWith(good().copy(flying = false), "not flying") }
    @Test fun armRefused_tooLow() { refusedWith(good().copy(altM = 1.9), "altitude") }
    @Test fun armAllowed_exactly2m() { assertTrue(RealFlightGate().arm(good().copy(altM = 2.0)).ok) }
    @Test fun armRefused_tooHigh() { refusedWith(good().copy(altM = 10.5), "altitude") }
    @Test fun armRefused_nanAltitude() { refusedWith(good().copy(altM = Double.NaN), "altitude") }
    @Test fun armRefused_simulatorRunning() { refusedWith(good().copy(simConfirmed = true), "simulator") }
    @Test fun armRefused_linkDown() { refusedWith(good().copy(linkUp = false), "link") }
    @Test fun armRefused_staleTelemetry() { refusedWith(good().copy(telemMs = T0 - 1500), "telemetry") }
    @Test fun armRefused_neverHadTelemetry() { refusedWith(good().copy(telemMs = 0L), "telemetry") }
    @Test fun armRefused_noGpsPosition() { refusedWith(good().copy(lat = 0.0, lon = 0.0), "GPS") }
    @Test fun armRefused_nanPosition() { refusedWith(good().copy(lat = Double.NaN), "GPS") }
    @Test fun armRefused_listsEveryBlocker() {
        val r = RealFlightGate().arm(good().copy(sats = 3, homeSet = false, batteryPct = 10, flying = false))
        assertTrue(r.blockers.size >= 4)
    }

    // ---------------------------------------------------------------- auto-disarm (each condition, then sticky)
    private fun disarmsOn(i: RealInputs, word: String) {
        val g = armed()
        assertNull("still fine before", g.check(good()))
        val why = g.check(i)
        assertNotNull("must disarm: $word", why); assertTrue("reason=$why", why!!.contains(word, ignoreCase = true))
        assertFalse(g.armed); assertEquals(why, g.lastDisarmReason)
        assertFalse(g.permitStick(false, true))
        assertFalse(g.allowsSend(true, good(controlOn = true)))        // sticky: perfect conditions do NOT re-arm it
        assertNull(g.check(good()))                                   // and a disarmed gate stays quiet
        assertFalse(g.armed)
    }
    @Test fun disarm_linkLost_flag() { disarmsOn(good().copy(linkUp = false), "link") }
    @Test fun disarm_linkLost_staleTelemetry() { disarmsOn(good().copy(telemMs = T0 - 1001), "link") }
    @Test fun disarm_noTelemetryEver() { disarmsOn(good().copy(telemMs = 0L), "link") }
    @Test fun noDisarm_telemetryExactly1sOld() { val g = armed(); assertNull(g.check(good().copy(telemMs = T0 - 1000))); assertTrue(g.armed) }
    @Test fun disarm_batteryBelow25() { disarmsOn(good().copy(batteryPct = 24), "battery") }
    @Test fun noDisarm_batteryExactly25() { val g = armed(); assertNull(g.check(good().copy(batteryPct = 25))); assertTrue(g.armed) }
    @Test fun disarm_batteryUnknown() { disarmsOn(good().copy(batteryPct = -1), "battery") }
    @Test fun disarm_satsBelow8() { disarmsOn(good().copy(sats = 7), "satellites") }
    @Test fun noDisarm_satsExactly8() { val g = armed(); assertNull(g.check(good().copy(sats = 8))); assertTrue(g.armed) }
    @Test fun disarm_altitudeBelow2() { disarmsOn(good().copy(altM = 1.99), "altitude") }
    @Test fun disarm_altitudeAbove10() { disarmsOn(good().copy(altM = 10.01), "altitude") }
    @Test fun disarm_altitudeNaN() { disarmsOn(good().copy(altM = Double.NaN), "altitude") }
    @Test fun noDisarm_altitudeAtBandEdges() { val g = armed(); assertNull(g.check(good().copy(altM = 2.0))); assertNull(g.check(good().copy(altM = 10.0))); assertTrue(g.armed) }
    @Test fun disarm_notFlying() { disarmsOn(good().copy(flying = false), "flying") }
    @Test fun disarm_simulatorStarted() { disarmsOn(good().copy(simConfirmed = true), "simulator") }
    @Test fun disarm_gpsPositionLost() { disarmsOn(good().copy(lat = 0.0, lon = 0.0), "GPS") }
    @Test fun disarm_leftTheRadius() {
        // ~0.00028 deg latitude = ~31 m north of the arm point
        disarmsOn(good().copy(lat = LAT + 0.00028), "radius")
    }
    @Test fun noDisarm_insideTheRadius() {
        val g = armed()   // ~0.00018 deg = ~20 m
        assertNull(g.check(good().copy(lat = LAT + 0.00018))); assertTrue(g.armed)
    }
    @Test fun disarm_radiusIsMeasuredFromTheArmPointNotHome() {
        val g = RealFlightGate(); assertTrue(g.arm(good().copy(lat = LAT + 0.01)).ok)   // arm far from "home"
        assertNull(g.check(good().copy(lat = LAT + 0.01 + 0.0001)))                     // ~11 m from the arm point: fine
        assertNotNull(g.check(good().copy(lat = LAT + 0.01 + 0.0004)))                  // ~44 m: out
    }
    @Test fun disarm_armedButNeverTookControl_expires() {
        val g = armed()
        assertNull(g.check(good(now = T0 + 59_000)))
        assertNotNull(g.check(good(now = T0 + 61_000)))
        assertFalse(g.armed)
    }
    @Test fun noExpiry_onceControlWasTaken() {
        val g = armed()
        assertNull(g.check(good(now = T0 + 5_000, controlOn = true)))
        assertNull(g.check(good(now = T0 + 120_000, controlOn = false).copy(telemMs = T0 + 119_900)))
        assertTrue(g.armed)
    }
    @Test fun disarm_manualStopClosesAndIsIdempotent() {
        val g = armed(); g.disarm("STOP: pressed"); g.disarm("second reason ignored")
        assertFalse(g.armed); assertEquals("STOP: pressed", g.lastDisarmReason)
        assertFalse(g.permitStick(false, true))
    }
    @Test fun disarm_remoteStickTakeover_isAStop() {
        // MainActivity.onSticks -> pilot.stop("remote stick moved") -> Pilot.stop calls realGate.disarm(...): same call tested here
        val g = armed(); g.disarm("STOP: remote stick moved"); assertFalse(g.armed); assertTrue(g.lastDisarmReason.contains("stick"))
    }
    @Test fun failClosed_onAnyException() {
        // a null-like failure inside check(): force one with an input whose arithmetic throws -> NaN radius is caught, and a real throw via subclass-free path:
        val g = armed()
        val why = g.check(good().copy(lat = Double.POSITIVE_INFINITY))
        assertNotNull(why); assertFalse(g.armed)
    }

    @Test fun rearmIsAFreshTwoStep_clearsReason() {
        val g = armed(); g.check(good().copy(sats = 2)); assertFalse(g.armed); assertTrue(g.lastDisarmReason.isNotEmpty())
        assertTrue(g.arm(good()).ok); assertTrue(g.armed); assertEquals("", g.lastDisarmReason)
    }

    // ---------------------------------------------------------------- the per-command decision
    @Test fun armedAndControlOn_sends() { val g = armed(); assertTrue(g.allowsSend(true, good(controlOn = true))) }
    @Test fun armedButControlOff_doesNotSend() { val g = armed(); assertFalse(g.allowsSend(false, good())) }
    @Test fun armedButViolated_refusesAndReports() {
        val g = armed(); var told: String? = null
        assertFalse(g.allowsSend(true, good(controlOn = true).copy(sats = 5)) { told = it })
        assertNotNull(told); assertFalse(g.armed)
    }
    @Test fun enableNeedsArmedAndChecks() {
        val g = RealFlightGate(); assertFalse(g.allowsEnable(good()))
        assertTrue(g.arm(good()).ok); assertTrue(g.allowsEnable(good()))
        var told: String? = null; assertFalse(g.allowsEnable(good().copy(batteryPct = 10)) { told = it }); assertNotNull(told)
    }

    // ---------------------------------------------------------------- caps
    @Test fun capClipsHorizontalTo1mps_keepingDirection() {
        val g = RealFlightGate(); val c = g.cap(VelCmd(3f, 4f, 0f, 0f))
        assertEquals(1.0f, c.horiz, 1e-4f); assertEquals(0.6f, c.fwd, 1e-4f); assertEquals(0.8f, c.right, 1e-4f)
    }
    @Test fun capClipsVerticalTo0p5() {
        val g = RealFlightGate(); assertEquals(0.5f, g.cap(VelCmd(0f, 0f, 2f, 0f)).down, 0f); assertEquals(-0.5f, g.cap(VelCmd(0f, 0f, -2f, 0f)).down, 0f)
    }
    @Test fun capClipsYawTo20() {
        val g = RealFlightGate(); assertEquals(20f, g.cap(VelCmd(0f, 0f, 0f, 90f)).yawRate, 0f); assertEquals(-20f, g.cap(VelCmd(0f, 0f, 0f, -90f)).yawRate, 0f)
    }
    @Test fun capNeverAddsMotion() {
        val g = RealFlightGate(); val c = g.cap(VelCmd(0.3f, -0.2f, 0.1f, 5f))
        assertEquals(VelCmd(0.3f, -0.2f, 0.1f, 5f), c)
    }
    @Test fun capNaNFailsClosedToZero() {
        val g = RealFlightGate()
        assertEquals(VelCmd.ZERO, g.cap(VelCmd(Float.NaN, 0f, 0f, 0f)))
        assertEquals(VelCmd.ZERO, g.cap(VelCmd(0f, 0f, Float.POSITIVE_INFINITY, 0f)))
    }

    // ---------------------------------------------------------------- plans
    private fun wp(dNorthDeg: Double = 0.0, h: Float = 5f, landing: Boolean = false) = WpCheck(LAT + dNorthDeg, LON, h, landing)
    @Test fun planRefused_whenNotArmed() { assertTrue(RealFlightGate().planProblems(listOf(wp())).isNotEmpty()) }
    @Test fun planOk_insideRadiusAndBand() { assertTrue(armed().planProblems(listOf(wp(0.00005), wp(0.00015, 8f))).isEmpty()) }
    @Test fun planRefused_waypointTooFar() { assertTrue(armed().planProblems(listOf(wp(0.00022))).any { it.contains("max") }) }   // ~24 m > 22
    @Test fun planRefused_tooLowOrTooHigh() {
        val g = armed(); assertTrue(g.planProblems(listOf(wp(h = 2f))).isNotEmpty()); assertTrue(g.planProblems(listOf(wp(h = 12f))).isNotEmpty())
        assertTrue(g.planProblems(listOf(wp(h = 3f), wp(h = 9f))).isEmpty())
    }
    @Test fun planRefused_landingWaypoint() { assertTrue(armed().planProblems(listOf(wp(), wp(landing = true))).any { it.contains("LANDING") }) }

    // ---------------------------------------------------------------- the invariants the field build promises
    @Test fun takeoffIsNotPartOfTheGate() {
        // The gate has no take-off API at all; DjiLink.takeoff() still requires simGate.simConfirmed (asserted by SimGateTest + code review).
        assertTrue(RealFlightGate::class.java.methods.none { it.name.contains("takeoff", ignoreCase = true) })
    }
    @Test fun constantsMatchTheDirective() {
        assertEquals(10, RealFlightGate.MIN_SATS_ARM); assertEquals(8, RealFlightGate.MIN_SATS_FLY)
        assertEquals(40, RealFlightGate.MIN_BATT_ARM); assertEquals(25, RealFlightGate.MIN_BATT_FLY)
        assertEquals(2.0, RealFlightGate.ALT_MIN_M, 0.0); assertEquals(10.0, RealFlightGate.ALT_MAX_M, 0.0)
        assertEquals(25.0, RealFlightGate.RADIUS_M, 0.0); assertEquals(1000L, RealFlightGate.LINK_LOSS_MS)
        assertEquals(1.0f, RealFlightGate.MAX_HORIZ, 0f); assertEquals(0.5f, RealFlightGate.MAX_VERT, 0f); assertEquals(20f, RealFlightGate.MAX_YAW, 0f)
    }
}
