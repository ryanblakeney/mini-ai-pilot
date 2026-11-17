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
        lat = LAT, lon = LON, flying = true, simConfirmed = false, controlOn = controlOn, homeLat = LAT - 0.0001, homeLon = LON)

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
    @Test fun armRefused_tooLow() { refusedWith(good().copy(altM = 1.4), "below 1.5 m") }
    @Test fun armAllowed_exactly1p5m() { assertTrue(RealFlightGate().arm(good().copy(altM = 1.5)).ok) }
    @Test fun armAllowed_ryansHoverHeight2m() { assertTrue(RealFlightGate().arm(good().copy(altM = 2.0)).ok) }
    @Test fun armAllowed_high_noCeiling() { assertTrue(RealFlightGate().arm(good().copy(altM = 45.0)).ok) }   // 0.13.18: DJI max height is the backstop
    @Test fun armRefused_homeNotAPosition() { refusedWith(good().copy(homeLat = 0.0, homeLon = 0.0), "home") }
    @Test fun armRefused_nanAltitude() { refusedWith(good().copy(altM = Double.NaN), "below 1.5 m") }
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
    @Test fun floor_briefDipBelow1mDoesNotRelease() {
        val g = armed()
        assertNull(g.check(good(now = 1_000_000L).copy(altM = 0.9)))
        assertNull(g.check(good(now = 1_000_499L).copy(altM = 0.8)))       // 0.499 s below: still flying
        assertNull(g.check(good(now = 1_000_550L).copy(altM = 1.2)))       // back up: timer resets
        assertNull(g.check(good(now = 1_000_600L).copy(altM = 0.9)))
        assertNull(g.check(good(now = 1_001_000L).copy(altM = 0.9)))       // 0.4 s since the NEW dip
        assertTrue(g.armed)
    }
    @Test fun floor_sustainedHalfSecondBelow1mReleases() {
        val g = armed()
        assertNull(g.check(good(now = 1_000_000L).copy(altM = 0.9)))
        val why = g.check(good(now = 1_000_500L).copy(altM = 0.9))
        assertNotNull(why); assertTrue(why!!, why.contains("altitude")); assertFalse(g.armed)
    }
    @Test fun floor_2to2p8mHoverNeverReleases() {
        val g = armed(); var t = 1_000_000L
        for (a in listOf(2.0, 2.8, 2.1, 1.6, 2.4, 1.1, 2.0)) { t += 100; assertNull(g.check(good(now = t).copy(altM = a))) }
        assertTrue(g.armed)
    }
    @Test fun noDisarm_highAltitude_noCeiling() { val g = armed(); assertNull(g.check(good().copy(altM = 60.0))); assertTrue(g.armed) }
    @Test fun disarm_altitudeNaN() { disarmsOn(good().copy(altM = Double.NaN), "altitude") }
    @Test fun noDisarm_altitudeExactlyAtFloor() { val g = armed(); assertNull(g.check(good().copy(altM = 1.0))); assertTrue(g.armed) }
    @Test fun disarm_notFlying() { disarmsOn(good().copy(flying = false), "flying") }
    @Test fun disarm_simulatorStarted() { disarmsOn(good().copy(simConfirmed = true), "simulator") }
    @Test fun disarm_gpsPositionLost() { disarmsOn(good().copy(lat = 0.0, lon = 0.0), "GPS") }
    @Test fun noFence_farFromHomeAndArmPointNeverDisarms() {
        val g = armed()                                                         // 0.13.18-field: no horizontal fence at all
        assertNull(g.check(good().copy(lat = LAT + 0.01)))                      // ~1.1 km away
        assertNull(g.check(good().copy(lat = LAT + 0.05, lon = LON + 0.05)))    // ~7 km away
        assertTrue(g.armed)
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
        // a non-finite position must close the gate (fail closed), never pass as "fine"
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

    // ---------------------------------------------------------------- caps (profile-based since 0.13.18-field)
    @Test fun defaultProfileIsNormal() { assertEquals(FlightProfile.NORMAL, RealFlightGate().profile) }
    @Test fun capNormal_3_1_30_keepingDirection() {
        val g = RealFlightGate(); val c = g.cap(VelCmd(6f, 8f, 5f, 90f))
        assertEquals(3.0f, c.horiz, 1e-4f); assertEquals(1.8f, c.fwd, 1e-4f); assertEquals(2.4f, c.right, 1e-4f)
        assertEquals(1.0f, c.down, 0f); assertEquals(30f, c.yawRate, 0f)
        assertEquals(-1.0f, g.cap(VelCmd(0f, 0f, -5f, -90f)).down, 0f); assertEquals(-30f, g.cap(VelCmd(0f, 0f, 0f, -90f)).yawRate, 0f)
    }
    @Test fun capCinematic_1_05_15() {
        val g = RealFlightGate().apply { profile = FlightProfile.CINEMATIC }; val c = g.cap(VelCmd(3f, 4f, -3f, 90f))
        assertEquals(1.0f, c.horiz, 1e-4f); assertEquals(-0.5f, c.down, 0f); assertEquals(15f, c.yawRate, 0f)
    }
    @Test fun capSport_8_2_60() {
        val g = RealFlightGate().apply { profile = FlightProfile.SPORT }; val c = g.cap(VelCmd(30f, 40f, 9f, 200f))
        assertEquals(8.0f, c.horiz, 1e-3f); assertEquals(2.0f, c.down, 0f); assertEquals(60f, c.yawRate, 0f)
        assertEquals(VelCmd(5f, 0f, 1f, 40f), g.cap(VelCmd(5f, 0f, 1f, 40f)))   // inside the caps: untouched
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

    // ---------------------------------------------------------------- plans (0.13.18-field: only landing / empty / broken positions refuse)
    private fun wp(dNorthDeg: Double = 0.0, h: Float = 5f, landing: Boolean = false) = WpCheck(LAT + dNorthDeg, LON, h, landing)
    @Test fun planRefused_whenNotArmed() { assertTrue(RealFlightGate().planProblems(listOf(wp())).isNotEmpty()) }
    @Test fun planOk_farAwayAndHigh_noDistanceOrHeightCheck() { assertTrue(armed().planProblems(listOf(wp(0.002, 30f), wp(0.01, 1f))).isEmpty()) }
    @Test fun planRefused_landingWaypoint() { assertTrue(armed().planProblems(listOf(wp(), wp(landing = true))).any { it.contains("landing") }) }
    @Test fun planRefused_empty() { assertTrue(RealFlightGate.routeProblems(emptyList()).isNotEmpty()) }
    @Test fun planRefused_brokenPosition() { assertTrue(RealFlightGate.routeProblems(listOf(WpCheck(0.0, 0.0, 5f, false))).isNotEmpty()) }

    // ---------------------------------------------------------------- the invariants the field build promises
    @Test fun takeoffIsNotPartOfTheGate() {
        // The gate has no take-off API at all; DjiLink.takeoff() still requires simGate.simConfirmed (asserted by SimGateTest + code review).
        assertTrue(RealFlightGate::class.java.methods.none { it.name.contains("takeoff", ignoreCase = true) })
    }
    @Test fun constantsMatchTheDirective() {
        assertEquals(10, RealFlightGate.MIN_SATS_ARM); assertEquals(8, RealFlightGate.MIN_SATS_FLY)
        assertEquals(40, RealFlightGate.MIN_BATT_ARM); assertEquals(25, RealFlightGate.MIN_BATT_FLY)
        assertEquals(1.0, RealFlightGate.ALT_MIN_M, 0.0); assertEquals(1.5, RealFlightGate.MIN_ARM_ALT_M, 0.0); assertEquals(500L, RealFlightGate.FLOOR_SUSTAIN_MS); assertEquals(1000L, RealFlightGate.LINK_LOSS_MS)
    }
}
