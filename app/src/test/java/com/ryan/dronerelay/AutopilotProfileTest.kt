package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test
import kotlin.math.abs
import kotlin.math.hypot

/**
 * 0.13.18-field: one-button AUTOPILOT chooser, saved-route list, real-plan preparation, background policy,
 * speed profiles (caps, cruise rule, ramps) and the speed-scaled route approach (braking + arrival radius).
 */
class AutopilotProfileTest {
    private val LAT = 33.0; private val LON = -97.0
    private fun inputs(sats: Int = 12, batt: Int = 80, alt: Double = 5.0, flying: Boolean = true, sim: Boolean = false, home: Boolean = true) = RealInputs(
        nowMs = 1_000_000L, telemMs = 999_900L, linkUp = true, sats = sats, homeSet = home, batteryPct = batt, altM = alt,
        lat = LAT, lon = LON, flying = flying, simConfirmed = sim, controlOn = false, homeLat = LAT, homeLon = LON)
    private fun plan(name: String, n: Int, h: Float = 10f, landingLast: Boolean = false, speed: Float = RouteEditor.NEW_WP_SPEED) =
        RoutePlan(name, (0 until n).map { k -> Waypoint(LAT + 0.001 * (k + 1), LON, h, speed, 0,
            if (landingLast && k == n - 1) WaypointType.LANDING else WaypointType.NORMAL) })

    // ---------------------------------------------------------------- button + chooser
    @Test fun buttonOnlyForRealLinkedAirborneSimOff() {
        assertTrue(Autopilot.buttonVisible(true, true, false))
        assertFalse(Autopilot.buttonVisible(false, true, false))   // laptop sim / no aircraft
        assertFalse(Autopilot.buttonVisible(true, false, false))   // on the ground
        assertFalse(Autopilot.buttonVisible(true, true, true))     // FC-sim bench keeps the old path
    }
    @Test fun topChooserIsHoverRoutesCancel() {
        assertEquals(listOf("Hover here", "Fly a saved route", "Cancel"), Autopilot.topChoices())
        assertEquals(Autopilot.Top.HOVER, Autopilot.topAt(0)); assertEquals(Autopilot.Top.PICK_ROUTE, Autopilot.topAt(1))
        assertNull(Autopilot.topAt(2)); assertNull(Autopilot.topAt(7)); assertNull(Autopilot.topAt(-1))
    }
    @Test fun routeRows_loadedPlanFirstThenSaved_nameAndCount() {
        val rows = Autopilot.routeRows(plan("field", 3), listOf(plan("A", 2), plan("B", 5)))
        assertEquals(listOf("On the map: field (3 wp)", "A (2 wp)", "B (5 wp)"), rows.map { it.label })
        assertEquals("field", rows[0].plan.name)
    }
    @Test fun routeRows_skipEmptyPlans_andEmptyListWhenNothingSaved() {
        assertEquals(listOf("A (2 wp)"), Autopilot.routeRows(plan("empty", 0), listOf(plan("A", 2), plan("none", 0))).map { it.label })
        assertTrue(Autopilot.routeRows(null, emptyList()).isEmpty())
        assertTrue(Autopilot.NO_ROUTES.contains("No saved routes"))
    }

    // ---------------------------------------------------------------- start blockers (plain words, shown on screen)
    @Test fun hoverStartsWhenArmConditionsPass() { assertTrue(Autopilot.startBlockers(Autopilot.Choice.HOVER, RealFlightGate(), inputs(), null, false).isEmpty()) }
    @Test fun hoverBlockedShowsEveryArmReason() {
        val why = Autopilot.startBlockers(Autopilot.Choice.HOVER, RealFlightGate(), inputs(sats = 6, batt = 30, alt = 1.0), null, false)
        assertTrue(why.any { it.contains("satellites") }); assertTrue(why.any { it.contains("Battery 30%") }); assertTrue(why.any { it.contains("below 1.5 m") })
    }
    @Test fun routeFarAndHighIsNotBlocked_noFence() {
        val far = RoutePlan("far", listOf(Waypoint(LAT + 0.01, LON, 30f, 0.7f)))   // ~1.1 km, 30 m
        assertTrue(Autopilot.startBlockers(Autopilot.Choice.ROUTE, RealFlightGate(), inputs(), far, false).isEmpty())
    }
    @Test fun routeWithLandingPointIsBlocked() {
        val why = Autopilot.startBlockers(Autopilot.Choice.ROUTE, RealFlightGate(), inputs(), plan("p", 3, landingLast = true), false)
        assertTrue(why.single().startsWith("Waypoint 3 is a landing point"))
    }
    @Test fun routeMissingIsBlocked() { assertTrue(Autopilot.startBlockers(Autopilot.Choice.ROUTE, RealFlightGate(), inputs(), null, false).isNotEmpty()) }
    @Test fun pcLinkBlocks() { assertTrue(Autopilot.startBlockers(Autopilot.Choice.HOVER, RealFlightGate(), inputs(), null, true).any { it.contains("PC link") }) }
    @Test fun alreadyArmed_armConditionsNotReAsked() {
        val g = RealFlightGate(); assertTrue(g.arm(inputs()).ok)
        assertTrue(Autopilot.startBlockers(Autopilot.Choice.ROUTE, g, inputs(batt = 30), plan("p", 2), false).isEmpty())
    }

    // ---------------------------------------------------------------- real plan preparation (clamp, never refuse)
    @Test fun realPlanLiftsLowWaypointsAndClampsHeights() {
        val p = RoutePlan("p", listOf(Waypoint(LAT, LON, 1f, 0.7f), Waypoint(LAT, LON, 99f, 0.7f), Waypoint(LAT, LON, 12f, 0.5f)))
        val r = Autopilot.realPlan(p).waypoints
        assertEquals(1.5f, r[0].heightM, 0f); assertEquals(RouteLimits.HEIGHT_MAX, r[1].heightM, 0f); assertEquals(12f, r[2].heightM, 0f)
        val low = Autopilot.realPlan(RoutePlan("low", listOf(Waypoint(LAT, LON, 2f, 0.7f), Waypoint(LAT, LON, 1.5f, 0.7f)))).waypoints
        assertEquals(2f, low[0].heightM, 0f); assertEquals(1.5f, low[1].heightM, 0f)   // 2-3 m routes fly as drawn
        assertEquals(0.5f, r[2].speedMps, 0f)
    }

    @Test fun hoverHoldsTheCurrentHeight_zeroVerticalCommand() {
        // HOLD = zero velocity in every axis: the Mini's own baro/GPS hold keeps the height it had when Hover was chosen
        val c = HoldBehavior.step(Observation(Telemetry(0L, "t", 0.0, 0.0, 0.0, LAT, LON, 2.3, 0.0, 0.0, 0.0, 80, 0.0, true, 12), 1L, null, null, 0f, 0f, 0f))
        assertEquals(VelCmd.ZERO, c)
    }

    // ---------------------------------------------------------------- leaving the screen
    @Test fun leaveScreen_serviceAlive_continues() { assertEquals(Autopilot.LeaveAction.CONTINUE, Autopilot.onLeaveScreen(true)) }
    @Test fun leaveScreen_noService_holdsAndKeepsControl() { assertEquals(Autopilot.LeaveAction.HOLD_KEEP_CONTROL, Autopilot.onLeaveScreen(false)) }

    // ---------------------------------------------------------------- profiles: caps, cruise rule, ramps
    @Test fun profileCapsMatchTheSpec() {
        with(FlightProfile.CINEMATIC) { assertEquals(1.0f, maxH, 0f); assertEquals(0.5f, maxV, 0f); assertEquals(15f, maxYaw, 0f) }
        with(FlightProfile.NORMAL) { assertEquals(3.0f, maxH, 0f); assertEquals(1.0f, maxV, 0f); assertEquals(30f, maxYaw, 0f) }
        with(FlightProfile.SPORT) { assertEquals(8.0f, maxH, 0f); assertEquals(2.0f, maxV, 0f); assertEquals(60f, maxYaw, 0f) }
        assertEquals(FlightProfile.NORMAL, FlightProfile.DEFAULT)
        assertEquals(FlightProfile.NORMAL, FlightProfile.fromName(null)); assertEquals(FlightProfile.NORMAL, FlightProfile.fromName("bogus"))
        assertEquals(FlightProfile.SPORT, FlightProfile.fromName("SPORT"))
    }
    @Test fun cinematicRampsAreGentlest() {
        assertTrue(FlightProfile.CINEMATIC.accelH < FlightProfile.NORMAL.accelH); assertTrue(FlightProfile.NORMAL.accelH <= FlightProfile.SPORT.accelH)
        assertTrue(FlightProfile.CINEMATIC.accelV < FlightProfile.NORMAL.accelV); assertTrue(FlightProfile.CINEMATIC.accelYaw < FlightProfile.NORMAL.accelYaw)
    }
    @Test fun cruiseRule_defaultOrHigherFliesTheCap_lowerOnlyLowers() {
        assertEquals(8f, FlightProfile.cruise(FlightProfile.SPORT, 0.7f), 0f)    // the drop-in default -> profile cap
        assertEquals(8f, FlightProfile.cruise(FlightProfile.SPORT, 1.0f), 0f)
        assertEquals(0.5f, FlightProfile.cruise(FlightProfile.SPORT, 0.5f), 0f)  // explicitly lowered -> honoured
        assertEquals(3f, FlightProfile.cruise(FlightProfile.NORMAL, 0.7f), 0f)
        assertEquals(1f, FlightProfile.cruise(FlightProfile.CINEMATIC, 0.7f), 0f)
        assertEquals(0.4f, FlightProfile.cruise(FlightProfile.CINEMATIC, 0.4f), 0f)
        assertEquals(3f, FlightProfile.cruise(FlightProfile.NORMAL, Float.NaN), 0f); assertEquals(3f, FlightProfile.cruise(FlightProfile.NORMAL, 0f), 0f)
    }
    @Test fun safetyConfigCarriesProfileAndNoFence() {
        val c = FlightProfile.SPORT.safetyConfig(Pilot.NO_FENCE_M)
        assertEquals(8f, c.maxHoriz, 0f); assertEquals(2f, c.maxUp, 0f); assertEquals(2f, c.maxDown, 0f); assertEquals(60f, c.maxYaw, 0f)
        assertTrue(c.maxRadiusM > 1e6f)
    }
    @Test fun safetyLayerRampsAtProfileAccel_andSwapsWithoutJolt() {
        val s = SafetyLayer(FlightProfile.CINEMATIC.safetyConfig(Pilot.NO_FENCE_M))
        var t = 1000L; var out = VelCmd.ZERO
        fun step(c: VelCmd) { t += 50; out = s.filter(c, SafetyInput(t, t, t, 5f, 0f, 0f, 0f, 80, null, true)).cmd }
        step(VelCmd(5f, 0f, 0f, 0f)); assertTrue("first tick ramps, got ${out.fwd}", out.fwd <= 0.4f * 0.05f + 1e-4f)
        repeat(100) { step(VelCmd(5f, 0f, 0f, 0f)) }; assertEquals(1.0f, out.fwd, 1e-3f)      // Cinematic cap reached, gently
        s.cfg = FlightProfile.SPORT.safetyConfig(Pilot.NO_FENCE_M)                              // mid-flight change: no reset to zero
        step(VelCmd(5f, 0f, 0f, 0f)); assertTrue(out.fwd >= 1.0f); assertTrue(out.fwd <= 1.0f + 2.0f * 0.05f + 1e-3f)
        repeat(200) { step(VelCmd(9f, 0f, 0f, 0f)) }; assertEquals(8f, out.fwd, 1e-3f)
    }

    // ---------------------------------------------------------------- arrival scaling + braking
    @Test fun arrivalRadiusScalesWithSpeed() {
        assertEquals(1.0f, FlightProfile.reachM(1f), 0f); assertEquals(1.0f, FlightProfile.reachM(3f), 0f); assertEquals(2.0f, FlightProfile.reachM(8f), 0f)
        assertTrue(FlightProfile.nearM(8f) >= FlightProfile.reachM(8f) + 1.5f); assertEquals(RouteLimits.NEAR_M, FlightProfile.nearM(1f), 0f)
    }
    @Test fun brakingDistanceIsVSquaredOver2a() {
        assertEquals(16f, FlightProfile.brakeDistM(8f), 1e-4f); assertEquals(2.25f, FlightProfile.brakeDistM(3f), 1e-4f)
        assertEquals(0f, FlightProfile.brakeSpeed(1f, 2f), 0f); assertEquals(8f, FlightProfile.brakeSpeed(18f, 2f), 1e-4f)
    }

    private fun tele(alt: Double) = Telemetry(0L, "test", 0.0, 0.0, 0.0, 40.0, -80.0, alt, 0.0, 0.0, 0.0, 90, 0.0, true, 12,
        homeLat = 40.0, homeLon = -80.0, homeSet = true)

    /** Simple plant that follows the command exactly but through the profile's SafetyLayer (ramps + caps). */
    private fun fly(p: FlightProfile?, leg: FlightLeg, maxTicks: Int = 4000): Triple<RouteBehavior, Float, Float> {
        val b = RouteBehavior(listOf(leg)).also { it.profile = p }
        val s = SafetyLayer(p?.safetyConfig(Pilot.NO_FENCE_M) ?: SafetyConfig())
        var n = 0f; var e = 0f; var alt = leg.up; var now = 1000L; var maxSpeed = 0f; var overshoot = 0f
        repeat(maxTicks) {
            if (b.finished) return Triple(b, maxSpeed, overshoot)
            now += 50
            val c = b.step(Observation(tele(alt.toDouble()), now, null, null, n, e, 0f))
            val o = s.filter(c, SafetyInput(now, now, now, alt, n, e, 0f, 80, null, true)).cmd
            maxSpeed = maxOf(maxSpeed, o.horiz)
            n += o.fwd * 0.05f; e += o.right * 0.05f; alt -= o.down * 0.05f
            overshoot = maxOf(overshoot, n - leg.n)
        }
        return Triple(b, maxSpeed, overshoot)
    }
    @Test fun sportCruisesAtTheCapAndArrivesWithoutOvershoot() {
        val (b, vmax, over) = fly(FlightProfile.SPORT, FlightLeg(120f, 0f, 10f, 0.7f, 0L, WaypointType.NORMAL))
        assertTrue("finished", b.finished)
        assertTrue("reached sport cruise, got $vmax", vmax > 7.5f && vmax <= 8f + 1e-3f)
        assertTrue("overshoot $over m", over <= 0.5f)
    }
    @Test fun normalAndCinematicStayUnderTheirCaps() {
        val (b1, v1, o1) = fly(FlightProfile.NORMAL, FlightLeg(60f, 0f, 10f, 0.7f, 0L, WaypointType.NORMAL))
        assertTrue(b1.finished); assertTrue(v1 <= 3f + 1e-3f && v1 > 2.5f); assertTrue(o1 <= 0.5f)
        val (b2, v2, _) = fly(FlightProfile.CINEMATIC, FlightLeg(30f, 0f, 10f, 0.7f, 0L, WaypointType.NORMAL))
        assertTrue(b2.finished); assertTrue(v2 <= 1f + 1e-3f)
    }
    @Test fun explicitLowWaypointSpeedIsHonouredInSport() {
        val (b, vmax, _) = fly(FlightProfile.SPORT, FlightLeg(40f, 0f, 10f, 0.5f, 0L, WaypointType.NORMAL))
        assertTrue(b.finished); assertTrue("vmax $vmax", vmax <= 0.5f + 1e-3f)
    }
    @Test fun legacyRouteBehaviourUnchangedWithoutProfile() {
        val (b, vmax, _) = fly(null, FlightLeg(20f, 0f, 5f, 1f, 0L, WaypointType.NORMAL))
        assertTrue(b.finished); assertTrue(vmax <= 1f + 1e-4f)
    }
}
