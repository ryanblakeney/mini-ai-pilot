package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.Telemetry
import com.ryan.dronerelay.pilot.route.Waypoint
import com.ryan.dronerelay.pilot.route.RoutePlan

import org.junit.Assert.*
import org.junit.Test

class RoutePreflightTest {
    private fun tele(now: Long = 10_000L, sats: Int = 12, batt: Int = 90, stale: Boolean = false) = Telemetry(
        if (stale) now - 5000 else now, "test", 0.0, 0.0, 0.0,
        40.0, -80.0, 5.0, 0.0, 0.0, 0.0, batt, 0.0, true, sats,
        homeLat = 40.0, homeLon = -80.0, homeSet = true)
    private val near = Waypoint(40.0002, -80.0002)                       // ~28 m from home: inside fence 40 & los 100
    private val plan = RoutePlan("ok", listOf(near))
    private fun check(p: RoutePlan = plan, t: Telemetry? = tele(), home: Boolean = true, now: Long = 10_000L) =
        RoutePreflight.check(p, t, home, fenceM = 40f, maxDistM = 100f, batteryMinPct = 40, nowMs = now)
    private fun fails(items: List<PreflightItem>, vararg ids: String) {
        for (id in ids) assertFalse("$id should fail", items.first { it.id == id }.pass)
        for (it in items.filter { it.id !in ids && !it.manual }) assertTrue("${it.id} should pass", it.pass)
    }

    @Test fun happyPathGreenExceptManualAirspace() {
        val items = check()
        assertTrue(items.filter { !it.manual }.all { it.pass })
        assertFalse(RoutePreflight.allClear(items))                                        // manual gate stays red
        assertTrue(RoutePreflight.allClear(items.map { if (it.manual) it.copy(pass = true) else it }))
    }

    @Test fun emptyPlanFails() { fails(check(RoutePlan("e", emptyList())), "waypoints-not-empty") }
    @Test fun staleTelemetryFails() { fails(check(t = tele(stale = true)), "link-live") }
    @Test fun noTelemetryFailsLinkGpsBattery() {
        val items = check(t = null)
        fails(items, "link-live", "gps-lock", "battery-ok")
    }
    @Test fun fewSatsFails() { fails(check(t = tele(sats = 6)), "gps-lock") }
    @Test fun homeUnknownFails() { fails(check(home = false), "home-set") }
    @Test fun lowBatteryFails() { fails(check(t = tele(batt = 30)), "battery-ok") }
    @Test fun tooHighWaypointFails() { fails(check(RoutePlan("h", listOf(Waypoint(40.0002, -80.0, 35f)))), "heights-ok") }
    @Test fun waypointBeyondFenceFails() { fails(check(RoutePlan("f", listOf(Waypoint(40.01, -80.0)))), "fence-ok") }
    @Test fun tooManyWaypointsFails() { fails(check(RoutePlan("m", List(31) { near })), "count-ok") }

    @Test fun airspaceIsManualAndInitiallyRed() {
        val air = check().first { it.id == "airspace" }
        assertTrue(air.manual); assertFalse(air.pass)
        assertTrue(air.label.contains("B4UFLY") && air.label.contains("Maxwell"))
    }
}
