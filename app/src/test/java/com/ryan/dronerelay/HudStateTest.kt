package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

class HudStateTest {
    private fun tele(batt: Int = 80, sats: Int = 14) = Telemetry(0L, "t", 0.0, 0.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, batt, 0.0, true, sats)

    @Test fun whoIsFlyingPriority() {
        assertEquals(Who.NO_LINK, HudState.annunciate(false, true, Mode.FOLLOW, true, true, false).who)
        assertEquals(Who.RETURNING, HudState.annunciate(true, true, Mode.FOLLOW, true, true, false).who)
        assertEquals(Who.PC, HudState.annunciate(true, true, Mode.FOLLOW, true, false, false).who)
        val app = HudState.annunciate(true, true, Mode.FOLLOW, false, false, true)
        assertEquals(Who.APP, app.who); assertEquals("APP FLYING · FOLLOW", app.label); assertTrue(app.sim)
        assertEquals("YOU FLY", HudState.annunciate(true, false, Mode.HOLD, false, false, false).label)
    }

    @Test fun alertsWorstFirst() {
        assertTrue(HudState.alerts(tele(), 100, 10.0, 50f, 10).isEmpty())
        val a = HudState.alerts(tele(batt = 30, sats = 6), 4000, 60.0, 50f, 10)
        assertEquals(listOf("LINK LOST 4s", "FENCE 60/50 m", "BATTERY 30%", "WEAK GPS · 6 sats"), a.map { it.text })
        assertEquals(AlertLevel.DANGER, HudState.alerts(tele(batt = 20), 0, null, 50f, 10).single().level)
        assertEquals(AlertLevel.WARN, HudState.alerts(tele(), 0, 45.0, 50f, 10).single().level)
    }
}
