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
    @Test fun phoneHeatAndPhoneBatteryAreAlerts() {
        assertTrue(HudState.alerts(null, null, null, 40f, 8, phoneBattPct = 55, thermal = 0).isEmpty())
        assertEquals(AlertLevel.WARN, HudState.alerts(null, null, null, 40f, 8, phoneBattPct = 18).single().level)
        assertEquals(AlertLevel.DANGER, HudState.alerts(null, null, null, 40f, 8, phoneBattPct = 9).single().level)
        assertEquals("PHONE HOT · vision slowed", HudState.alerts(null, null, null, 40f, 8, thermal = 3).single().text)
        assertEquals(AlertLevel.DANGER, HudState.alerts(null, null, null, 40f, 8, thermal = 4).first().level)
    }
    @Test fun rthCancelFailureRaisesDangerAlert() {
        val a = HudState.alerts(tele(), 0, null, 50f, 10, rthCancelFailed = true)
        assertEquals(1, a.size)
        assertEquals(AlertLevel.DANGER, a.single().level)
        assertTrue(a.single().text.contains("RTH CANCEL FAILED"))
        // An aircraft-critical DANGER must keep the rendered banner slot (HudLayout renders only list.first()):
        // the RTH failure may ride in the (+N) tail, but must never mask BATTERY.
        val b = HudState.alerts(tele(batt = 20), 0, null, 50f, 10, rthCancelFailed = true)
        assertTrue(b.first().text.contains("BATTERY"))
        assertTrue(b.any { it.text.contains("RTH CANCEL FAILED") })
    }
    @Test fun aspectFitKeepsThePictureSixteenByNineOnBothFoldScreens() {
        val cover = AspectFit.rect(960, 411, AspectFit.ASPECT)          // cover: full height, bars left/right
        assertEquals(411, cover[3]); assertEquals(731, cover[2]); assertEquals((960 - 731) / 2, cover[0]); assertEquals(0, cover[1])
        val inner = AspectFit.rect(832, 750, AspectFit.ASPECT)          // inner: full width, bars top/bottom
        assertEquals(832, inner[2]); assertEquals(468, inner[3]); assertEquals(0, inner[0]); assertEquals((750 - 468) / 2, inner[1])
    }
}
