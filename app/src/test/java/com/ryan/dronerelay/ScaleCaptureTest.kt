package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/**
 * 0.15.0-scale: the pure logic behind the gimbal preset buttons and the measured-rate summary.
 * The gimbal part is a SAFETY surface: enabled ONLY with a live aircraft link, and the only two values are 0 and -20.
 */
class ScaleCaptureTest {
    // ---- gimbal presets (pure decision part) ----
    @Test fun presetsAreExactlyZeroAndMinus20() {
        assertEquals(listOf(0, -20), GimbalPresets.presets)
    }

    @Test fun pressEnabledOnlyWhenLinked() {
        assertTrue(GimbalPresets.enabled(true))
        assertFalse(GimbalPresets.enabled(false))
    }

    @Test fun labelsShowTheHonestLinkState() {
        assertEquals("Gimbal 0\u00b0", GimbalPresets.label(0, true))
        assertEquals("Gimbal -20\u00b0", GimbalPresets.label(-20, true))
        assertTrue(GimbalPresets.label(0, false).contains("not linked"))
        assertTrue(GimbalPresets.label(-20, false).contains("not linked"))
    }

    @Test fun eventInfoIsPlainDegrees() {
        assertEquals("0", GimbalPresets.eventInfo(0))
        assertEquals("-20", GimbalPresets.eventInfo(-20))
    }

    // ---- rate summary (the app logs the MEASURED rate, never claims 10) ----
    @Test fun rateSummaryOneDecimalFromCountsAndDuration() {
        assertEquals("frames 8.3 Hz tele 7.6 Hz", RateSummary.summary(83, 76, 10_000))
        assertEquals("frames 1.0 Hz tele 4.0 Hz", RateSummary.summary(1, 4, 1_000))
        assertEquals("frames 0.0 Hz tele 0.0 Hz", RateSummary.summary(0, 0, 5_000))
    }

    @Test fun rateSummaryZeroOrNegativeDurationIsNa() {
        assertEquals("frames n/a Hz tele n/a Hz", RateSummary.summary(5, 5, 0))
        assertEquals("frames n/a Hz tele n/a Hz", RateSummary.summary(5, 5, -1))
    }
}
