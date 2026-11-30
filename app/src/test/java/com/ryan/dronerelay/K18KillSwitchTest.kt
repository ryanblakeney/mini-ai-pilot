package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/** K-18 kill switch: each trigger independently, with the card's exact boundary pairs. */
class K18KillSwitchTest {

    private val cfg = KillConfig()
    private val now = 1_000_000_000L

    @Test fun frameAge301Fires300Not() {
        assertNotNull(KillSwitch.evaluate(now, 301L, 80, 0f, false, cfg))
        assertNull(KillSwitch.evaluate(now, 299L, 80, 0f, false, cfg))
        assertNull(KillSwitch.evaluate(now, 300L, 80, 0f, false, cfg))   // "> max" boundary: exactly 300 is OK
    }

    @Test fun battery15Fires16AndUnknownNot() {
        assertNotNull(KillSwitch.evaluate(now, 10L, 15, 0f, false, cfg))
        assertNull(KillSwitch.evaluate(now, 10L, 16, 0f, false, cfg))
        assertNull("battery -1 (unknown) must never trigger", KillSwitch.evaluate(now, 10L, -1, 0f, false, cfg))
        assertNotNull(KillSwitch.evaluate(now, 10L, 3, 0f, false, cfg))
    }

    @Test fun rc011Fires009Not() {
        assertNotNull(KillSwitch.evaluate(now, 10L, 80, 0.11f, false, cfg))
        assertNull(KillSwitch.evaluate(now, 10L, 80, 0.09f, false, cfg))
        assertNull(KillSwitch.evaluate(now, 10L, 80, 0.10f, false, cfg))  // deadband: > 0.10 required
    }

    @Test fun stopButtonFires() {
        assertNotNull(KillSwitch.evaluate(now, 0L, 80, 0f, true, cfg))
    }

    @Test fun allHealthyIsNull() {
        assertNull(KillSwitch.evaluate(now, 50L, 80, 0.05f, false, cfg))
        assertNull(KillSwitch.evaluate(now, 0L, 100, 0f, false, cfg))
    }

    @Test fun reasonsAreDescriptive() {
        val r = KillSwitch.evaluate(now, 400L, 80, 0f, false, cfg)!!
        assertTrue(r.contains("vision frame"))
        val b = KillSwitch.evaluate(now, 10L, 14, 0f, false, cfg)!!
        assertTrue(b.contains("battery"))
        val rc = KillSwitch.evaluate(now, 10L, 80, 0.5f, false, cfg)!!
        assertTrue(rc.contains("rc stick"))
    }
}
