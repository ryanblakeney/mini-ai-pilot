package com.ryan.dronerelay.pilot.runner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/** PLAN-3D rig-sanity verdict classification (t_bd5a3add FIX C) — pure helpers, smoke-proof fixtures. */
class Plan3dSanityTest {

    // ---- spawn_invalid tripwire ----

    @Test fun saneSpawnPasses() {
        assertNull(spawnInvalidReason(0.05f, 0.02f, 4.66f, doubleArrayOf(0.0, 0.0, 4.7), 5.0f))
    }

    @Test fun envelopeViolationFlagsSpawn() {
        // seed 5002 in the smoke: settled 0.12 m from a box face (margin clearance < 0)
        assertNotNull(spawnInvalidReason(1.20f, 1.12f, 4.67f, doubleArrayOf(0.0, 0.0, 4.7), -0.53f))
        assertNotNull(spawnInvalidReason(0f, 0f, 4.7f, null, 0f))   // <= 0 counts, even exactly 0
    }

    @Test fun offStartSpawnFlagsSpawn() {
        // seeds 5001-5007 in the smoke: settled ~1.6 m from the 0,0 start (previous death spot)
        val r = spawnInvalidReason(1.21f, 1.14f, 4.57f, doubleArrayOf(0.0, 0.0, 4.7), 5.0f)
        assertNotNull(r)
        assertTrue(r!!.contains("scene start"))
    }

    @Test fun wrongAltitudeSpawnCaught3D() {
        // seed 5003: same n/e but alt 7.61 vs the 4.7 start — pure 3-D distance catches it
        assertNotNull(spawnInvalidReason(0f, 0f, 7.61f, doubleArrayOf(0.0, 0.0, 4.7), 5.0f))
    }

    @Test fun distanceBoundaryIsStrict() {
        assertNull(spawnInvalidReason(1.0f, 0f, 4.7f, doubleArrayOf(0.0, 0.0, 4.7), 5.0f))   // == 1.0 m ok
        assertNotNull(spawnInvalidReason(1.01f, 0f, 4.7f, doubleArrayOf(0.0, 0.0, 4.7), 5.0f))
    }

    @Test fun noStartSkipsDistanceCheckOnly() {
        assertNull(spawnInvalidReason(9f, 9f, 9f, null, 5.0f))                    // (a) only, clearance fine
        assertNull(spawnInvalidReason(9f, 9f, 9f, doubleArrayOf(0.0, 0.0), 5f))   // malformed start ignored
        assertNotNull(spawnInvalidReason(9f, 9f, 9f, doubleArrayOf(0.0, 0.0), -1f)) // envelope still applies
    }

    @Test fun infiniteClearanceIgnored() {
        assertNull(spawnInvalidReason(0f, 0f, 4.7f, doubleArrayOf(0.0, 0.0, 4.7), Float.POSITIVE_INFINITY))
    }

    // ---- sim_stall watchdog ----

    @Test fun stallAfterTenSecondsStale() {
        assertTrue(simStall(20_000L, 9_999L))
        assertEquals(false, simStall(20_000L, 10_001L))   // 9999 ms stale -> alive
    }

    @Test fun freshPoseNeverStalled() {
        assertEquals(false, simStall(System.currentTimeMillis(), System.currentTimeMillis()))
        assertEquals(false, simStall(1_000L, 2_000L))     // clock skew guard: never negative-stall
    }

    @Test fun customWindow() {
        assertTrue(simStall(3_000L, 0L, stallMs = 2_000L))
        assertEquals(false, simStall(3_000L, 0L, stallMs = 3_000L))
    }
}
