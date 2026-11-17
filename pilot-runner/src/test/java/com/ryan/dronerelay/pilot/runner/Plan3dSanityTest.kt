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

    // ---- FIX H spawn self-contact probe (smoke8 ground-in-z-band case) ----

    @Test fun selfContactEmptyOrFarGridPasses() {
        assertNull(selfContactRadiusM(0f, 0f, -4.7f, emptyList()))
        // pole-class spawn (measured gt_min 1.03 m): clear at every probe radius
        assertNull(selfContactRadiusM(0f, 0f, -4.7f,
            listOf(doubleArrayOf(1.0, 0.0, -4.7), doubleArrayOf(0.0, 1.6, -4.75))))
    }

    @Test fun selfContactFirstFailingRadiusMatchesSmoke8GroundBand() {
        // smoke8 shape: ground-return cell centre ~0.46 m from the hover pose (0,0,-4.7):
        // 0.3 passes (pilot-default plan envelope), 0.5 fails -> printed radius 0.5
        val occ = listOf(doubleArrayOf(0.125, 0.0, -4.26))
        assertEquals(0.5f, selfContactRadiusM(0f, 0f, -4.7f, occ))
    }

    @Test fun selfContactTightCellFailsAtSmallestProbe() {
        assertEquals(0.3f, selfContactRadiusM(0f, 0f, -4.7f, listOf(doubleArrayOf(0.125, 0.0, -4.7))))
    }

    @Test fun selfContactPrintListIsNearestFirstAndBounded() {
        val occ = listOf(
            doubleArrayOf(0.0, 0.6, -4.7),    // 0.6 m
            doubleArrayOf(0.55, 0.0, -4.7),   // nearest: 0.55 m -> 0.3/0.5 pass, first fail 0.7
            doubleArrayOf(0.0, 1.1, -4.7),    // outside the m+0.3 = 1.0 m print window
        )
        val f = selfContactRadiusM(0f, 0f, -4.7f, occ)
        assertEquals(0.7f, f)
        val near = occupiedCentersWithin(0f, 0f, -4.7f, occ, f!! + 0.3f)
        assertEquals(2, near.size)
        assertEquals(0.55, near[0][0], 1e-9)   // nearest-first
        assertEquals(0.6, near[1][1], 1e-9)
    }

    @Test fun selfContactUsesRealGridSurface() {
        // end-to-end through the PUBLIC :pilot surface the runner uses (:pilot itself untouched):
        // updateCell / lHit / occupancySnapshot / VoxelKeys.centerOf
        val g = com.ryan.dronerelay.pilot.map.RollingGrid(com.ryan.dronerelay.pilot.map.GridConfig())
        val now = 10_000L
        g.updateCell(com.ryan.dronerelay.pilot.map.VoxelKeys.keyOf(g.cfg, 0.1f, 0.0f, -4.7f), g.cfg.lHit, now)
        g.updateCell(com.ryan.dronerelay.pilot.map.VoxelKeys.keyOf(g.cfg, 0.0f, 4.0f, -4.7f), g.cfg.lHit, now)
        val occ = g.occupancySnapshot(now).map {
            val c = com.ryan.dronerelay.pilot.map.VoxelKeys.centerOf(g.cfg, it.first)
            doubleArrayOf(c[0].toDouble(), c[1].toDouble(), c[2].toDouble())
        }
        assertEquals(2, occ.size)                                   // only OCCUPIED cells snapshot
        assertEquals(0.3f, selfContactRadiusM(0f, 0f, -4.7f, occ))  // near cell centre 0.125 m out
    }
}
