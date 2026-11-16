package com.ryan.dronerelay.pilot.map

import org.junit.Assert.*
import org.junit.Test

/**
 * Step 1 (docs/MAP1_GUIDE.md): meet the types. No stub calls — this class must stay green
 * while every other Map1Step*Test is red on TODO("MAP-1 step N ...").
 */
class Map1Step1SanityTest {
    @Test fun syntheticFixtureLoadsAndSeesTheWallSixMetresAhead() {
        val fx = Map1Fixtures.loadSynthetic()
        assertEquals(60, fx.frames.size)
        assertEquals(64, fx.w); assertEquals(36, fx.h)
        val f0 = fx.depthFrame(0)
        for (row in intArrayOf(17, 18)) for (col in intArrayOf(31, 32))
            assertEquals("centre pixel ($row,$col) must see the north wall", 6.0, f0.at(row, col).toDouble(), 0.05)
    }

    @Test fun m2ReplayFixtureLoads() {
        val fx = Map1Fixtures.loadM2Replay()
        assertEquals(47, fx.frames.size)
        assertEquals(64, fx.w); assertEquals(36, fx.h)
        assertEquals(47 * 64 * 36, fx.depth.size)
        assertTrue("far/sky returns must survive the fixture", fx.depth.any { it > 30f })
    }

    @Test fun rollingGridConstructsWithTheDefaultConfig() {
        val g = RollingGrid()
        assertEquals(GridConfig(), g.cfg)
    }

    @Test fun syntheticManifestCarriesTheGroundTruth() {
        val gt = Map1Fixtures.loadSynthetic().gt
        assertEquals("6.0", gt["wall_north"])
        assertEquals("10.0", gt["wall_east"])
        assertEquals("0.0", gt["floor_down"])
        assertEquals("3.0 3.5 2.0 2.5 -1.0 0.0", gt["box"])
    }
}
