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

    /** v2 contract (M5_DESIGN §5): dense ring 120x120x40 and the 15 m ray cap replace the old radius. */
    @Test fun defaultConfigMatchesTheV2GridContract() {
        val c = GridConfig()
        assertEquals(120, c.ringX); assertEquals(120, c.ringY); assertEquals(40, c.ringZ)
        assertEquals(0.25f, c.cell, 0f)
        assertEquals(15f, c.maxRayM, 0f)
        assertEquals(0.4f, c.minRayM, 0f)
        assertEquals(0.3f, c.minConf, 0f)
        // OctoMap sensor model (Wurm et al. 2010): P(hit)=0.7, P(miss)=0.4
        assertEquals(Math.log(0.7 / 0.3), c.lHit.toDouble(), 1e-3)   // +0.8473
        assertEquals(Math.log(0.4 / 0.6), c.lFree.toDouble(), 1e-3)   // -0.4055
        assertEquals(c.lFree, c.freeAt, 0f)                            // one miss sits exactly on the FREE line
        assertEquals(0.0f, c.occAt, 0f)                                // OCCUPIED at p > 0.5 ⇔ l > 0
        assertEquals(-2.0f, c.lMin, 0f); assertEquals(3.51f, c.lMax, 0f)
        assertEquals(25_000L, c.decayTauMs)
        assertEquals(0.35f, c.decayCutoff, 0f)
        assertEquals(64, c.raysX); assertEquals(36, c.raysY)
    }

    /** DepthFrame confidence (M5_DESIGN §5): null = everything trusted; maskBox zeroes a rect. */
    @Test fun depthFrameConfidenceDefaultsToOneAndMaskBoxZeroesTheRect() {
        val f = DepthFrame(0L, 8, 4, 5f, 5f, 4f, 2f, FloatArray(32) { 6.5f })
        assertEquals(1f, f.confAt(0, 0), 0f)       // no conf array -> everything trusted
        assertNull(f.conf)
        f.maskBox(1, 2, 2, 5)                       // inclusive rectangle rows 1..2, cols 2..5
        assertNotNull(f.conf)
        assertEquals(0f, f.confAt(1, 2), 0f)
        assertEquals(0f, f.confAt(2, 5), 0f)
        assertEquals(1f, f.confAt(0, 2), 0f)
        assertEquals(1f, f.confAt(3, 5), 0f)
        assertEquals(1f, f.confAt(1, 6), 0f)
        assertEquals(6.5f, f.at(1, 2), 0f)          // masking must not touch the depth values
    }
}
