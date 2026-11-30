package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * K-18: OccMap semantics against the FROZEN python code — the fixture cloud + goldens come from
 * tools/k18_gen_fixtures.py, which calls follow_pilot.polar_clearance / ray_clear / stop_v directly.
 */
class K18OccMapTest {

    private val t0 = 10_000L

    private fun cloud(): List<OccPoint> =
        DesktopOrt.testResourceText("k18/occ_cloud.csv").lineSequence().filter { it.isNotBlank() }.map {
            val p = it.split(','); OccPoint(p[0].toFloat(), p[1].toFloat(), 1.0f, t0)
        }.toList()

    private fun golden(tag: String): List<Pair<String, DoubleArray>> {
        val out = ArrayList<Pair<String, DoubleArray>>()
        for (line in DesktopOrt.testResourceText("k18/occ_expected.csv").lineSequence().filter { it.isNotBlank() }) {
            val parts = line.split(',')
            if (parts[0] != tag) continue
            // yaw rows carry a sub-tag (polar/prox); rayclear/stopv/stopv_edge rows are tag + values only
            val hasSub = parts[1] == "polar" || parts[1] == "prox"
            val key = if (hasSub) parts[1] else "values"
            val vals = if (hasSub) parts.drop(2) else parts.drop(1)
            out += Pair(key, DoubleArray(vals.size) { vals[it].toDouble() })
        }
        return out
    }

    @Test
    fun polarBinningMatchesPythonExactly() {
        val occ = OccMap()
        occ.addCloud(cloud())
        val yaws = mapOf("yaw0" to 0.0, "yaw45" to Math.toRadians(45.0), "yawm100" to Math.toRadians(-100.0))
        for ((tag, yaw) in yaws) {
            val prox = occ.polarProximity(0f, 0f, yaw)
            val g = golden(tag)
            val proxGolden = g.first { it.first == "prox" }.second
            val clearGolden = g.first { it.first == "polar" }.second
            assertEquals(24, proxGolden.size)
            for (i in 0 until 24) {
                assertEquals("$tag prox[$i]", proxGolden[i].toFloat(), prox[i], 1e-5f)
                // the raw clearance golden must equal the python transform of prox too
                assertEquals("$tag clear[$i]", clearGolden[i], 3.0 * (1.0 - proxGolden[i]), 1e-6)
            }
        }
    }

    @Test
    fun rayClearMatchesPythonAtTwelveBearings() {
        val occ = OccMap()
        occ.addCloud(cloud())
        val g = golden("rayclear").first().second
        assertEquals(12, g.size)
        for (k in 0 until 12) {
            val b = Math.toRadians((k * 30).toDouble())
            assertEquals("rayClear bearing ${k * 30} deg", g[k], occ.rayClear(0f, 0f, b), 1e-6)
        }
    }

    @Test
    fun stopVFormulaGoldenValues() {
        // clear = 0.764 -> exactly 0; monotone; capped at RMAX behaviour; python-computed edge table
        assertEquals(0.0, StopShield.stopV(0.764), 1e-12)
        assertEquals(0.0, StopShield.stopV(0.5), 1e-12)          // below keep-out -> max(0, ...) -> 0
        val edges = golden("stopv_edge").first().second           // clears [0, 0.5, 0.764, 1, 2, 3, 5, 8, 9]
        val clears = doubleArrayOf(0.0, 0.5, 0.764, 1.0, 2.0, 3.0, 5.0, 8.0, 9.0)
        assertEquals(clears.size, edges.size)
        for (i in clears.indices) assertEquals("stop_v(${clears[i]})", edges[i], StopShield.stopV(clears[i]), 1e-7)   // fixture precision is %.9g
        // analytic spot: stop_v(8) from the formula itself
        val v8 = -0.2275 + 0.35 * Math.sqrt(0.4225 + 5.7143 * (8.0 - 0.764))
        assertEquals(v8, StopShield.stopV(8.0), 1e-12)
        assertTrue(StopShield.stopV(8.0) > 2.0)                  // sanity: plenty of room at 8 m
    }

    @Test
    fun ttlExpiryDropsOldPoints() {
        val occ = OccMap()
        occ.addCloud(listOf(OccPoint(2f, 0f, 1f, 1_000L)))                       // old
        assertEquals(1, occ.pointCount)
        occ.addCloud(listOf(OccPoint(4f, 0f, 1f, 1_000L + 30_001L)))              // 30 s newer -> old expires
        assertEquals(1, occ.pointCount)
        assertEquals("the 2 m point expired; only the 4 m point remains", 4.0, occ.rayClear(0f, 0f, 0.0), 1e-6)
    }

    @Test
    fun capacityCapDropsOldest() {
        val occ = OccMap(capacity = 100)
        occ.addCloud((0 until 120).map { OccPoint(it.toFloat(), 0f, 1f, t0) })
        assertEquals(100, occ.pointCount)
        // oldest (the 0..19 block) evicted: beam north contains remaining points; nearest is 20 m out -> capped 8
        assertEquals(8.0, occ.rayClear(0f, 0f, 0.0), 1e-9)
        // survival check via a second map that keeps them: same cloud (starting 1 m out) without eviction sees it
        val occ2 = OccMap()
        occ2.addCloud((1 until 120).map { OccPoint(it.toFloat(), 0f, 0f, t0) })
        assertEquals(1.0, occ2.rayClear(0f, 0f, 0.0), 1e-6)
    }

    @Test
    fun freeAlongKeepOutSemantics() {
        // K-18 frozen rule: free iff (clear - 0.764) >= dist. Wall 2 m ahead -> free only to 1.236 m.
        val occ = OccMap()
        occ.addCloud(listOf(OccPoint(2f, 0f, 1.5f, t0)))
        assertTrue(occ.freeAlong(0f, 0f, 1f, 0f, 1.0f))            // 1.0 <= 1.236 free
        assertTrue(occ.freeAlong(0f, 0f, 1f, 0f, 1.236f))          // exactly the capacity -> free (>=)
        assertFalse(occ.freeAlong(0f, 0f, 1f, 0f, 1.5f))           // 1.5 > 1.236 blocked
        assertTrue("no points: clear = RMAX, everything free", OccMap().freeAlong(0f, 0f, 1f, 0f, 1.0f))
        // direction convention: beam east of a point due north is clear
        assertTrue(occ.freeAlong(0f, 0f, 0f, 1f, 5f))
    }

    @Test
    fun addCloudEmptyAndReset() {
        val occ = OccMap()
        occ.addCloud(emptyList())
        assertEquals(0, occ.pointCount)
        occ.addCloud(cloud())
        assertTrue(occ.pointCount > 0)
        occ.reset()
        assertEquals(0, occ.pointCount)
        assertEquals(8.0, occ.rayClear(0f, 0f, 0.0), 0.0)
        val p = occ.polarProximity(0f, 0f, 0.0)
        for (i in 0 until 24) assertEquals(0f, p[i], 0f)
    }
}
