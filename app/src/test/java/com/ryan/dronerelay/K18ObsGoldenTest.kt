package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.min
import kotlin.math.sin

/**
 * K-18 golden test: 12 hand-written synthetic states -> obs31, expected values computed in the test from
 * the FROZEN python formulas (ppo_follow_v2._obs31 / build_bc_obs conventions): prox = 1-clip(clear,0,3)/3,
 * walker = [bearing_rad, range/10, visible, min(tss,10)/10], body velocity, AGL — including the prox bin
 * wrap edges (bin 0 straight ahead, CLOCKWISE), the range/10 scale and the tss cap.
 */
class K18ObsGoldenTest {

    /** The obs31 built the same way the behavior builds it, from raw physical inputs — hand-checked inputs. */
    private fun buildGolden(proxClears: DoubleArray, bearingErr: Float, range: Float, visible: Boolean, tss: Float, vx: Float, vy: Float, z: Float): FloatArray {
        val prox = FloatArray(24) { i -> (1.0 - min(proxClears[i % proxClears.size], 3.0) / 3.0).toFloat() }
        return FollowV2Obs.build(prox, bearingErr, range, visible, tss, vx, vy, z)
    }

    /** Synthetic point -> (bin, clearance) exactly like python polar_clearance binning, used to build cases. */
    private fun putBin(clears: DoubleArray, relRad: Double, dist: Double) {
        var b = Math.rint(relRad / (2.0 * PI / 24)).toInt() % 24
        if (b < 0) b += 24
        if (dist < clears[b]) clears[b] = dist
    }

    @Test
    fun goldenTwelveStates() {
        val full3 = DoubleArray(24) { 3.0 }

        // 1) empty world: all prox 0, walker unseen zeros (tss 0 => dim 27 = 0; tss scaling covered in 8)
        var o = buildGolden(full3, 0f, 0f, false, 0f, 0f, 0f, 2.134f)
        check(o, 1, DoubleArray(31) { if (it == 30) 2.134 else 0.0 })

        // 2) point 1.5 m straight ahead (rel=0): bin 0 clearance 1.5 -> prox 0.5
        var c = full3.copyOf(); putBin(c, 0.0, 1.5)
        o = buildGolden(c, 0f, 0f, false, 0f, 0f, 0f, 1f)
        var exp = DoubleArray(31); exp[0] = 1 - 1.5 / 3.0; exp[30] = 1.0
        check(o, 2, exp)

        // 3) CLOCKWISE binning: point at rel = +7.6 deg (inside bin 1; not 7.5 — the exact boundary rounds
        //    half-to-even to bin 0 in both numpy and Math.rint) at 2.4 m
        c = full3.copyOf(); putBin(c, Math.toRadians(7.6), 2.4)
        o = buildGolden(c, 0f, 0f, false, 0f, 0f, 0f, 1f)
        exp = DoubleArray(31); exp[1] = 1 - 2.4 / 3.0; exp[30] = 1.0
        check(o, 3, exp)

        // 4) wrap edge: rel = -7.6 deg must land in bin 23 (clockwise bins, negative = left)
        c = full3.copyOf(); putBin(c, Math.toRadians(-7.6), 0.6)
        o = buildGolden(c, 0f, 0f, false, 0f, 0f, 0f, 1f)
        exp = DoubleArray(31); exp[23] = 1 - 0.6 / 3.0; exp[30] = 1.0
        check(o, 4, exp)

        // 5) wrap edge at pi: rel = +179.9 deg -> bin round(179.9/15)=round(11.99)=12; rel = -179.9 -> bin 12 too
        c = full3.copyOf(); putBin(c, Math.toRadians(179.9), 1.2); putBin(c, Math.toRadians(-179.9), 2.7)
        o = buildGolden(c, 0f, 0f, false, 0f, 0f, 0f, 1f)
        exp = DoubleArray(31); exp[12] = 1 - 1.2 / 3.0; exp[30] = 1.0   // min of the two: 1.2
        check(o, 5, exp)

        // 6) cap beyond 3 m: clearance 4.7 clips to 3 -> prox 0 (same as unseen)
        c = full3.copyOf(); putBin(c, Math.toRadians(45.0), 4.7)
        o = buildGolden(c, 0f, 0f, false, 0f, 0f, 0f, 1f)
        check(o, 6, DoubleArray(31) { if (it == 30) 1.0 else 0.0 })

        // 7) walker feature scaling: bearing -0.5 rad, range 5.5 -> 0.55, visible, tss 3.2 -> 0.32
        o = buildGolden(full3, -0.5f, 5.5f, true, 3.2f, 0.7f, -0.2f, 2.0f)
        exp = DoubleArray(31); exp[24] = -0.5; exp[25] = 0.55; exp[26] = 1.0; exp[27] = 0.32; exp[28] = 0.7; exp[29] = -0.2; exp[30] = 2.0
        check(o, 7, exp)

        // 8) tss cap at 10 s: tss 14 -> 1.0 exactly
        o = buildGolden(full3, 0.1f, 2.0f, false, 14f, 0f, 0f, 2.134f)
        exp = DoubleArray(31); exp[24] = 0.1; exp[25] = 0.2; exp[26] = 0.0; exp[27] = 1.0; exp[30] = 2.134
        check(o, 8, exp)

        // 9) bearing wrap: a target just left of straight-back: err = wrap(pi - 0.01) ~ +3.1316 (raw, unscaled)
        val err = ((PI - 0.01 + PI) % (2 * PI)) - PI
        o = buildGolden(full3, err.toFloat(), 8.3f, false, 5f, 0f, 0f, 1.5f)
        assertEquals(err, o[24].toDouble(), 1e-6); assertEquals(0.83, o[25].toDouble(), 1e-6)

        // 10) body velocity passthrough (forward+, right+): obs[28]=vx, obs[29]=vy raw m/s
        o = buildGolden(full3, 0f, 1f, true, 0f, 1.34f, -0.98f, 2.5f)
        assertEquals(1.34f, o[28], 0f); assertEquals(-0.98f, o[29], 0f); assertEquals(2.5f, o[30], 0f); assertEquals(1f, o[26], 0f); assertEquals(0f, o[27], 0f)

        // 11) all-bin contact ring (every bin 0.3 m -> every prox 0.9) + walker centre
        val ring = DoubleArray(24) { 0.3 }
        o = buildGolden(ring, 0f, 0.3f, true, 0f, 0f, 0f, 0.8f)
        for (i in 0 until 24) assertEquals(0.9f, o[i], 1e-6f)
        assertEquals(0.9f, o[0], 1e-6f)

        // 12) realistic follow state: one near bin + walker mid-right at 4 m, cruising
        c = full3.copyOf(); putBin(c, Math.toRadians(30.0), 1.05)
        o = buildGolden(c, Math.toRadians(30.0).toFloat(), 4.0f, true, 0.25f, 0.62f, 0f, 2.134f)
        exp = DoubleArray(31); exp[2] = 1 - 1.05 / 3.0; exp[24] = Math.toRadians(30.0); exp[25] = 0.4; exp[26] = 1.0; exp[27] = 0.025; exp[28] = 0.62; exp[30] = 2.134
        check(o, 12, exp)
    }

    /** Independent OccMap sanity at the same time: proximity via the real map matches the golden transform. */
    @Test
    fun proximityViaOccMapMatchesGolden() {
        val occ = OccMap()
        val now = 1_000_000L
        // 2 m north, 1 m east: rel to nose (facing north) = atan2(1,2)=0.4636 rad = 26.57 deg -> bin round(26.57/15)=2
        occ.addCloud(listOf(OccPoint(2f, 1f, 1f, now)))
        val prox = occ.polarProximity(0f, 0f, 0.0)
        val rel = atan2(1.0, 2.0); val bin = Math.rint(rel / (2 * PI / 24)).toInt() % 24
        assertEquals(2, bin)
        assertEquals((1.0 - 2.2360680 / 3.0).toFloat(), prox[bin], 1e-5f)   // dist = hypot(2,1)=2.23607
        assertEquals(0f, prox[0], 0f)
        // sanity on hypot: hypot(2f,1f)
        assertEquals(2.2360680, hypot(2f, 1f).toDouble(), 1e-6)
        assertEquals(26.565, Math.toDegrees(rel), 0.01)
    }

    private fun check(o: FloatArray, id: Int, exp: DoubleArray) {
        for (i in 0 until 31) assertEquals("case $id dim $i", exp[i].toFloat(), o[i], 1e-6f)
    }
}
