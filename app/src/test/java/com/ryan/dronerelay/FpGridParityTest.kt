package com.ryan.dronerelay

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random

/**
 * FOLD7-PERF parity: the allocation-free grid path (toMetricInto / remapMetricInto /
 * backprojectOffsetInto / OccMap.addCloudFlat / integrateRaysFlat / snapshotOccupiedInto) must produce
 * BIT-IDENTICAL results to the original public functions (toMetric / remapMetric / backproject + offset /
 * addCloud / integrateRays / snapshotOccupied) on the same deterministic seeded depth flats and telemetry.
 *
 * Two fresh pipelines (reference = old public functions, exactly as the pre-FOLD7-PERF mapper body did;
 * optimized = the new Into/flat path) run 60 frames of 448x252 seeded pseudo-random disparity with NaN
 * holes, plausible lo/hi and ground-plane-feasible telemetry (agl 2.0, gimbal -5 deg -> calibrated path),
 * then the OccMap polarProximity, voxel snapshots/occupiedCount and calibrator outputs are compared per frame.
 */
class FpGridParityTest {

    private val W = 448
    private val H = 252

    /** Deterministic seeded relative-disparity flat with NaN holes (larger = closer, DA-V2 convention). */
    private fun seededFlat(rnd: Random, bias: Float): FloatArray =
        FloatArray(W * H) {
            when {
                rnd.nextDouble() < 0.02f -> Float.NaN
                else -> (rnd.nextFloat() * 0.6f + bias).coerceIn(0f, 1f)
            }
        }

    /** The PRE-FOLD7-PERF mapper body, reproduced literally on the original public functions. */
    private fun referenceFrame(
        occ: OccMap, vox: RollingVoxelMap, cal: MetricDepthCalibrator,
        flat: FloatArray, lo: Float, hi: Float, tMs: Long,
        gimbalDeg: Double, headingDeg: Double, aglM: Double, posN: Float, posE: Float,
    ) {
        val nearM = MetricDepthCalibrator.MIN_M
        val farM = MetricDepthCalibrator.MAX_M
        val metric = cal.toMetric(flat, W, H, lo, hi, gimbalDeg, aglM)
        val pts = DepthCloudMath.backproject(metric, W, H, gimbalDeg.toFloat(), headingDeg, aglM, tMs, nearM = nearM, farM = farM)
        val zLo = if (aglM >= 1.2) 0.75 else -0.5
        val zHi = aglM + 1.5
        val worldPts = DepthCloudMath.offset(pts.filter { it.upM >= zLo && it.upM <= zHi }, posN, posE)
        occ.addCloud(worldPts)
        vox.integrateRays(posN, posE, aglM.toFloat(), worldPts)
    }

    /** The FOLD7-PERF mapper body on the new Into/flat primitives (same math, scratch buffers). */
    private fun optimizedFrame(
        occ: OccMap, vox: RollingVoxelMap, cal: MetricDepthCalibrator,
        metric: FloatArray, bpScratch: FloatArray, bpCount: IntArray,
        flat: FloatArray, lo: Float, hi: Float, tMs: Long,
        gimbalDeg: Double, headingDeg: Double, aglM: Double, posN: Float, posE: Float,
    ): Int {
        val nearM = MetricDepthCalibrator.MIN_M
        val farM = MetricDepthCalibrator.MAX_M
        cal.toMetricInto(metric, flat, W, H, lo, hi, gimbalDeg, aglM)
        val zLo = if (aglM >= 1.2) 0.75 else -0.5
        val zHi = aglM + 1.5
        val buf = DepthCloudMath.backprojectOffsetInto(
            bpScratch, bpCount, metric, W, H, gimbalDeg.toFloat(), headingDeg, aglM,
            posN, posE, zLo.toDouble(), zHi.toDouble(), nearM = nearM, farM = farM)
        val n = bpCount[0]
        occ.addCloudFlat(buf, n, tMs)
        vox.integrateRaysFlat(posN, posE, aglM.toFloat(), buf, n)
        return n
    }

    @Test
    fun sixtyFramesEndToEndParityCalibrated() {
        val rnd = Random(0x60FE)
        val occRef = OccMap(); val voxRef = RollingVoxelMap(); val calRef = MetricDepthCalibrator()
        val occOpt = OccMap(); val voxOpt = RollingVoxelMap(); val calOpt = MetricDepthCalibrator()
        val metric = FloatArray(W * H)
        var bpScratch = FloatArray(2048)
        val bpCount = IntArray(1)
        val snapBuf = FloatArray(600 * 3)

        for (f in 0 until 60) {
            val flat = seededFlat(rnd, 0.3f + 0.005f * f)
            val lo = 0.02f + 0.001f * (f % 5)
            val hi = 0.92f + 0.01f * (f % 3)
            val tMs = 1_000L + f * 250L
            val gimbal = -5.0 + 0.1 * (f % 7)
            val heading = (f * 3.0) % 360.0
            val agl = 2.0
            val posN = 0.05f * f; val posE = -0.03f * f

            referenceFrame(occRef, voxRef, calRef, flat, lo, hi, tMs, gimbal, heading, agl, posN, posE)
            val n = optimizedFrame(occOpt, voxOpt, calOpt, metric, bpScratch, bpCount, flat, lo, hi, tMs, gimbal, heading, agl, posN, posE)
            assertTrue("some points survive the z-band filter (frame $f)", n > 0)

            // calibrator state identical (ground-plane-feasible: agl 2.0, gimbal ~-5 -> calibrated)
            assertEquals(calRef.lastCalibrated, calOpt.lastCalibrated)
            assertEquals(java.lang.Float.floatToIntBits(calRef.scaleA), java.lang.Float.floatToIntBits(calOpt.scaleA))
            assertEquals(java.lang.Float.floatToIntBits(calRef.shiftB), java.lang.Float.floatToIntBits(calOpt.shiftB))
            if (f == 0) assertTrue("agl 2.0 / gimbal -5 must take the CALIBRATED path", calRef.lastCalibrated)

            // OccMap: identical count + identical polarProximity (exact bits)
            assertEquals(occRef.pointCount, occOpt.pointCount)
            val yawRad = Math.toRadians(heading)
            assertArrayEquals(occRef.polarProximity(posN, posE, yawRad), occOpt.polarProximity(posN, posE, yawRad), 0f)
            assertEquals(occRef.rayClear(posN, posE, yawRad), occOpt.rayClear(posN, posE, yawRad), 0.0)

            // RollingVoxelMap: identical occupancy + identical snapshot arrays (exact bits)
            assertEquals(voxRef.occupiedCount, voxOpt.occupiedCount)
            val snapRef = voxRef.snapshotOccupied(600)
            val nSnap = voxOpt.snapshotOccupiedInto(snapBuf, 600)
            assertArrayEquals(snapRef, snapBuf.copyOf(nSnap), 0f)
        }
    }

    @Test
    fun toMetricParityCalibratedAndFallback() {
        val rnd = Random(0xC0)
        for (agl in doubleArrayOf(2.0, 0.5)) {          // calibrated and cold-start fallback paths
            val calRef = MetricDepthCalibrator(); val calOpt = MetricDepthCalibrator()
            val optBuf = FloatArray(W * H)
            for (f in 0 until 8) {
                val flat = seededFlat(rnd, if (agl > 1.0) 0.35f else 0.6f)
                val lo = 0.02f; val hi = 0.95f
                val ref = calRef.toMetric(flat, W, H, lo, hi, -5.0, agl)
                val got = calOpt.toMetricInto(optBuf, flat, W, H, lo, hi, -5.0, agl)
                assertSame(optBuf, got)                  // Into variant writes (and returns) the caller buffer
                assertArrayEquals(ref, got, 0f)
                assertEquals(calRef.lastCalibrated, calOpt.lastCalibrated)
                assertEquals(calRef.lastGroundSamples, calOpt.lastGroundSamples)
            }
        }
    }

    @Test
    fun remapMetricIntoParityIncludingDegenerateSpan() {
        val rnd = Random(0x5EED)
        val rel = FloatArray(W * H) { if (rnd.nextDouble() < 0.01) Float.NaN else rnd.nextFloat() }
        val buf = FloatArray(rel.size)
        for ((lo, hi) in listOf(Pair(0.02f, 0.95f), Pair(0.5f, 0.5f), Pair(0.9f, 0.1f))) {
            assertArrayEquals(DepthCloudMath.remapMetric(rel, lo, hi), DepthCloudMath.remapMetricInto(buf, rel, lo, hi), 0f)
        }
        // NaN lo/hi (upstream EMA bug shape) must also match the all-farM guard
        assertArrayEquals(
            DepthCloudMath.remapMetric(rel, Float.NaN, 0.9f, nearM = 1.8f, farM = 8f),
            DepthCloudMath.remapMetricInto(buf, rel, Float.NaN, 0.9f, nearM = 1.8f, farM = 8f), 0f)
    }

    @Test
    fun addCloudFlatParityUnderTtlExpiryAndCapacityDrop() {
        val rnd = Random(0xBEEF)
        val occRef = OccMap(ttlMs = 1_000L, capacity = 500)
        val occOpt = OccMap(ttlMs = 1_000L, capacity = 500)
        val xyz = FloatArray(2048 * 3)
        for (b in 0 until 20) {
            val tMs = b * 400L                            // spans several TTL windows -> expiry + capacity churn
            val cnt = 100 + (b % 7) * 50                  // > capacity in aggregate -> drop-oldest exercised
            for (i in 0 until cnt) {
                xyz[i * 3] = rnd.nextFloat() * 10f - 5f
                xyz[i * 3 + 1] = rnd.nextFloat() * 10f - 5f
                xyz[i * 3 + 2] = rnd.nextFloat() * 3f
            }
            val pts = ArrayList<OccPoint>(cnt)
            for (i in 0 until cnt) pts += OccPoint(xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2], tMs)
            occRef.addCloud(pts)
            occOpt.addCloudFlat(xyz, cnt, tMs)
            assertEquals(occRef.pointCount, occOpt.pointCount)
            assertArrayEquals(occRef.polarProximity(0f, 0f, 1.23), occOpt.polarProximity(0f, 0f, 1.23), 0f)
        }
        assertTrue("capacity must actually cap", occOpt.pointCount <= 500)
        assertTrue("TTL must actually expire old batches", occOpt.pointCount < 20 * 100)
    }

    @Test
    fun snapshotOccupiedIntoParityWithStrideSampling() {
        val vox = RollingVoxelMap()
        val hits = ArrayList<OccPoint>(600)
        for (ix in 0 until 15) for (iy in 0 until 10) {   // 150 distinct voxel columns, each hit TWICE -> confirmed (logOdds +6)
            val n = -5f + ix * 0.7f; val e = -4f + iy * 0.7f; val u = 1.0f + ((ix + iy) % 5) * 0.7f
            repeat(2) { hits += OccPoint(n, e, u, 1L) }  // OCC_THR=4 needs >= 2 consistent hits per voxel
        }
        vox.integrateRays(0f, 0f, 2f, hits)
        assertTrue("need > 74 confirmed voxels to exercise stride > 1 at maxPts=37 (got ${vox.occupiedCount})", vox.occupiedCount > 74)
        val buf = FloatArray(600 * 3)
        for (maxPts in intArrayOf(600, 37, 1)) {
            val ref = vox.snapshotOccupied(maxPts)
            val n = vox.snapshotOccupiedInto(buf, maxPts)
            assertArrayEquals(ref, buf.copyOf(n), 0f)
        }
        // empty map: both return nothing
        val empty = RollingVoxelMap()
        assertEquals(0, empty.snapshotOccupiedInto(FloatArray(100), 600))
        assertEquals(0, empty.snapshotOccupied(600).size)
    }

    @Test
    fun mapperStageSinkFiresPerFrameWithConsistentTotals() {
        val rnd = Random(0xF1)
        val occ = OccMap(); val vox = RollingVoxelMap(); val cal = MetricDepthCalibrator()
        val seen = ArrayList<GridStageTimings>()
        val mapper = DepthCloudMapper(
            occ,
            tReference = { Triple(-5.0, 90.0, 2.0) },
            posReference = { Pair(0.5f, -0.5f) },
            voxels = vox, calibrator = cal,
            aglReference = { 2.0 },
            onVoxelSnapshot = { _, _, _, _, _, _ -> },
            depthMsRef = { 111L },
            stageSink = { seen += it },
        )
        for (f in 0 until 5) mapper.onDepthFlat(seededFlat(rnd, 0.35f), W, H, 0.02f, 0.95f, 2_000L + f * 250L)
        assertEquals(5, seen.size)
        for (g in seen) {
            assertEquals(g.totalMs, g.gridMs, 0.0)                       // grid == total on this line
            assertEquals(111.0 + g.totalMs, g.e2eMs, 1e-9)               // e2e == depth + total
            assertTrue(g.occPoints > 0)
            assertEquals(0, g.maskedPx)                                   // no subject estimate -> never masked
            assertTrue(g.calibrated)                                      // agl 2.0 / gimbal -5
        }
        // stageSink=null mapper still works (default param keeps old construction sites source-compatible)
        DepthCloudMapper(occ, tReference = { Triple(-5.0, 90.0, 2.0) }, posReference = { Pair(0f, 0f) })
            .onDepthFlat(seededFlat(rnd, 0.35f), W, H, 0.02f, 0.95f, 3_000L)
    }

    /**
     * FOLD7-PERF review FIX 1: `OccMap.ensureRoom` grew `cap *= 2` starting at ts.size — with a
     * capacity-0 construction ts.size == 0 and 0 * 2 == 0 forever (infinite loop). The guard floors the
     * doubling start at maxOf(ts.size, added, 1). timeout bounds the test so a regression FAILS instead
     * of hanging the suite. capacity-0 semantics: points are accepted transiently, then drop-oldest to
     * capacity leaves the map empty — no crash, no hang, nothing readable.
     */
    @Test(timeout = 10_000)
    fun occMapCapacityZeroEnsureRoomTerminates() {
        val occ = OccMap(ttlMs = 10_000L, capacity = 0)
        occ.addCloud(listOf(OccPoint(1f, 0f, 1f, 100L), OccPoint(2f, 2f, 1f, 100L)))
        assertEquals(0, occ.pointCount)                                  // drop-oldest to capacity 0 empties it
        assertArrayEquals(FloatArray(24), occ.polarProximity(0f, 0f, 0.0), 0f)   // empty map: every bin unseen -> prox 0
        occ.addCloudFlat(floatArrayOf(1f, 0f, 1f, 0f, 1f, 1f), 2, 200L)  // flat path through the same ensureRoom
        assertEquals(0, occ.pointCount)
        // doubling also starts correctly for a positive capacity SMALLER than one batch
        val tiny = OccMap(capacity = 1)
        tiny.addCloud((1..5).map { OccPoint(it.toFloat(), 0f, 1f, it.toLong()) })
        assertEquals(1, tiny.pointCount)
    }

    /**
     * FOLD7-PERF review FIX 2: snapshotOccupied previously allocated min(count, maxPts)*3 and could
     * return zero-padded triples; the current path slices exactly with copyOf. 7 confirmed voxels with
     * maxPts in {2, 3, 5} — 7 is not a multiple of any of them, so stride sampling lands off the
     * allocation boundary. The old public snapshotOccupied in snapshotOccupiedIntoParityWithStrideSampling
     * only proves parity WITH snapshotOccupiedInto (same slicing logic); this pins the ABSOLUTE invariants:
     * exact point count, exact array size, and NO all-zero (0,0,0) triples anywhere.
     */
    @Test
    fun snapshotOccupiedSliceHasNoZeroPaddingWhenCountNotMultipleOfMaxPts() {
        val vox = RollingVoxelMap()
        val hits = ArrayList<OccPoint>()
        val centres = listOf(                       // 7 well-separated voxels (0.8 m apart >> 0.25 m RES),
            Pair(-1.5f, -1.5f), Pair(-1.5f, 0f), Pair(-1.5f, 1.5f), Pair(0f, -1.5f),
            Pair(0f, 1.5f), Pair(1.5f, -1.5f), Pair(1.5f, 0f))   // none collinear with the origin ray
        for ((n, e) in centres) repeat(2) { hits += OccPoint(n, e, 1.0f, 1L) }  // 2 hits -> logOdds 6 >= OCC_THR
        vox.integrateRays(0f, 0f, 2f, hits)
        assertEquals("7 isolated double-hit voxels must confirm exactly", 7, vox.occupiedCount)
        // voxel centre the snapshot emits for a 0.25 m cell containing the hit point
        fun centre(c: Float): Float = (Math.floor((c / RollingVoxelMap.RES).toDouble()).toInt() + 0.5f) * RollingVoxelMap.RES
        val expectedTriples = centres.map { (n, e) -> Triple(centre(n), centre(e), centre(1.0f)) }.toHashSet()
        val buf = FloatArray(600 * 3)
        for (maxPts in intArrayOf(2, 3, 5)) {
            val snap = vox.snapshotOccupied(maxPts)
            assertEquals("exact point count, no padded triples (maxPts=$maxPts)", minOf(7, maxPts) * 3, snap.size)
            assertEquals("Into path writes the same count", snap.size, vox.snapshotOccupiedInto(buf, maxPts))
            assertArrayEquals(snap, buf.copyOf(snap.size), 0f)
            for (i in 0 until snap.size / 3) {
                val t = Triple(snap[i * 3], snap[i * 3 + 1], snap[i * 3 + 2])
                assertFalse("trailing (0,0,0) padding at triple $i (maxPts=$maxPts)",
                    t.first == 0f && t.second == 0f && t.third == 0f)
                assertTrue("every emitted triple is a real voxel centre (maxPts=$maxPts)", expectedTriples.contains(t))
            }
        }
    }
}
