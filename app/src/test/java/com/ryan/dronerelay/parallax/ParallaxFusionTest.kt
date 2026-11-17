package com.ryan.dronerelay.parallax

import com.ryan.dronerelay.pilot.map.CameraRays
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.MemoryGrid
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.floor

/**
 * PARALLAX-2 step 6 wall: grid fusion (parallax points -> rolling memory grid)
 * + frame scale correction (parallax pairs -> new scaled DepthFrame) + the
 * ground-plane (ultrasonic) scale path.
 *
 * Fusion is asserted through the PUBLIC MemoryGrid surface only (updateCell
 * deltas via a recording grid, queryCell state via the real RollingGrid) —
 * same house rule as the frozen suites: nothing in pilot/map is touched.
 */
class ParallaxFusionTest {

    private val cfg = GridConfig()
    private val fusion = ParallaxFusion()

    // ------------------------------------------------------------------ helpers

    /** Records every updateCell call so free/hit deltas and ordering are visible. */
    private class RecordingGrid(override val cfg: GridConfig = GridConfig()) : MemoryGrid {
        val calls = ArrayList<Pair<Long, Float>>()
        var lastNowMs = -1L
        override fun updateCell(key: Long, delta: Float, nowMs: Long) { calls.add(key to delta); lastNowMs = nowMs }
        override fun queryCell(key: Long, nowMs: Long): CellState = CellState.UNKNOWN
        override fun update(pose: GridPose, depth: DepthFrame) {}
        override fun query(north: Float, east: Float, down: Float, nowMs: Long): CellState = CellState.UNKNOWN
        override fun prune(pose: GridPose): Int = 0
        override fun occupiedCount(nowMs: Long): Int = 0
        override fun toPly(path: String, nowMs: Long) {}
    }

    /** Ultrasonic stub — pure math here, the DJI adapter lives upstream of this package. */
    private class Us(override val heightM: Double?, override val isBeingUsed: Boolean) : UltrasonicSource

    private fun pt(u: Double, v: Double, dist: Double, conf: Double = 1.0) =
        ParallaxPoint(u, v, dist, conf, bandOf(dist))

    private fun frameOf(
        w: Int = 1280, h: Int = 720,
        fx: Float = 1108f, fy: Float = 1108f, cx: Float = 640f, cy: Float = 360f,
        fill: Float = 2f, conf: FloatArray? = null,
    ) = DepthFrame(0L, w, h, fx, fy, cx, cy, FloatArray(w * h) { fill }, conf)

    private fun pose(yawDeg: Float = 0f, pitchDeg: Float = 0f, tMs: Long = 0L,
                     n: Float = 0f, e: Float = 0f, d: Float = 0f) =
        GridPose(tMs, n, e, d, yawDeg, pitchDeg)

    /** A confident forward-pointing cloud of n points at `dist` (pixel = optical centre). */
    private fun forwardPoints(n: Int, dist: Double, conf: Double = 1.0): List<ParallaxPoint> =
        List(n) { pt(640.0, 360.0, dist, conf) }

    // ------------------------------------------------------- ray ingestion

    /** A confident point at 5 m dead-ahead: FREE (cfg.lFree) along the ray, the end
     *  cell gets 1.5 * cfg.lHit (OctoMap clamps to lMax in updateCell), nowMs = pose.tMs. */
    @Test
    fun ingestHitCellOccupiedFreeBefore() {
        val rec = RecordingGrid(cfg)
        val pose = pose(tMs = 1000L)
        val n = fusion.ingestRays(rec, pose, frameOf(), listOf(pt(640.0, 360.0, 5.0)))
        assertEquals("one point ingested", 1, n)
        assertEquals("nowMs must be the pose clock", 1000L, rec.lastNowMs)

        val hitKey = VoxelKeys.keyOf(cfg, 5f, 0f, 0f)
        val hits = rec.calls.filter { it.first == hitKey }
        assertEquals("exactly one hit delta on the end cell", 1, hits.size)
        assertEquals("end-cell delta = 1.5 * lHit", cfg.lHit * 1.5f, hits[0].second, 1e-6f)

        for (i in 0 until 20) { // cells [0, 5) m along north: every one freed, once
            val free = rec.calls.filter { it.first == VoxelKeys.keyOf(cfg, i * 0.25f, 0f, 0f) }
            assertEquals("cell $i on the ray touched once", 1, free.size)
            assertEquals("cell $i freed", cfg.lFree, free[0].second, 1e-6f)
        }
        assertTrue("no cell beyond the hit touched",
            rec.calls.none { it.first == VoxelKeys.keyOf(cfg, 5.25f, 0f, 0f) })

        // Same thing through the real store's state machine.
        val grid = RollingGrid(cfg)
        fusion.ingestRays(grid, pose, frameOf(), listOf(pt(640.0, 360.0, 5.0)))
        assertEquals(CellState.OCCUPIED, grid.queryCell(VoxelKeys.keyOf(cfg, 5f, 0f, 0f), 1000L))
        assertEquals(CellState.FREE, grid.queryCell(VoxelKeys.keyOf(cfg, 2f, 0f, 0f), 1000L))
        assertEquals(CellState.UNKNOWN, grid.queryCell(VoxelKeys.keyOf(cfg, 6f, 0f, 0f), 1000L))
    }

    /** FOE + yaw-only rejection upstream lands as confidence ~0: at 0.05 or below
     *  the point must insert NOTHING at all (the frozen estimator rule). */
    @Test
    fun ingestLowConfidenceSkipped() {
        val rec = RecordingGrid(cfg)
        assertEquals(0, fusion.ingestRays(rec, pose(), frameOf(),
            listOf(pt(640.0, 360.0, 5.0, conf = 0.05))))
        assertEquals("conf 0.05 is skipped", 0, rec.calls.size)
        assertEquals(1, fusion.ingestRays(rec, pose(), frameOf(),
            listOf(pt(640.0, 360.0, 5.0, conf = 0.06))))
        assertTrue("conf 0.06 passes the gate", rec.calls.isNotEmpty())
    }

    /** Beyond the ray cap the walk would leave the ring evidence window: skip. */
    @Test
    fun ingestBeyondMaxRaySkipped() {
        val rec = RecordingGrid(cfg)
        assertEquals(0, fusion.ingestRays(rec, pose(), frameOf(),
            listOf(pt(640.0, 360.0, (cfg.maxRayM + 0.01f).toDouble()))))
        assertEquals(1, fusion.ingestRays(rec, pose(), frameOf(),
            listOf(pt(640.0, 360.0, cfg.maxRayM.toDouble()))))
    }

    /** Camera basis copy must honour yaw: the same point at 90 deg hits east, not north. */
    @Test
    fun ingestYawedPoseRaysEast() {
        val grid = RollingGrid(cfg)
        fusion.ingestRays(grid, pose(yawDeg = 90f), frameOf(), listOf(pt(640.0, 360.0, 5.0)))
        assertEquals(CellState.OCCUPIED, grid.queryCell(VoxelKeys.keyOf(cfg, 0f, 5f, 0f), 0L))
        assertEquals(CellState.UNKNOWN, grid.queryCell(VoxelKeys.keyOf(cfg, 5f, 0f, 0f), 0L))
    }

    /** Negative camPitchDeg = looking down (MAP-1 convention): a straight-down
     *  camera at 5 m marks the cell 5 m BELOW the pose. */
    @Test
    fun ingestPitchedPoseRaysDown() {
        val grid = RollingGrid(cfg)
        fusion.ingestRays(grid, pose(pitchDeg = -90f), frameOf(), listOf(pt(640.0, 360.0, 5.0)))
        assertEquals(CellState.OCCUPIED, grid.queryCell(VoxelKeys.keyOf(cfg, 0f, 0f, 5f), 0L))
        assertEquals(CellState.UNKNOWN, grid.queryCell(VoxelKeys.keyOf(cfg, 5f, 0f, 0f), 0L))
    }

    @Test
    fun ingestInvalidPoseInsertsNothing() {
        val rec = RecordingGrid(cfg)
        val bad = GridPose(0L, Float.NaN, 0f, 0f, 0f, 0f)
        assertEquals(0, fusion.ingestRays(rec, bad, frameOf(), forwardPoints(3, 5.0)))
        assertEquals(0, rec.calls.size)
    }

    // ------------------------------------------------------- scale pairs / frame

    /** pred is sampled at the point's own pixel: frame[1,2] = 3.0, everything else junk. */
    @Test
    fun scalePairsSamplePointPixel() {
        val frame = DepthFrame(0L, 4, 4, 100f, 100f, 2f, 2f, FloatArray(16) { 100f })
        frame.meters[1 * 4 + 2] = 3.0f
        val pairs = fusion.scalePairsFor(frame, List(10) { pt(2.5, 1.5, 3.51) })
        assertEquals(10, pairs.size)
        assertEquals("pred from pixel (row1,col2)", 3.0, pairs[0].predDepthM, 1e-6)
        assertEquals(3.51, pairs[0].parallaxDepthM, 1e-9)
        assertEquals(1.0, pairs[0].confidence, 1e-9)
        val r = DepthScalerV2().robustScale(pairs)
        assertNotNull(r.scale)
        assertEquals(1.17, r.scale!!, 1e-6)
    }

    /** Scale applied = NEW DepthFrame (input never mutated); null scale = same frame back. */
    @Test
    fun applyScaleBuildsNewFrameAndNeverMutates() {
        val frame = frameOf()
        val out = fusion.correctedFrame(frame, ScaleResult(1.17, 10))
        assertSame("input meters array untouched", frame.meters, frame.meters)
        assertEquals(2f, frame.meters[0], 0f)
        assertTrue("must be a new frame", out !== frame)
        assertEquals(2.34f, out.meters[0], 1e-5f)
        assertEquals("intrinsics carried", frame.fx, out.fx, 0f)
        assertEquals("clock carried", frame.tMs, out.tMs)
    }

    @Test
    fun applyScaleNullReturnsOriginalFrame() {
        val frame = frameOf()
        assertSame(frame, fusion.correctedFrame(frame, ScaleResult(null, 3)))
    }

    /** End-to-end: 12 confident pairs (pred 2.0, parallax 2.34) rescale the frame to
     *  1.17 and the point still walks its ray into the grid. */
    @Test
    fun fuseScalesFrameAndIngestsPoints() {
        val frame = frameOf()
        val rec = RecordingGrid(cfg)
        val res = fusion.fuse(rec, pose(), frame, forwardPoints(12, 2.34))
        assertNotNull(res.scale.scale)
        assertEquals(1.17, res.scale.scale!!, 1e-5)
        assertEquals(12, res.scale.nUsed)
        assertTrue("scaled frame is a new object", res.frame !== frame)
        assertEquals(2.34f, res.frame.meters[0], 1e-5f)
        assertEquals(2f, frame.meters[0], 0f)
        assertEquals(12, res.pointsIngested)
        assertEquals("all 12 walked the ray; hit delta only on the end cell",
            12, rec.calls.count { it.first == VoxelKeys.keyOf(cfg, 2.25f, 0f, 0f) && it.second > 0 })
        assertEquals("start cell freed once per point",
            12, rec.calls.count { it.first == VoxelKeys.keyOf(cfg, 0f, 0f, 0f) && it.second < 0 })
    }

    /** Fewer than the 8 confident pairs DepthScalerV2 demands: flag, do not scale. */
    @Test
    fun fuseFlaggedUnscaledKeepsFrame() {
        val frame = frameOf()
        val res = fusion.fuse(RecordingGrid(cfg), pose(), frame, forwardPoints(5, 2.34))
        assertNull(res.scale.scale)
        assertEquals(5, res.scale.nUsed)
        assertSame("flagged unscaled frame passes through", frame, res.frame)
        assertEquals(5, res.pointsIngested)
    }

    // ------------------------------------------------------- ground plane (step 6)

    /** Valid only while the altimeter is being used with a sane height. */
    @Test
    fun groundRequiresActiveReading() {
        val gps = GroundPlaneScaler(cfg)
        assertFalse(gps.usable(Us(null, true)))
        assertFalse(gps.usable(Us(2.0, false)))
        assertFalse(gps.usable(Us(0.05, true)))
        assertFalse(gps.usable(Us(5.5, true)))
        assertTrue(gps.usable(Us(2.0, true)))
        val p = gps.scalePairs(pose(pitchDeg = -45f), frameOf(), Us(2.0, false))
        assertTrue(p.isEmpty())
    }

    /** Slant ground range along a ray that dips by a = asin(dz) is h / sin(a) = h / dz —
     *  the scaler must see exactly that geometry and DepthScalerV2 must recover the truth. */
    @Test
    fun groundPairsUseUltrasonicHeight() {
        val h = 2.0
        val pose = pose(pitchDeg = -45f)
        val frame = frameOf()
        val dirs = CameraRays.directions(pose, frame, cfg)
        var expected = 0
        for (ri in 0 until cfg.raysY) {
            val row = CameraRays.pixelOf(ri, cfg.raysY, frame.height)
            for (ci in 0 until cfg.raysX) {
                val col = CameraRays.pixelOf(ci, cfg.raysX, frame.width)
                val dd = dirs[3 * (ri * cfg.raysX + ci) + 2].toDouble()
                if (dd < 0.25) continue // the scaler's flat-ray cutoff (asserted below)
                frame.meters[row * frame.width + col] = (h / dd / 1.17).toFloat()
                expected++
            }
        }
        assertTrue("ground geometry gives plenty of rays", expected >= 8)
        val gps = GroundPlaneScaler(cfg)
        val pairs = gps.scalePairs(pose, frame, Us(h, true))
        assertEquals("one pair per usable downward ray", expected, pairs.size)
        for (p in pairs) {
            assertTrue("slant ground range h/dz in [h, h/0.25]",
                p.parallaxDepthM >= h - 1e-9 && p.parallaxDepthM <= h / 0.25 + 1e-6)
            assertEquals("ground pairs are full-confidence", 1.0, p.confidence, 0.0)
        }
        val r = gps.robustScale(pose, frame, Us(h, true))
        assertNotNull(r.scale)
        assertEquals(1.17, r.scale!!, 1e-5)
    }

    /** A near-horizontal camera must yield FEWER ground pairs than rays sampled
     *  (rays at/above the horizon carry no ground truth), and pixels below the
     *  confidence gate insert nothing. */
    @Test
    fun groundPairsSkipFlatAndUntrustedPixels() {
        val pose = pose(pitchDeg = -15f) // horizon cuts through the frame
        val frame = frameOf()
        val gps = GroundPlaneScaler(cfg)
        val pairs = gps.scalePairs(pose, frame, Us(1.5, true))
        assertTrue("some downward rays remain", pairs.isNotEmpty())
        assertTrue("flat rays dropped", pairs.size < cfg.raysX * cfg.raysY)
        for (p in pairs) assertTrue(p.parallaxDepthM <= 1.5 / 0.25 + 1e-6)

        val untrusted = frameOf(conf = FloatArray(1280 * 720) { 0f })
        assertEquals(0, gps.scalePairs(pose, untrusted, Us(1.5, true)).size)
    }

    /** Altimeter band 0.1 .. 5.0 m inclusive; outside it (or off) -> flagged unscaled. */
    @Test
    fun groundRejectsHeightOutsideBand() {
        val gps = GroundPlaneScaler(cfg)
        val pose = pose(pitchDeg = -45f)
        val frame = frameOf()
        for (bad in listOf(0.09, 5.01, 0.0, -1.0)) {
            val r = gps.robustScale(pose, frame, Us(bad, true))
            assertNull("height $bad must flag unscaled", r.scale)
            assertEquals(0, r.nUsed)
        }
        assertNotNull(gps.robustScale(pose, frameOf(fill = 1f), Us(0.1, true)).scale)
        assertNotNull(gps.robustScale(pose, frameOf(fill = 1f), Us(5.0, true)).scale)
    }
}
