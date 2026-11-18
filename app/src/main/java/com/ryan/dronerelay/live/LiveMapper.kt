package com.ryan.dronerelay.live

import com.ryan.dronerelay.parallax.GrayFrame
import com.ryan.dronerelay.parallax.Intrinsics
import com.ryan.dronerelay.parallax.Parallax
import com.ryan.dronerelay.parallax.ParallaxPoint
import com.ryan.dronerelay.parallax.PoseSample
import com.ryan.dronerelay.Telemetry
import com.ryan.dronerelay.pilot.map.CameraRays
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.ports.RobotState
import kotlin.math.hypot

/** Source of metric parallax points (PARALLAX-2 estimator on the phone, a fake in tests). */
fun interface ParallaxProvider { fun points(frames: List<GrayFrame>, poses: List<PoseSample>, intr: Intrinsics): List<ParallaxPoint> }

/**
 * MS-7 seam for source 3: a METRIC-CAPABLE depth model's own claim as (disp_at_pixel, 1/claim_m) pairs (claim 3-8 m, capped per frame
 * by the caller). The deployed phone model is RELATIVE and has no claim -> null on the phone build; the seam is wired and JVM-tested
 * via injection (the replay harness injects MS-0's anchor recipe offline).
 */
fun interface ModelAnchor { fun pairsFor(disp: FloatArray, tMs: Long): List<DispPair>? }

data class LiveConfig(
    val depthW: Int = 448, val depthH: Int = 252,
    val grayW: Int = 320, val grayH: Int = 180,
    val hFovDeg: Double = 73.7,                // M5_DESIGN s4 parity numbers (not calibrated on the real Mini)
    val groundMinSinDip: Float = 0.15f,        // ~8.6 deg below the horizon (GroundPlaneScaler uses 0.25; the lower threshold buys pairs for a level gimbal)
    val groundMaxRangeM: Float = 30f,
    val groundPairsPerFrame: Int = 150,
    val pairWindowMs: Long = 6_000L,
    val parallaxWindowMs: Long = 700L,
    val minGrayFrames: Int = 5,
    val planEveryMs: Long = 500L,
    val snapEveryMs: Long = 2_000L,
    val snapMaxCells: Int = 3_000,
    val takeoffGroundFallback: Boolean = true, // no ultrasonic: assume the ground is at take-off level (flagged in the log)
    val groundScaleMaxGimbalDeg: Float = -15f, // MS-7: ground pairs feed SCALE only at gimbal <= this (TanDepth: height scale fails at shallow pitch); the grid ground filter is NOT gated
    /**
     * MS-7b: the model's OWN metric claim (source "model") must never set scale alone — an agreed set that is exactly ["model"] is
     * treated as uncorroborated and the frame is UNSCALED (sModel still logged, sf line carries "uncorroborated":true). Rationale:
     * MS-0 measured the model's anchor claim at 0.34x/0.19x of true depth and the run-1 replay showed the old adopt-single-source rule
     * passing that ~0.3x bias straight into the map scale (54/90 frames). "ground" and "parallax" are metric physics sources and stay
     * adoptable alone. Set false ONLY to restore the legacy "single active source adopted as-is" rule — reserved for a future D2
     * metric model that has demonstrated independent metric reliability and opts in.
     */
    val modelNeedsCorroboration: Boolean = true,
    val gridCfg: GridConfig = GridConfig.live(),
)

data class StageMs(val scale: Long = 0, val grid: Long = 0, val plan: Long = 0, val total: Long = 0, val depth: Long = 0, val parallax: Long = 0)

data class LiveUpdate(
    val tMs: Long, val stage: StageMs, val fit: AffineFit?, val unscaled: Boolean, val groundPairs: Int, val parallaxPairs: Int,
    val occupied: Int, val groundFiltered: Int, val pending: Int, val groundDown: Float, val groundSource: String,
    val pose: NavSample?, val poseLagMs: Long,
    val scaleDecision: ScaleDecision? = null,
) {
    fun stageJson(): String = """{"k":"st","t":$tMs,"scale":${stage.scale},"grid":${stage.grid},"plan":${stage.plan},"total":${stage.total},"depth":${stage.depth},"parallax":${stage.parallax},""" +
        """"occ":$occupied,"gf":$groundFiltered,"pend":$pending,"gp":$groundPairs,"pp":$parallaxPairs,"unscaled":$unscaled,"gsrc":"$groundSource","gdown":${fmt(groundDown)},""" +
        """"pitch":${fmt(pose?.pitchDeg ?: Float.NaN)},"roll":${fmt(pose?.rollDeg ?: Float.NaN)},"gimbal":${fmt(pose?.gimbalPitchDeg ?: Float.NaN)},"yaw":${fmt(pose?.yawDeg ?: Float.NaN)},"lag":$poseLagMs}"""
    fun scaleJson(): String = """{"k":"ps","t":$tMs,"a":${fmt(fit?.a ?: Float.NaN)},"b":${fmt(fit?.b ?: Float.NaN)},"n":${fit?.n ?: 0},"resid":${fmt(fit?.relResid ?: Float.NaN)},"gp":$groundPairs,"pp":$parallaxPairs,"unscaled":$unscaled,"gsrc":"$groundSource"}"""
}

private fun fmt(x: Float) = if (x.isFinite()) String.format(java.util.Locale.US, "%.3f", x) else "null"

/** Result of one parallax run (for logging). */
data class ParallaxRun(val tMs: Long, val points: Int, val pairs: Int, val ms: Long)

class WorldSnapshot(
    val tMs: Long, val aircraft: NavSample?, val cells: FloatArray,      // n,e,d centres (metres, NED, speckle-filtered occupied), 3 floats per cell
    val decision: ShadowDecision?, val fit: AffineFit?, val update: LiveUpdate?, val parallax: ParallaxRun?, val groundDown: Float,
)

/**
 * INT-1 live 3-D mapper (pure Kotlin; the Android glue only feeds it): disparity frame -> metric depth (affine fit from ground + parallax
 * pairs) -> RollingGrid with the live config (40 m reach, persistence, ground + speckle filters) -> shadow planner. Records nothing itself:
 * it returns log lines for the REC-1 file. Thread model: [onDisparity] on the depth/worker thread, [parallaxStep] on its own thread, the
 * rest from anywhere; one lock guards the shared state.
 */
class LiveMapper(
    val cfg: LiveConfig = LiveConfig(),
    val history: PoseHistory = PoseHistory(),
    private val parallax: ParallaxProvider = ParallaxProvider { f, p, i -> Parallax.estimator().estimate(f, p, i) },
    private val nanos: () -> Long = System::nanoTime,
    private val modelAnchor: ModelAnchor? = null,
) {
    val grid = RollingGrid(cfg.gridCfg)
    val tracker = ScaleTracker()
    val shadow = ShadowPlanner(grid)
    private val lock = Any()

    // depth intrinsics at full depth size and at ray resolution
    private val fx = (cfg.depthW / 2.0 / Math.tan(Math.toRadians(cfg.hFovDeg / 2))).toFloat()
    private val fy = fx; private val cx = cfg.depthW / 2f; private val cy = cfg.depthH / 2f
    private val rx = cfg.gridCfg.raysX; private val ry = cfg.gridCfg.raysY
    private val rayFrameGeom = DepthFrame(0L, rx, ry, fx * rx / cfg.depthW, fy * ry / cfg.depthH, cx * rx / cfg.depthW, cy * ry / cfg.depthH, FloatArray(rx * ry))

    private class TimedPairs(val tMs: Long, val pairs: List<DispPair>, val src: String)
    private val pairBuf = ArrayList<TimedPairs>()
    private class Snap(val tMs: Long, val disp: FloatArray, var done: Boolean = false)
    private val snaps = ArrayList<Snap>()
    private val gray = ArrayDeque<GrayFrame>()
    private var lastPlanMs = Long.MIN_VALUE / 2; private var lastSnapMs = Long.MIN_VALUE / 2   // /2: tMs - MIN_VALUE would overflow
    @Volatile var lastDecision: ShadowDecision? = null; private set
    @Volatile var lastUpdate: LiveUpdate? = null; private set
    @Volatile var lastParallax: ParallaxRun? = null; private set
    @Volatile var lastDepthMs = 0L
    var framesIn = 0; private set
    var framesMapped = 0; private set
    var framesUnscaled = 0; private set
    var framesNoPose = 0; private set

    fun onTelemetry(t: Telemetry) { history.add(t) }

    /** A downscaled grey frame (BT.601 luma, row-major, cfg.grayW x cfg.grayH) stamped at its ARRIVAL time. */
    fun onGray(tMs: Long, luma: ByteArray) = synchronized(lock) {
        gray.addLast(GrayFrame(tMs / 1000.0, cfg.grayW, cfg.grayH, luma))
        while (gray.size > 60 || (gray.isNotEmpty() && tMs - (gray.first().tSec * 1000).toLong() > 4000)) gray.removeFirst()
    }

    /** Result of one disparity frame: null if it could not be used at all (no pose). [disp] must be a private copy (retained for parallax). */
    fun onDisparity(disp: FloatArray, tMs: Long): Pair<LiveUpdate, List<String>>? = synchronized(lock) {
        val t0 = nanos()
        framesIn++
        val pose = history.gridPoseForFrame(tMs)
        val nav = history.at(tMs - history.videoLagMs)
        if (pose == null || nav == null) { framesNoPose++; return null }
        // ---- ground height: ultrasonic when it is in use, else (flagged) take-off level
        val us = nav.ultrasonicM
        pairBuf.removeAll { tMs - it.tMs > cfg.pairWindowMs }
        val pp = pairBuf.filter { it.src == ScaleFuse.PARALLAX }.sumOf { it.pairs.size }
        val usOk = nav.ultrasonicUsed && us.isFinite() && us in US_MIN..US_MAX
        // height above ground for the ground pairs + the ground filter: ultrasonic when in use; otherwise (flagged, only when parallax has
        // not given scale pairs) the height above take-off, i.e. "the ground is flat at take-off level"
        val takeoffOk = !usOk && cfg.takeoffGroundFallback && nav.altM in 1f..12f
        val hag = if (usOk) us else if (takeoffOk && pp < 10) nav.altM else Float.NaN
        val groundDown: Float; val gsrc: String
        if (usOk) { groundDown = pose.down + us; gsrc = "ultrasonic" }
        else if (takeoffOk) { groundDown = 0f; gsrc = "takeoff" }
        else { groundDown = Float.NaN; gsrc = "none" }
        // ---- scale (MS-7 shadow fuse: per-source fits -> median + 15 % agreement gate -> pooled refit of the agreed sources only; MS-7b: a model-only agreement is uncorroborated)
        val ts0 = nanos()
        var gp = 0
        if (hag.isFinite()) {
            val g = groundPairs(pose, hag, disp); gp = g.size
            // ground feeds SCALE only at a steep-enough gimbal (TanDepth: a height scale is worthless at a shallow pitch); the grid ground filter above is unchanged
            if (g.isNotEmpty() && nav.gimbalPitchDeg <= cfg.groundScaleMaxGimbalDeg) pairBuf += TimedPairs(tMs, g, ScaleFuse.GROUND)
        }
        val anchor = modelAnchor
        if (anchor != null) {
            val mp = runCatching { anchor.pairsFor(disp, tMs) }.getOrNull()?.take(MODEL_PAIRS_CAP) ?: emptyList()
            if (mp.isNotEmpty()) pairBuf += TimedPairs(tMs, mp, ScaleFuse.MODEL)
        }
        val dRef = ScaleFuse.dRef(disp)
        fun pairsOf(src: String) = pairBuf.filter { it.src == src }.flatMap { it.pairs }
        val gBuf = pairsOf(ScaleFuse.GROUND); val pBuf = pairsOf(ScaleFuse.PARALLAX); val mBuf = pairsOf(ScaleFuse.MODEL)
        val sources = listOf(SourceFit(ScaleFuse.GROUND, AffineDepth.fit(gBuf, tMs), gBuf.size),
            SourceFit(ScaleFuse.PARALLAX, AffineDepth.fit(pBuf, tMs), pBuf.size),
            SourceFit(ScaleFuse.MODEL, AffineDepth.fit(mBuf, tMs), mBuf.size))
        var fusedFit: AffineFit? = null
        val decision = ScaleFuse.fuse(sources, dRef, tMs, cfg.modelNeedsCorroboration) { agreed ->
            fusedFit = AffineDepth.fit(pairBuf.filter { it.src in agreed }.flatMap { it.pairs }, tMs); fusedFit }
        val fit = tracker.update(fusedFit, tMs)
        val scaleMs = (nanos() - ts0) / 1_000_000
        if (snaps.isEmpty() || tMs - snaps.last().tMs >= 150) { snaps += Snap(tMs, disp); while (snaps.size > 12) snaps.removeAt(0) }
        if (fit == null) {
            framesUnscaled++
            val u = LiveUpdate(tMs, StageMs(scaleMs, 0, 0, (nanos() - t0) / 1_000_000, lastDepthMs, lastParallax?.ms ?: 0), null, true, gp, pp, grid.occupiedCount(tMs), 0, 0, groundDown, gsrc, nav, history.videoLagMs, decision)
            lastUpdate = u; return u to listOf(u.stageJson(), u.scaleJson(), decision.json())
        }
        // ---- metric depth at ray resolution -> grid
        val frame = metricRayFrame(tMs, disp, fit)
        val tg0 = nanos()
        grid.setGroundDown(groundDown)
        grid.update(pose, frame)
        val gridMs = (nanos() - tg0) / 1_000_000
        framesMapped++
        // ---- shadow planner (<= every planEveryMs)
        var planMs = 0L
        val lines = ArrayList<String>(4)
        if (tMs - lastPlanMs >= cfg.planEveryMs) {
            lastPlanMs = tMs
            val tp0 = nanos()
            val rs = RobotState(tMs, nav.north, nav.east, nav.down, nav.velN, nav.velE, nav.velD, nav.yawDeg)
            val d = runCatching { shadow.step(rs, tMs) }.getOrNull()
            planMs = (nanos() - tp0) / 1_000_000
            if (d != null) { lastDecision = d; lines += d.toJson() }
        }
        val u = LiveUpdate(tMs, StageMs(scaleMs, gridMs, planMs, (nanos() - t0) / 1_000_000, lastDepthMs, lastParallax?.ms ?: 0), fit, false, gp, pp, grid.occupiedCount(tMs), grid.lastGroundFiltered, grid.lastPending, groundDown, gsrc, nav, history.videoLagMs, decision)
        lastUpdate = u
        lines += u.stageJson(); lines += u.scaleJson(); lines += decision.json()
        if (tMs - lastSnapMs >= cfg.snapEveryMs) { lastSnapMs = tMs; lines += gridSnapshotJson(tMs, nav) }
        return u to lines
    }

    /** Sampled planar depth -> slant range at ray resolution; the grid wants range along the ray (MAP1_REAL_20261117). */
    internal fun metricRayFrame(tMs: Long, disp: FloatArray, fit: AffineFit): DepthFrame {
        val m = FloatArray(rx * ry)
        for (ri in 0 until ry) {
            val row = CameraRays.pixelOf(ri, ry, cfg.depthH); val v = (row + 0.5f - cy) / fy
            for (ci in 0 until rx) {
                val col = CameraRays.pixelOf(ci, rx, cfg.depthW); val u = (col + 0.5f - cx) / fx
                val z = fit.zOf(disp[row * cfg.depthW + col])
                m[ri * rx + ci] = if (z.isFinite()) z * AffineDepth.slantFactor(u, v) else Float.POSITIVE_INFINITY
            }
        }
        return DepthFrame(tMs, rx, ry, rayFrameGeom.fx, rayFrameGeom.fy, rayFrameGeom.cx, rayFrameGeom.cy, m)
    }

    /** Ground pairs: rays that dip >= ~8.6 deg meet flat ground at slant range hag / sin(dip); pair the model output there with the true 1/z. */
    internal fun groundPairs(pose: GridPose, hag: Float, disp: FloatArray): List<DispPair> {
        if (!pose.valid) return emptyList()
        val cols = 40; val rows = 24
        val g = GridConfig(raysX = cols, raysY = rows)
        val geom = DepthFrame(0L, cols, rows, fx * cols / cfg.depthW, fy * rows / cfg.depthH, cx * cols / cfg.depthW, cy * rows / cfg.depthH, FloatArray(cols * rows))
        val dirs = CameraRays.directions(pose, geom, g)
        val out = ArrayList<DispPair>()
        for (ri in 0 until rows) {
            val row = CameraRays.pixelOf(ri, rows, cfg.depthH); val v = (row + 0.5f - cy) / fy
            for (ci in 0 until cols) {
                val dd = dirs[3 * (ri * cols + ci) + 2]
                if (dd < cfg.groundMinSinDip) continue
                val slant = hag / dd
                if (slant > cfg.groundMaxRangeM) continue
                val col = CameraRays.pixelOf(ci, cols, cfg.depthW); val u = (col + 0.5f - cx) / fx
                val z = slant / AffineDepth.slantFactor(u, v)
                val d = disp[row * cfg.depthW + col]
                if (d.isFinite() && z > 0.2f) out += DispPair(d, 1f / z)
            }
        }
        if (out.size > cfg.groundPairsPerFrame) { val step = out.size.toFloat() / cfg.groundPairsPerFrame; return List(cfg.groundPairsPerFrame) { out[(it * step).toInt()] } }
        return out
    }

    /**
     * One PARALLAX-2 run (call ~1 Hz from its own thread): picks the oldest unprocessed depth snapshot whose parallax window
     * [t, t + 0.7 s] is now fully covered by grey frames + pose samples, triangulates metric points over it (DJI velocity integrated for the
     * baseline) and turns them into scale pairs against that snapshot's model output.
     */
    fun parallaxStep(nowMs: Long): ParallaxRun? {
        val snap: Snap; val frames: List<GrayFrame>; val poses: List<PoseSample>; val intr: Intrinsics
        synchronized(lock) {
            val s = snaps.firstOrNull { !it.done && it.tMs + cfg.parallaxWindowMs + 100 <= nowMs && nowMs - it.tMs < 4000 } ?: return null
            s.done = true
            val w0 = s.tMs / 1000.0; val w1 = (s.tMs + cfg.parallaxWindowMs) / 1000.0
            frames = gray.filter { it.tSec in w0..w1 }
            if (frames.size < cfg.minGrayFrames) return null
            val ps = history.samples(s.tMs - 100, s.tMs + cfg.parallaxWindowMs + 100)
            if (ps.size < 3) return null
            poses = ps.map { PoseSample(it.tMs / 1000.0, doubleArrayOf(it.north.toDouble(), it.east.toDouble(), it.down.toDouble()),
                doubleArrayOf(it.velN.toDouble(), it.velE.toDouble(), it.velD.toDouble()), Math.toRadians(it.yawDeg.toDouble())) }
            val gimbal = history.at(s.tMs - history.videoLagMs)?.gimbalPitchDeg ?: 0f
            val gfx = cfg.grayW / 2.0 / Math.tan(Math.toRadians(cfg.hFovDeg / 2))
            intr = Intrinsics(gfx, gfx, cfg.grayW / 2.0, cfg.grayH / 2.0, gimbal.toDouble(), cfg.grayW, cfg.grayH)
            snap = s
        }
        val t0 = nanos()
        val pts = runCatching { parallax.points(frames, poses, intr) }.getOrDefault(emptyList())
        val pairs = ArrayList<DispPair>()
        val sx = cfg.depthW.toFloat() / cfg.grayW; val sy = cfg.depthH.toFloat() / cfg.grayH
        for (p in pts) {
            if (p.confidence < 1.0 || !p.distM.isFinite() || p.distM !in 1.5..40.0) continue
            val uu = ((p.u - intr.cx) / intr.fx).toFloat(); val vv = ((p.v - intr.cy) / intr.fy).toFloat()
            val z = (p.distM / AffineDepth.slantFactor(uu, vv)).toFloat()
            val col = (p.u * sx).toInt().coerceIn(1, cfg.depthW - 2); val row = (p.v * sy).toInt().coerceIn(1, cfg.depthH - 2)
            val d = medianNeighbourhood(snap.disp, row, col)
            if (d.isFinite() && z > 0.3f) pairs += DispPair(d, 1f / z)
        }
        val ms = (nanos() - t0) / 1_000_000
        val run = ParallaxRun(nowMs, pts.size, pairs.size, ms)
        synchronized(lock) { if (pairs.isNotEmpty()) pairBuf += TimedPairs(snap.tMs, pairs, ScaleFuse.PARALLAX); lastParallax = run }
        return run
    }

    private fun medianNeighbourhood(d: FloatArray, row: Int, col: Int): Float {
        val v = FloatArray(9); var k = 0
        for (a in -1..1) for (b in -1..1) v[k++] = d[(row + a) * cfg.depthW + col + b]
        v.sort(); return v[4]
    }

    /** Compact grid snapshot for REC-1 (k:'g'): speckle-filtered occupied cells within 40 m, nearest [snapMaxCells], as flat cell indices n,e,d (cell = 0.25 m, NED, origin = home). */
    fun gridSnapshotJson(tMs: Long, nav: NavSample?): String {
        val keys = grid.occupiedKeys(tMs, 1)
        val c = grid.cfg.cell
        val an = nav?.north ?: 0f; val ae = nav?.east ?: 0f
        val sel = if (keys.size <= cfg.snapMaxCells) keys.toList() else keys.sortedBy { k ->
            val n = VoxelKeys.idxN(k) * c - an; val e = VoxelKeys.idxE(k) * c - ae; (n * n + e * e) }.take(cfg.snapMaxCells)
        val sb = StringBuilder(64 + sel.size * 14)
        sb.append("""{"k":"g","t":$tMs,"cell":$c,"n":${keys.size},"pos":[${fmt(nav?.north ?: Float.NaN)},${fmt(nav?.east ?: Float.NaN)},${fmt(nav?.down ?: Float.NaN)}],"c":[""")
        var first = true
        for (k in sel) { if (!first) sb.append(','); first = false; sb.append(VoxelKeys.idxN(k)).append(',').append(VoxelKeys.idxE(k)).append(',').append(VoxelKeys.idxD(k)) }
        sb.append("]}")
        return sb.toString()
    }

    /** UI snapshot (2 Hz): speckle-filtered occupied cell centres around the aircraft + the latest shadow decision. */
    fun worldSnapshot(nowMs: Long, radiusM: Float = 40f): WorldSnapshot = synchronized(lock) {
        val nav = history.latest()
        val keys = grid.occupiedKeys(nowMs, 1)
        val c = grid.cfg.cell
        val an = nav?.north ?: 0f; val ae = nav?.east ?: 0f
        val out = ArrayList<Float>(keys.size * 3)
        for (k in keys) {
            val n = (VoxelKeys.idxN(k) + 0.5f) * c; val e = (VoxelKeys.idxE(k) + 0.5f) * c
            if (hypot(n - an, e - ae) > radiusM) continue
            out += n; out += e; out += (VoxelKeys.idxD(k) + 0.5f) * c
        }
        WorldSnapshot(nowMs, nav, out.toFloatArray(), lastDecision, tracker.current, lastUpdate, lastParallax, grid.groundDown)
    }

    private companion object { const val US_MIN = 0.1f; const val US_MAX = 8f; const val MODEL_PAIRS_CAP = 150 }
}
