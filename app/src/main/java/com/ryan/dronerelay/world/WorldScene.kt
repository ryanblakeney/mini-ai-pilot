package com.ryan.dronerelay.world

import kotlin.math.max
import kotlin.math.min

enum class PathKind { Candidate, Chosen, Backup }

/** Occupied-cell cubes: flat centre xyz + one ARGB colour per cube + edge size (cell*0.96). */
class CubesBatch(val centers: FloatArray, val colors: IntArray, val sizeM: Float) {
    val count: Int get() = colors.size
}

/** Unknown-frontier wireframe boxes (grey, no fill). */
class WireBoxesBatch(val centers: FloatArray, val colorArgb: Int, val sizeM: Float) {
    val count: Int get() = centers.size / 3
}

/** One kind of path polylines; each polyline is a flat xyz FloatArray. */
class PolylineBatch(val kind: PathKind, val colorArgb: Int, val polylines: List<FloatArray>)

/** Drone trail: oldest-first positions + per-point fade (0 = tail colour, 1 = white). */
class TrailBatch(val positions: FloatArray, val fade: FloatArray) {
    val count: Int get() = fade.size
}

/** Everything one frame draws. Pure data — the GL view and the Canvas raster both consume this. */
class SceneFrame(
    val cubes: CubesBatch,
    val unknownBoxes: WireBoxesBatch,
    val dronePos: FloatArray,
    val droneQuatWxyz: DoubleArray,
    val droneColorArgb: Int,
    val trail: TrailBatch,
    val targetPos: FloatArray?,
    val targetColorArgb: Int,
    val paths: List<PolylineBatch>,
    /** current widening-only height window (debug / colour evidence). */
    val zMin: Double,
    val zMax: Double
)

/**
 * Snapshot -> draw batches, with all size caps of APPVIZ_DESIGN decision 5 enforced here:
 * <= 4000 occupied cubes (uniform subsample), <= 1500 unknown wireframes, <= 8 candidate
 * paths, <= 32 points per path, trail <= 60 poses. One instance holds the per-replay colour
 * window and trail state, so replay and live each get their own. The height window is
 * widening-only within a session (widen immediately, NEVER shrink) so the phone ramp keeps
 * the same cool/warm spread as the VIZ-1 laptop render; [resetColorWindow] restarts it.
 */
class WorldScene {

    companion object {
        const val MAX_CUBES = 4_000
        const val MAX_UNKNOWN = 1_500
        const val MAX_TRAIL = 60
        const val MAX_CANDIDATE_PATHS = 8
        const val MAX_PATH_POINTS = 32
        const val CUBE_SIZE_SCALE = 0.96

        /** pick index i of a uniform `want`-of-`n` subsample (exactly `want` items kept). */
        fun sampleIndex(i: Int, n: Int, want: Int): Int = ((i.toLong() * n) / want).toInt()
    }

    private var zMin = Double.NaN
    private var zMax = Double.NaN
    private val trail = ArrayDeque<DoubleArray>()

    /** duration of the most recent [buildTimed] in ns (timing evidence / watchdog input). */
    var lastBuildNanos = 0L; private set

    /**
     * Forget the colour window (view/feed restart: toggle-off, feed pause, budget reset).
     * The next [build] seeds a fresh window from its own frame — widening-only state must
     * not leak across sessions (APPVIZ decision 4 window lifetime).
     */
    fun resetColorWindow() { zMin = Double.NaN; zMax = Double.NaN }

    fun build(s: WorldSnapshot): SceneFrame = buildTimed(s).first

    /** [build] + how long it took — the measureSceneBuild timing helper (median it in tests). */
    fun buildTimed(s: WorldSnapshot): Pair<SceneFrame, Long> {
        val t0 = System.nanoTime()
        val v = s.voxels
        val cell = v.cell

        // ---- widening-only running min/max of occupied world z (design decision 4):
        // the window widens immediately and never shrinks inside a session, so tall early
        // frames keep the slate-blue low tier alive on later shallow frames (VIZ-1 parity).
        var fMin = Double.POSITIVE_INFINITY
        var fMax = Double.NEGATIVE_INFINITY
        var k = 2
        while (k < v.occ.size) {
            val z = (v.occ[k] + 0.5) * cell + v.origin[2]
            if (z < fMin) fMin = z
            if (z > fMax) fMax = z
            k += 3
        }
        if (!fMin.isFinite()) { fMin = s.pose.pos[2]; fMax = s.pose.pos[2] } // empty grid: pin to drone
        if (zMin.isNaN()) {
            zMin = fMin; zMax = fMax
        } else {
            zMin = min(zMin, fMin); zMax = max(zMax, fMax)          // widen now, never shrink
        }
        if (zMax - zMin < 1e-6) { val mid = (zMax + zMin) / 2.0; zMin = mid - 0.5; zMax = mid + 0.5 }
        val span = zMax - zMin

        // ---- occupied cubes at cell*0.96, uniform subsample over MAX_CUBES
        val occN = v.occ.size / 3
        val cubeCount = min(occN, MAX_CUBES)
        val centers = FloatArray(cubeCount * 3)
        val colors = IntArray(cubeCount)
        for (i in 0 until cubeCount) {
            val j = sampleIndex(i, occN, cubeCount) * 3
            val cx = (v.occ[j] + 0.5) * cell + v.origin[0]
            val cy = (v.occ[j + 1] + 0.5) * cell + v.origin[1]
            val cz = (v.occ[j + 2] + 0.5) * cell + v.origin[2]
            centers[i * 3] = cx.toFloat(); centers[i * 3 + 1] = cy.toFloat(); centers[i * 3 + 2] = cz.toFloat()
            colors[i] = VizColors.rampArgb(((zMax - cz) / span).toFloat())
        }
        val cubes = CubesBatch(centers, colors, (cell * CUBE_SIZE_SCALE).toFloat())

        // ---- unknown frontier wireframes, capped
        val uN = v.unknown.size / 3
        val uCount = min(uN, MAX_UNKNOWN)
        val uc = FloatArray(uCount * 3)
        for (i in 0 until uCount) {
            val j = sampleIndex(i, uN, uCount) * 3
            uc[i * 3] = ((v.unknown[j] + 0.5) * cell + v.origin[0]).toFloat()
            uc[i * 3 + 1] = ((v.unknown[j + 1] + 0.5) * cell + v.origin[1]).toFloat()
            uc[i * 3 + 2] = ((v.unknown[j + 2] + 0.5) * cell + v.origin[2]).toFloat()
        }
        val unknownBoxes = WireBoxesBatch(uc, VizColors.UNKNOWN, cell.toFloat())

        // ---- trail of successive poses, tail 0 -> head 1
        if (trail.isEmpty() || !trail.last().contentEquals(s.pose.pos)) {
            trail.addLast(s.pose.pos.copyOf())
            while (trail.size > MAX_TRAIL) trail.removeFirst()
        }
        val tp = FloatArray(trail.size * 3)
        val tf = FloatArray(trail.size)
        trail.forEachIndexed { idx, p ->
            tp[idx * 3] = p[0].toFloat(); tp[idx * 3 + 1] = p[1].toFloat(); tp[idx * 3 + 2] = p[2].toFloat()
            tf[idx] = if (trail.size == 1) 1f else idx.toFloat() / (trail.size - 1)
        }

        // ---- path polylines tagged by kind (caps: 8 candidates, 32 pts/path)
        val batches = ArrayList<PolylineBatch>(3)
        s.paths?.let { p ->
            val cands = p.candidates.take(MAX_CANDIDATE_PATHS)
                .map { it.take(MAX_PATH_POINTS) }.filter { it.size >= 2 }.map { flat(it) }
            if (cands.isNotEmpty()) batches.add(PolylineBatch(PathKind.Candidate, VizColors.PATH_CANDIDATE, cands))
            p.chosen?.take(MAX_PATH_POINTS)?.let { if (it.size >= 2) batches.add(PolylineBatch(PathKind.Chosen, VizColors.PATH_CHOSEN, listOf(flat(it)))) }
            p.backup?.take(MAX_PATH_POINTS)?.let { if (it.size >= 2) batches.add(PolylineBatch(PathKind.Backup, VizColors.PATH_BACKUP, listOf(flat(it)))) }
        }

        val frame = SceneFrame(
            cubes = cubes,
            unknownBoxes = unknownBoxes,
            dronePos = floatArrayOf(s.pose.pos[0].toFloat(), s.pose.pos[1].toFloat(), s.pose.pos[2].toFloat()),
            droneQuatWxyz = s.pose.quatWxyz,
            droneColorArgb = VizColors.DRONE,
            trail = TrailBatch(tp, tf),
            targetPos = s.tgt?.let { floatArrayOf(it[0].toFloat(), it[1].toFloat(), it[2].toFloat()) },
            targetColorArgb = VizColors.TARGET,
            paths = batches,
            zMin = zMin,
            zMax = zMax
        )
        val dt = System.nanoTime() - t0
        lastBuildNanos = dt
        return Pair(frame, dt)
    }

    private fun flat(poly: List<DoubleArray>): FloatArray {
        val out = FloatArray(poly.size * 3)
        poly.forEachIndexed { i, p -> out[i * 3] = p[0].toFloat(); out[i * 3 + 1] = p[1].toFloat(); out[i * 3 + 2] = p[2].toFloat() }
        return out
    }
}
