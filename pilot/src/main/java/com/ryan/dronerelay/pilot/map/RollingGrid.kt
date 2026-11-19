package com.ryan.dronerelay.pilot.map

import java.io.File
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.exp
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min

/**
 * The rolling 3-D memory grid (docs/MAP1_GUIDE.md): OctoMap log-odds store with decay + evidence
 * cutoff, world query gated by the ring window around the last pose, Amanatides-Woo raycast
 * update with the 15 m cap and confidence gate, PLY export.
 *
 * Storage is an open-addressing hash on primitive arrays (key -> log-odds + last-write time):
 * no boxing, no aliasing, memory bounded because decayed cells are dropped by [prune].
 * [VoxelKeys.ringSlot] stays available for a dense-ring store if the phone needs it.
 *
 * PLAN-3Db step2b: when cfg.multiResNearM > 0 && cfg.multiResCellM > 0 the instance ALSO owns a
 * fine [RollingGrid] at cfg.multiResCellM (the [fine] property, whose own cfg keeps the flags
 * zeroed so the feature never nests). It is fed the SAME ray evidence (its own DDA at fine
 * resolution, capped at multiResNearM so only points within that radius are written), the same
 * direct-store FREE evidence (mirrored cell-by-cell), and a rolling retention prune drops fine
 * cells farther than multiResNearM + [FINE_RETAIN_MARGIN_M] from the CURRENT pose after every
 * update. The coarse store's own state is byte-identical to the pre-step2b base either way —
 * the fine cells only enter the planner through the fused clearance checks (plan/FineFusion).
 */
class RollingGrid(override val cfg: GridConfig = GridConfig(), private val fineStore: Boolean = false) : MemoryGrid {
    private var cap = 1 shl 15
    private var keys = LongArray(cap) { EMPTY }
    private var lo = FloatArray(cap)
    private var ts = LongArray(cap)
    private var size = 0
    private var hasOrigin = false
    private var oN = 0; private var oE = 0; private var oD = 0

    /** The fine near-field grid, or null when multi-res is disabled (byte-identical base behavior). */
    val fine: RollingGrid? =
        if (cfg.multiResNearM > 0.0 && cfg.multiResCellM > 0.0) RollingGrid(fineConfigOf(cfg), fineStore = true) else null

    private fun slotOf(key: Long): Int {
        var h = key * -0x61c8864680b583ebL
        h = h xor (h ushr 32)
        var i = (h.toInt()) and (cap - 1)
        while (true) {
            val k = keys[i]
            if (k == key || k == EMPTY) return i
            i = (i + 1) and (cap - 1)
        }
    }

    private fun grow() {
        val ok = keys; val ol = lo; val ot = ts
        cap = cap shl 1; keys = LongArray(cap) { EMPTY }; lo = FloatArray(cap); ts = LongArray(cap); size = 0
        for (i in ok.indices) if (ok[i] != EMPTY) { val s = slotOf(ok[i]); keys[s] = ok[i]; lo[s] = ol[i]; ts[s] = ot[i]; size++ }
    }

    private fun eff(l: Float, t: Long, nowMs: Long): Float {
        val age = (nowMs - t).coerceAtLeast(0L)
        return l * exp(-age.toDouble() / cfg.decayTauMs).toFloat()
    }

    private fun stateOf(e: Float): CellState = when {
        abs(e) < cfg.decayCutoff -> CellState.UNKNOWN
        e > cfg.occAt -> CellState.OCCUPIED
        e <= cfg.freeAt -> CellState.FREE
        else -> CellState.UNKNOWN
    }

    override fun updateCell(key: Long, delta: Float, nowMs: Long) {
        if (size * 10 >= cap * 7) grow()
        val s = slotOf(key)
        val base = if (keys[s] == key) eff(lo[s], ts[s], nowMs) else 0f
        if (keys[s] != key) { keys[s] = key; size++ }
        lo[s] = (base + delta).coerceIn(cfg.lMin, cfg.lMax)
        ts[s] = nowMs
        // PLAN-3Db step2b: direct-store FREE evidence (the runner's own-cell mark, the FIX I
        // ground-plane clear) is proved at coarse cell granularity and covers every fine cell
        // inside the coarse cell's volume, so it is mirrored to [fine] cell-by-cell. OCC deltas
        // are deliberately NOT mirrored: the fine grid places its own hits at the true surface
        // via its own near-field DDA — spreading a coarse hit over the (up to 27) fine cells of
        // its coarse cell would re-smear exactly what the fine grid exists to localize.
        val f = fine
        if (f != null && delta < 0f) mirrorFreeToFine(f, key, delta, nowMs)
    }

    override fun queryCell(key: Long, nowMs: Long): CellState {
        val s = slotOf(key)
        if (keys[s] != key) return CellState.UNKNOWN
        return stateOf(eff(lo[s], ts[s], nowMs))
    }

    override fun query(north: Float, east: Float, down: Float, nowMs: Long): CellState {
        if (!hasOrigin || !north.isFinite() || !east.isFinite() || !down.isFinite()) return CellState.UNKNOWN
        val n = VoxelKeys.cellIndex(cfg, north); val e = VoxelKeys.cellIndex(cfg, east); val d = VoxelKeys.cellIndex(cfg, down)
        if (abs(n - oN) > cfg.ringX / 2 || abs(e - oE) > cfg.ringY / 2 || abs(d - oD) > cfg.ringZ / 2) return CellState.UNKNOWN
        return queryCell(VoxelKeys.packIdx(n, e, d), nowMs)
    }

    override fun prune(pose: GridPose): Int {
        val old = keys; val ol = lo; val ot = ts
        var removed = 0
        cap = 1 shl 15; while (cap * 7 < old.size * 0 + size * 10 + 1) cap = cap shl 1
        keys = LongArray(cap) { EMPTY }; lo = FloatArray(cap); ts = LongArray(cap); size = 0
        for (i in old.indices) {
            val k = old[i]; if (k == EMPTY) continue
            if (abs(eff(ol[i], ot[i], pose.tMs)) < cfg.decayCutoff) { removed++; continue }
            val s = slotOf(k); keys[s] = k; lo[s] = ol[i]; ts[s] = ot[i]; size++
        }
        return removed
    }

    /**
     * PLAN-3Db step2b rolling retention for the FINE grid: rebuilds the store (same machinery as
     * [prune], which already drops decayed cells) additionally dropping every cell whose CENTRE
     * lies more than [maxDistM] metres from [pose]. Linear in table capacity, called once per
     * coarse update on the near-field-sized fine store only — same order as the coarse walk.
     */
    fun pruneBeyond(pose: GridPose, maxDistM: Double): Int {
        val old = keys; val ol = lo; val ot = ts
        var removed = 0
        cap = 1 shl 15; while (cap * 7 < size * 10 + 1) cap = cap shl 1
        keys = LongArray(cap) { EMPTY }; lo = FloatArray(cap); ts = LongArray(cap); size = 0
        val m2 = maxDistM * maxDistM
        for (i in old.indices) {
            val k = old[i]; if (k == EMPTY) continue
            if (abs(eff(ol[i], ot[i], pose.tMs)) < cfg.decayCutoff) { removed++; continue }
            val c = VoxelKeys.centerOf(cfg, k)
            val dn = c[0].toDouble() - pose.north; val de = c[1].toDouble() - pose.east; val dd = c[2].toDouble() - pose.down
            if (dn * dn + de * de + dd * dd > m2) { removed++; continue }
            val s = slotOf(k); keys[s] = k; lo[s] = ol[i]; ts[s] = ot[i]; size++
        }
        return removed
    }

    /** Mirror a coarse-cell FREE delta onto every fine cell intersecting the coarse cell's volume. */
    private fun mirrorFreeToFine(f: RollingGrid, key: Long, delta: Float, nowMs: Long) {
        val c = cfg.cell.toDouble(); val fc = f.cfg.cell.toDouble()
        val n0 = VoxelKeys.idxN(key) * c; val e0 = VoxelKeys.idxE(key) * c; val d0 = VoxelKeys.idxD(key) * c
        val i0 = floor(n0 / fc).toInt(); val i1 = floor((n0 + c - 1e-3) / fc).toInt()
        val j0 = floor(e0 / fc).toInt(); val j1 = floor((e0 + c - 1e-3) / fc).toInt()
        val k0 = floor(d0 / fc).toInt(); val k1 = floor((d0 + c - 1e-3) / fc).toInt()
        for (i in i0..i1) for (j in j0..j1) for (k in k0..k1)
            f.updateCell(VoxelKeys.packIdx(i, j, k), delta, nowMs)
    }

    override fun occupiedCount(nowMs: Long): Int {
        var c = 0
        for (i in keys.indices) if (keys[i] != EMPTY && stateOf(eff(lo[i], ts[i], nowMs)) == CellState.OCCUPIED) c++
        return c
    }

    override fun update(pose: GridPose, depth: DepthFrame) {
        if (!pose.valid) return
        oN = VoxelKeys.cellIndex(cfg, pose.north); oE = VoxelKeys.cellIndex(cfg, pose.east); oD = VoxelKeys.cellIndex(cfg, pose.down)
        hasOrigin = true
        val dirs = CameraRays.directions(pose, depth, cfg)
        val t = pose.tMs
        for (ri in 0 until cfg.raysY) {
            val row = CameraRays.pixelOf(ri, cfg.raysY, depth.height)
            for (ci in 0 until cfg.raysX) {
                val col = CameraRays.pixelOf(ci, cfg.raysX, depth.width)
                if (depth.confAt(row, col) < cfg.minConf) continue
                val d = depth.at(row, col)
                val i3 = 3 * (ri * cfg.raysX + ci)
                val finite = d.isFinite() && d > 0f
                if (finite && d < cfg.minRayM) continue
                val hit = finite && d <= cfg.maxRayM
                walk(pose, dirs[i3].toDouble(), dirs[i3 + 1].toDouble(), dirs[i3 + 2].toDouble(), if (hit) d.toDouble() + HIT_MARGIN_M else cfg.maxRayM.toDouble(), hit, t)
            }
        }
        // PLAN-3Db step2b: feed the fine near-field grid the SAME frame. Its own cfg carries
        // maxRayM = min(cfg.maxRayM, multiResNearM), so its DDA writes ONLY the segment of every
        // ray within multiResNearM of this pose (same rays, finer cells, near-field only), and
        // the retention pass then drops fine cells the pose has left behind (beyond ~7.5 m).
        // Update frequency is unchanged (once per depth frame); the fine walk is bounded by the
        // shorter ray cap, so per-ingest cost stays the same order as the coarse walk's.
        fine?.let { f ->
            f.update(pose, depth)
            f.pruneBeyond(pose, cfg.multiResNearM + FINE_RETAIN_MARGIN_M)
        }
    }

    /** Amanatides-Woo 3-D DDA from the pose to `len` metres along (dx,dy,dz): FREE before the end cell; the end cell gets the hit when `hit`.
     *  PLAN-3Db step2d: on a range-cap termination (hit == false) the fine store marks NOTHING at the end cell — the cell the ray
     *  ran out of range inside stays UNKNOWN. Marking it FREE (or anything) painted a phantom boundary around the drone at exactly
     *  the fine ray cap (multiResNearM) in the occ dumps. The coarse store keeps its base behavior byte-for-byte (fineStore=false). */
    private fun walk(p: GridPose, dx: Double, dy: Double, dz: Double, len: Double, hit: Boolean, t: Long) {
        val c = cfg.cell.toDouble()
        var cn = floor(p.north / c).toInt(); var ce = floor(p.east / c).toInt(); var cd = floor(p.down / c).toInt()
        val endN = floor((p.north + dx * len) / c).toInt(); val endE = floor((p.east + dy * len) / c).toInt(); val endD = floor((p.down + dz * len) / c).toInt()
        val sn = if (dx > 0) 1 else -1; val se = if (dy > 0) 1 else -1; val sd = if (dz > 0) 1 else -1
        val inf = Double.POSITIVE_INFINITY
        val tdN = if (dx != 0.0) c / abs(dx) else inf; val tdE = if (dy != 0.0) c / abs(dy) else inf; val tdD = if (dz != 0.0) c / abs(dz) else inf
        var tmN = if (dx != 0.0) ((if (dx > 0) (cn + 1) * c else cn * c) - p.north) / dx else inf
        var tmE = if (dy != 0.0) ((if (dy > 0) (ce + 1) * c else ce * c) - p.east) / dy else inf
        var tmD = if (dz != 0.0) ((if (dz > 0) (cd + 1) * c else cd * c) - p.down) / dz else inf
        var guard = 3 * (cfg.ringX + cfg.ringY + cfg.ringZ)
        while (guard-- > 0) {
            val atEnd = cn == endN && ce == endE && cd == endD
            val key = VoxelKeys.packIdx(cn, ce, cd)
            if (atEnd) {
                if (hit) updateCell(key, cfg.lHit, t)
                else if (!fineStore) updateCell(key, cfg.lFree, t)  // step2d: fine cap-end stays UNKNOWN (no phantom boundary)
                return
            }
            updateCell(key, cfg.lFree, t)
            if (tmN <= tmE && tmN <= tmD) { if (tmN > len) { return }; cn += sn; tmN += tdN }
            else if (tmE <= tmD) { if (tmE > len) { return }; ce += se; tmE += tdE }
            else { if (tmD > len) { return }; cd += sd; tmD += tdD }
        }
    }

    /**
     * Read-only occupancy dump for the PLAN-3D measurement harness: (packed key, effective
     * log-odds) for every cell that is OCCUPIED at [nowMs] under the same state rule as
     * [queryCell]. Pure inspection — mutates nothing. Not on the frozen MemoryGrid interface.
     */
    fun occupancySnapshot(nowMs: Long): List<Pair<Long, Float>> {
        val out = ArrayList<Pair<Long, Float>>()
        for (i in keys.indices) {
            val k = keys[i]
            if (k == EMPTY) continue
            val e = eff(lo[i], ts[i], nowMs)
            if (stateOf(e) == CellState.OCCUPIED) out.add(k to e)
        }
        return out
    }

    override fun toPly(path: String, nowMs: Long) {
        val pts = ArrayList<FloatArray>()
        for (i in keys.indices) if (keys[i] != EMPTY && stateOf(eff(lo[i], ts[i], nowMs)) == CellState.OCCUPIED) pts.add(VoxelKeys.centerOf(cfg, keys[i]))
        File(path).bufferedWriter().use { w ->
            w.write("ply\nformat ascii 1.0\nelement vertex ${pts.size}\nproperty float x\nproperty float y\nproperty float z\nend_header\n")
            for (p in pts) w.write("${p[1]} ${p[0]} ${-p[2]}\n")   // x=east, y=north, z=up (MeshLab Z-up)
        }
    }

    private companion object {
        const val EMPTY = Long.MIN_VALUE
        /** A measured range ends ON the surface, exactly on a cell edge for axis-aligned walls, where float rounding picks either side.
         *  The hit is probed this far behind the surface so it deterministically lands in the first cell behind it (cell/10). */
        const val HIT_MARGIN_M = 0.025
        /** PLAN-3Db step2b: fine cells farther than multiResNearM + this from the CURRENT pose
         *  are retention-pruned on the next update (~7.5 m at the locked 6.0 m near-field). */
        const val FINE_RETAIN_MARGIN_M = 1.5

        /** The fine grid's own config: fine cell, ray cap = near-field radius (so its DDA writes
         *  ONLY points within multiResNearM of the pose), a ring half-window wide enough that the
         *  near-field stays queryable, and the multi-res flags ZEROED (no nesting). The step2c arm
         *  flags (fineInThinArm / fineInCrashArm) RIDE the copy — FineFusion reads them off this
         *  fine cfg to gate each envelope's consumption. */
        fun fineConfigOf(cfg: GridConfig): GridConfig {
            val fc = cfg.multiResCellM.toFloat()
            val ringNeeded = max(8, (ceil(cfg.multiResNearM / cfg.multiResCellM) * 2.0).toInt())
            return cfg.copy(
                cell = fc,
                maxRayM = min(cfg.maxRayM.toDouble(), cfg.multiResNearM).toFloat(),
                ringX = max(cfg.ringX, ringNeeded), ringY = max(cfg.ringY, ringNeeded), ringZ = max(cfg.ringZ, ringNeeded),
                multiResNearM = 0.0, multiResCellM = 0.0,
            )
        }
    }
}
