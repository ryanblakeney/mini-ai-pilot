package com.ryan.dronerelay.pilot.map

import java.io.File
import kotlin.math.abs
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
 */
class RollingGrid(override val cfg: GridConfig = GridConfig()) : MemoryGrid {
    private var cap = 1 shl 15
    private var keys = LongArray(cap) { EMPTY }
    private var lo = FloatArray(cap)
    private var ts = LongArray(cap)
    // PLAN-3Db step2a2: per-cell OCCUPIED-hit confirmation counter (parallel byte[] — same slot
    // addressing as keys/lo/ts, same lifecycle: grown with grow(), carried by prune(), implicitly
    // zeroed when the table is rebuilt). Incremented on every positive-delta (lHit) ray-hit insert.
    private var hits = ByteArray(cap)
    private var size = 0
    private var hasOrigin = false
    private var oN = 0; private var oE = 0; private var oD = 0

    private fun slotOf(key: Long): Int = slotOfIn(keys, key)

    /** Same open-addressing probe against an arbitrary table (prune runs it on the OLD arrays). */
    private fun slotOfIn(ks: LongArray, key: Long): Int {
        var h = key * -0x61c8864680b583ebL
        h = h xor (h ushr 32)
        var i = (h.toInt()) and (ks.size - 1)
        while (true) {
            val k = ks[i]
            if (k == key || k == EMPTY) return i
            i = (i + 1) and (ks.size - 1)
        }
    }

    private fun grow() {
        val ok = keys; val ol = lo; val ot = ts; val oh = hits
        cap = cap shl 1; keys = LongArray(cap) { EMPTY }; lo = FloatArray(cap); ts = LongArray(cap); hits = ByteArray(cap); size = 0
        for (i in ok.indices) if (ok[i] != EMPTY) { val s = slotOf(ok[i]); keys[s] = ok[i]; lo[s] = ol[i]; ts[s] = ot[i]; hits[s] = oh[i]; size++ }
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

    // PLAN-3Db step2a: pole-safe vertical-neighbour keep — a cell whose effective log-odds are in
    // the occupied direction (e > occAt) but below the decay cutoff is fading speckle UNLESS the
    // cell directly above or below it in the same xy column also still carries occupied-direction
    // evidence (eff > occAt there). A vertical pair is pole evidence: keep it occupied instead of
    // letting the cutoff erase thin 5-12 cm poles to 1-3 surviving z-levels. The neighbour test
    // reads the stored evidence directly (the neighbour may itself be a fading pair-partner, so a
    // whole synchronized pole column decaying together stays alive while any adjacent pair holds).
    //
    // PLAN-3Db step2a2: the 32-seed sim eval proved the bare vertical-pair keep too permissive —
    // two independent single-sighting specks stacked vertically kept each other alive as phantom
    // walls. Refined keep rule: a fading occupied-direction cell is kept ONLY when THIS cell has
    // >= 2 hit confirmations (hits[slot] >= 2) AND a direct vertical neighbour still carries
    // occupied-direction evidence. Single-hit speckle pairs die again at the cutoff.
    private fun positiveEvidenceIn(ks: LongArray, ls: FloatArray, tsArr: LongArray, key: Long, nowMs: Long): Boolean {
        if (!cfg.poleSafeVerticalKeep) return false
        val s = slotOfIn(ks, key)
        return ks[s] == key && eff(ls[s], tsArr[s], nowMs) > cfg.occAt
    }

    private fun verticalPoleEvidenceIn(ks: LongArray, ls: FloatArray, tsArr: LongArray, key: Long, nowMs: Long): Boolean {
        if (!cfg.poleSafeVerticalKeep) return false
        val n = VoxelKeys.idxN(key); val e = VoxelKeys.idxE(key); val d = VoxelKeys.idxD(key)
        return positiveEvidenceIn(ks, ls, tsArr, VoxelKeys.packIdx(n, e, d - 1), nowMs) ||
            positiveEvidenceIn(ks, ls, tsArr, VoxelKeys.packIdx(n, e, d + 1), nowMs)
    }

    /** PLAN-3Db step2a2 keep predicate: this cell's own confirmation count clears the threshold. */
    private fun confirmedHere(hitCount: Byte): Boolean = hitCount.toInt() >= 2

    /** stateOf(e) plus the step2a/step2a2 pole-safe keep: fading occupied-direction cells with
     *  >= 2 hit confirmations AND an occupied-direction vertical neighbour stay OCCUPIED instead
     *  of decaying to UNKNOWN. [slot] is the caller's already-probed slot of [key] in keys/lo/ts/hits. */
    private fun stateForKey(slot: Int, e: Float, nowMs: Long): CellState {
        val s = stateOf(e)
        if (s == CellState.UNKNOWN && e > cfg.occAt && cfg.poleSafeVerticalKeep && confirmedHere(hits[slot]) &&
            verticalPoleEvidenceIn(keys, lo, ts, keys[slot], nowMs)) {
            return CellState.OCCUPIED
        }
        return s
    }

    override fun updateCell(key: Long, delta: Float, nowMs: Long) {
        if (size * 10 >= cap * 7) grow()
        val s = slotOf(key)
        val base = if (keys[s] == key) eff(lo[s], ts[s], nowMs) else 0f
        if (keys[s] != key) { keys[s] = key; size++ }
        lo[s] = (base + delta).coerceIn(cfg.lMin, cfg.lMax)
        ts[s] = nowMs
        // PLAN-3Db step2a2: count OCCUPIED-direction ray hits (positive delta = lHit insert) as
        // confirmations; saturating byte, reset only with the cell's own lifecycle (prune rebuild).
        if (delta > 0f && hits[s] < 127) hits[s] = (hits[s] + 1).toByte()
    }

    override fun queryCell(key: Long, nowMs: Long): CellState {
        val s = slotOf(key)
        if (keys[s] != key) return CellState.UNKNOWN
        return stateForKey(s, eff(lo[s], ts[s], nowMs), nowMs)
    }

    override fun query(north: Float, east: Float, down: Float, nowMs: Long): CellState {
        if (!hasOrigin || !north.isFinite() || !east.isFinite() || !down.isFinite()) return CellState.UNKNOWN
        val n = VoxelKeys.cellIndex(cfg, north); val e = VoxelKeys.cellIndex(cfg, east); val d = VoxelKeys.cellIndex(cfg, down)
        if (abs(n - oN) > cfg.ringX / 2 || abs(e - oE) > cfg.ringY / 2 || abs(d - oD) > cfg.ringZ / 2) return CellState.UNKNOWN
        return queryCell(VoxelKeys.packIdx(n, e, d), nowMs)
    }

    override fun prune(pose: GridPose): Int {
        val old = keys; val ol = lo; val ot = ts; val oh = hits
        var removed = 0
        cap = 1 shl 15; while (cap * 7 < old.size * 0 + size * 10 + 1) cap = cap shl 1
        keys = LongArray(cap) { EMPTY }; lo = FloatArray(cap); ts = LongArray(cap); hits = ByteArray(cap); size = 0
        for (i in old.indices) {
            val k = old[i]; if (k == EMPTY) continue
            val e = eff(ol[i], ot[i], pose.tMs)
            if (abs(e) < cfg.decayCutoff) {
                // PLAN-3Db step2a / step2a2: pole-safe keep on prune — do not drop a fading
                // occupied-direction cell only if THIS cell has >= 2 hit confirmations AND its
                // direct vertical neighbour still carries occupied-direction evidence in the OLD
                // store (probe old arrays, not the new one). Single-hit speckle pairs are pruned.
                if (e > cfg.occAt && cfg.poleSafeVerticalKeep && oh[i].toInt() >= 2 &&
                    verticalPoleEvidenceIn(old, ol, ot, k, pose.tMs)) {
                    val s = slotOf(k); keys[s] = k; lo[s] = ol[i]; ts[s] = ot[i]; hits[s] = oh[i]; size++
                    continue
                }
                removed++; continue
            }
            val s = slotOf(k); keys[s] = k; lo[s] = ol[i]; ts[s] = ot[i]; hits[s] = oh[i]; size++
        }
        return removed
    }

    override fun occupiedCount(nowMs: Long): Int {
        var c = 0
        for (i in keys.indices) if (keys[i] != EMPTY && stateForKey(i, eff(lo[i], ts[i], nowMs), nowMs) == CellState.OCCUPIED) c++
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
    }

    /** Amanatides-Woo 3-D DDA from the pose to `len` metres along (dx,dy,dz): FREE before the end cell; the end cell gets the hit when `hit`, else FREE. */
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
            if (atEnd) { updateCell(key, if (hit) cfg.lHit else cfg.lFree, t); return }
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
            if (stateForKey(i, e, nowMs) == CellState.OCCUPIED) out.add(k to e)
        }
        return out
    }

    override fun toPly(path: String, nowMs: Long) {
        val pts = ArrayList<FloatArray>()
        for (i in keys.indices) if (keys[i] != EMPTY && stateForKey(i, eff(lo[i], ts[i], nowMs), nowMs) == CellState.OCCUPIED) pts.add(VoxelKeys.centerOf(cfg, keys[i]))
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
    }
}
