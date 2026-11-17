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
    private var size = 0
    // ---- INT-1: pending hits (persistence filter): key -> count within the window, first hit time, last update sequence ----
    private var pcap = 1 shl 12
    private var pkeys = LongArray(pcap) { EMPTY }
    private var pcnt = IntArray(pcap)
    private var pfirst = LongArray(pcap)
    private var pseq = IntArray(pcap)
    private var psize = 0
    private var updateSeq = 0
    /** Ground level as a NED down coordinate (metres); NaN = ground filter off. Set by the caller before each [update]. */
    @Volatile var groundDown = Float.NaN; private set
    fun setGroundDown(downM: Float) { groundDown = downM }
    /** Per-update counters for the live log: hits that were ground-filtered / held back by persistence. */
    var lastGroundFiltered = 0; private set
    var lastPending = 0; private set
    private var hasOrigin = false
    private var oN = 0; private var oE = 0; private var oD = 0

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
        updateSeq++; lastGroundFiltered = 0; lastPending = 0
        if (cfg.minHits > 1) expirePending(t)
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
                val far = (if (hit) d else cfg.maxRayM) > cfg.farStartM
                if (far && cfg.farRayStride > 1 && (ri + ci) % cfg.farRayStride != 0) continue    // coarser far sampling
                val dx = dirs[i3].toDouble(); val dy = dirs[i3 + 1].toDouble(); val dz = dirs[i3 + 2].toDouble()
                if (!far && cfg.minHits <= 1 && groundDown.isNaN()) {      // untouched legacy path (all old tests)
                    walk(pose, dx, dy, dz, if (hit) d.toDouble() + HIT_MARGIN_M else cfg.maxRayM.toDouble(), hit, t); continue
                }
                var isHit = hit
                if (hit && !groundDown.isNaN()) {
                    val endDown = pose.down + dz * d
                    if (endDown >= groundDown - (cfg.groundBandM + cfg.groundBandPerM * d)) { isHit = false; lastGroundFiltered++ }   // ground, not an obstacle
                }
                if (!far) {
                    val len = if (hit) d.toDouble() + HIT_MARGIN_M else cfg.maxRayM.toDouble()
                    if (isHit && cfg.minHits > 1) {
                        // free up to the cell BEFORE the surface; the surface cell is only written once it has persisted
                        walk(pose, dx, dy, dz, maxOf(0.0, len - cfg.cell), false, t); persistHit(pose, dx, dy, dz, len, t)
                    } else walk(pose, dx, dy, dz, len, isHit, t)     // hit, ground-filtered (end cell FREE) or no return
                } else {
                    // far: carve free only to farStartM, then just the END cell (hit) - unknown space in between stays unknown
                    walk(pose, dx, dy, dz, cfg.farStartM.toDouble(), false, t)
                    if (isHit) { if (cfg.minHits > 1) persistHit(pose, dx, dy, dz, d.toDouble() + HIT_MARGIN_M, t) else updateCell(keyAt(pose, dx, dy, dz, d.toDouble() + HIT_MARGIN_M), cfg.lHit, t) }
                }
            }
        }
    }

    /** Amanatides-Woo 3-D DDA from the pose to `len` metres along (dx,dy,dz): FREE before the end cell; the end cell gets the hit when `hit`, else FREE. */
    private fun keyAt(p: GridPose, dx: Double, dy: Double, dz: Double, len: Double): Long {
        val c = cfg.cell.toDouble()
        return VoxelKeys.packIdx(floor((p.north + dx * len) / c).toInt(), floor((p.east + dy * len) / c).toInt(), floor((p.down + dz * len) / c).toInt())
    }

    // ---------------- persistence filter ----------------
    private fun pslot(key: Long): Int {
        var h = key * -0x61c8864680b583ebL; h = h xor (h ushr 32)
        var i = (h.toInt()) and (pcap - 1)
        while (true) { val k = pkeys[i]; if (k == key || k == EMPTY) return i; i = (i + 1) and (pcap - 1) }
    }

    /** One hit at the end cell of the ray. Already-occupied cells are reinforced directly; others need [GridConfig.minHits] distinct updates within the window. */
    private fun persistHit(p: GridPose, dx: Double, dy: Double, dz: Double, len: Double, t: Long) {
        val key = keyAt(p, dx, dy, dz, len)
        if (queryCell(key, t) == CellState.OCCUPIED) { updateCell(key, cfg.lHit, t); return }
        if (psize * 10 >= pcap * 7) expirePending(t, force = true)
        val s = pslot(key)
        if (pkeys[s] != key) { pkeys[s] = key; pcnt[s] = 1; pfirst[s] = t; pseq[s] = updateSeq; psize++; lastPending++; return }
        if (t - pfirst[s] > cfg.hitWindowMs) { pcnt[s] = 1; pfirst[s] = t; pseq[s] = updateSeq; lastPending++; return }   // window expired: start over
        if (pseq[s] == updateSeq) return                                                          // same frame twice does not count
        pseq[s] = updateSeq; pcnt[s]++
        if (pcnt[s] >= cfg.minHits) { updateCell(key, cfg.lHit * pcnt[s], t); pcnt[s] = 0; pfirst[s] = Long.MIN_VALUE / 2 }   // confirmed: apply the accumulated hits
        else lastPending++
    }

    private fun expirePending(t: Long, force: Boolean = false) {
        val ok = pkeys; val oc = pcnt; val of = pfirst; val os = pseq
        var n = 0
        for (i in ok.indices) if (ok[i] != EMPTY && t - of[i] <= cfg.hitWindowMs && oc[i] > 0) n++
        if (!force && psize < 4096 && n * 2 > psize) return
        while (pcap * 7 < n * 20 + 10) pcap = pcap shl 1
        pkeys = LongArray(pcap) { EMPTY }; pcnt = IntArray(pcap); pfirst = LongArray(pcap); pseq = IntArray(pcap); psize = 0
        for (i in ok.indices) if (ok[i] != EMPTY && t - of[i] <= cfg.hitWindowMs && oc[i] > 0) { val s = pslot(ok[i]); pkeys[s] = ok[i]; pcnt[s] = oc[i]; pfirst[s] = of[i]; pseq[s] = os[i]; psize++ }
    }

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
            if (stateOf(e) == CellState.OCCUPIED) out.add(k to e)
        }
        return out
    }

    /**
     * Speckle neighbourhood radius (in cells) for a cell: 1 near the aircraft, growing with range (ceil(range / 5 m), max 8) because far returns are
     * cast on a sparser ray lattice (stride 2: ~0.04 m per metre of range between neighbouring hits), so a real far obstacle is NOT a solid blob.
     */
    fun speckleRadiusCells(key: Long): Int {
        if (!hasOrigin) return 1
        val dn = (VoxelKeys.idxN(key) - oN).toDouble(); val de = (VoxelKeys.idxE(key) - oE).toDouble(); val dd = (VoxelKeys.idxD(key) - oD).toDouble()
        val r = Math.sqrt(dn * dn + de * de + dd * dd) * cfg.cell
        return Math.ceil(r / 5.0).toInt().coerceIn(1, 8)
    }

    /** Occupied cells (keys) at [nowMs] that pass the speckle filter (>= [minNeighbours] other occupied cells within [speckleRadiusCells]). INT-1 snapshot/log/world view. */
    fun occupiedKeys(nowMs: Long, minNeighbours: Int = 1): LongArray {
        val occ = ArrayList<Long>()
        for (i in keys.indices) if (keys[i] != EMPTY && stateOf(eff(lo[i], ts[i], nowMs)) == CellState.OCCUPIED) occ.add(keys[i])
        if (minNeighbours <= 0) return occ.toLongArray()
        val B = 8
        fun bk(n: Int, e: Int, d: Int): Long = VoxelKeys.packIdx(Math.floorDiv(n, B), Math.floorDiv(e, B), Math.floorDiv(d, B))
        val buckets = HashMap<Long, ArrayList<Long>>()
        for (k in occ) buckets.getOrPut(bk(VoxelKeys.idxN(k), VoxelKeys.idxE(k), VoxelKeys.idxD(k))) { ArrayList() }.add(k)
        val out = ArrayList<Long>(occ.size)
        for (k in occ) {
            val n = VoxelKeys.idxN(k); val e = VoxelKeys.idxE(k); val d = VoxelKeys.idxD(k); val rc = speckleRadiusCells(k)
            val bn = Math.floorDiv(n, B); val be = Math.floorDiv(e, B); val bd = Math.floorDiv(d, B)
            var c = 0
            loop@ for (a in -1..1) for (b in -1..1) for (f in -1..1) {
                val lst = buckets[VoxelKeys.packIdx(bn + a, be + b, bd + f)] ?: continue
                for (o in lst) {
                    if (o == k) continue
                    if (Math.abs(VoxelKeys.idxN(o) - n) <= rc && Math.abs(VoxelKeys.idxE(o) - e) <= rc && Math.abs(VoxelKeys.idxD(o) - d) <= rc) { c++; if (c >= minNeighbours) break@loop }
                }
            }
            if (c >= minNeighbours) out.add(k)
        }
        return out.toLongArray()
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
    }
}
