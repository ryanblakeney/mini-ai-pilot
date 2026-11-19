package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import kotlin.math.floor
import kotlin.math.max

/**
 * PLAN-3Db step2b/2c (t_2875e54f): the FUSED fine-cell occupancy consumed by the planner's
 * trajectory-safety checks. STEP2C: which check may consume it is an EXPLICIT per-arm switch on
 * GridConfig — [com.ryan.dronerelay.pilot.map.GridConfig.fineInThinArm] (ThinBlobClearance, the
 * thin-blob smear envelope, DEFAULT FALSE: the 32-seed eval proved thin-arm fusion clogs corridors)
 * and [com.ryan.dronerelay.pilot.map.GridConfig.fineInCrashArm] (CrashEnvelope, the crash-contact
 * envelope, DEFAULT TRUE: this veto is what prevents pole crashes). When an arm's flag is off, the
 * caller skips the probe entirely — the thin arm even keeps its bare pre-2b presence trigger — and
 * when BOTH flags are off no fine-cell snapshot is built at all (zero disabled cost). Where a probe
 * does run, the occupancy a check certifies against is
 *   coarse OCCUPIED (0.25 m cube, as today)  OR  fine OCCUPIED (the cell's OWN 0.10 m cube),
 * so a candidate path point / trajectory that passes within the check's clearance margin of a
 * fine-only cell — a 5-12 cm pole the coarse grid smeared into a neighbouring cell the path
 * threaded at a claimed ~0.6 m clearance — is REJECTED.
 *
 * WHAT DELIBERATELY DOES NOT SEE THE FINE GRID (locked design, "A* stays 0.25 m"): RyanAstar's
 * lattice, cell classification and inflation, the route search, Scoring heuristics, BlobEnvelope,
 * BlindBandVeto and RyanSafeCheck all keep their exact coarse semantics — speed and the frozen
 * behaviour walls. `grid.query()` itself is UNTOUCHED (byte-identical coarse answers); the fine
 * cells enter ONLY through this object, so every pre-step2b coarse code path is unchanged.
 *
 * COST: one per-plan-cycle snapshot of the fine store (bounded near-field, ~7.5 m retention,
 * same epoch-cache idiom as CrashEnvelope.stateMemo / ThinBlobClearance.occMemo) bucketed into
 * 1 m blocks; a probe only visits the blocks overlapping its reach box and does one box-distance
 * computation per occupied fine cell found. With multi-res disabled ([RollingGrid.fine] null)
 * both probes return the "nothing near" sentinel in O(1) and both envelope objects behave
 * exactly like the frozen base.
 */
object FineFusion {
    private const val BLOCK_M = 1.0f          // bucket edge for fine-cell centres (BlobEnvelope bucket idiom)
    private const val EPS = 1e-5f             // inclusive-boundary convention, same as CrashEnvelope

    private var epoch = Long.MIN_VALUE
    private var epochGrid: GridView? = null
    private var present = false
    private var half = 0f                     // half the fine cell edge (volume half-extent)
    private val blocks = HashMap<Long, ArrayList<FloatArray>>()

    /** Drop the per-cycle cache (called from CrashEnvelope.invalidateMemo / ThinBlobClearance.invalidateMemo). */
    fun invalidate() { epoch = Long.MIN_VALUE; epochGrid = null; present = false; blocks.clear() }

    /** STEP2C gate for the ThinBlobClearance call site: O(1) cfg read, no snapshot, no cache touch. */
    fun thinArmEnabled(grid: GridView): Boolean = (grid as? RollingGrid)?.fine?.cfg?.fineInThinArm == true

    /** STEP2C gate for the CrashEnvelope call site: O(1) cfg read, no snapshot, no cache touch. */
    fun crashArmEnabled(grid: GridView): Boolean = (grid as? RollingGrid)?.fine?.cfg?.fineInCrashArm == true

    private fun ensure(grid: GridView, nowMs: Long) {
        if (epoch == nowMs && epochGrid === grid) return
        epoch = nowMs; epochGrid = grid; blocks.clear(); present = false
        val f = (grid as? RollingGrid)?.fine ?: return            // multi-res off / wrapped view: nothing to fuse
        // STEP2C: neither arm consumes the fine grid -> skip the snapshot entirely (zero disabled cost).
        if (!f.cfg.fineInThinArm && !f.cfg.fineInCrashArm) return
        present = true
        half = f.cfg.cell / 2f
        for ((key, _) in f.occupancySnapshot(nowMs)) {
            val c = VoxelKeys.centerOf(f.cfg, key)
            val bk = VoxelKeys.packIdx(floor(c[0] / BLOCK_M).toInt(), floor(c[1] / BLOCK_M).toInt(), floor(c[2] / BLOCK_M).toInt())
            blocks.getOrPut(bk) { ArrayList() }.add(c)
        }
    }

    /**
     * Squared EUCLIDEAN point -> fine-cell-VOLUME distance of the nearest OCCUPIED fine cell
     * within [reach] of the point (same cell-volume yardstick as CrashEnvelope / ThinBlobClearance),
     * or [Float.MAX_VALUE] when multi-res is disabled or no occupied fine cell reaches.
     */
    fun minDistSq(grid: GridView, n: Float, e: Float, d: Float, reach: Float, nowMs: Long): Float {
        if (reach <= 0f) return Float.MAX_VALUE
        ensure(grid, nowMs)
        if (!present) return Float.MAX_VALUE
        val trig = reach + 2f * half            // a cell volume reaching the point has its CENTRE within reach + cell
        var best = Float.MAX_VALUE
        val i0 = floor((n - trig) / BLOCK_M).toInt(); val i1 = floor((n + trig) / BLOCK_M).toInt()
        val j0 = floor((e - trig) / BLOCK_M).toInt(); val j1 = floor((e + trig) / BLOCK_M).toInt()
        val k0 = floor((d - trig) / BLOCK_M).toInt(); val k1 = floor((d + trig) / BLOCK_M).toInt()
        for (i in i0..i1) for (j in j0..j1) for (k in k0..k1) {
            val list = blocks[VoxelKeys.packIdx(i, j, k)] ?: continue
            for (c in list) {
                val gn = gap(c[0], n); val ge = gap(c[1], e); val gd = gap(c[2], d)
                val dsq = gn * gn + ge * ge + gd * gd
                if (dsq < best) { best = dsq; if (best == 0f) return 0f }
            }
        }
        return best
    }

    /** True when some occupied fine cell VOLUME lies within [radius] (inclusive) of the point. */
    fun blocked(grid: GridView, n: Float, e: Float, d: Float, radius: Float, nowMs: Long): Boolean =
        minDistSq(grid, n, e, d, radius, nowMs) <= radius * radius + EPS

    private fun gap(c: Float, p: Float): Float = max(max((c - half) - p, p - (c + half)), 0f)
}
