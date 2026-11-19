package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.sqrt

/**
 * FIX 7b (t_bd5a3add, smoke19/20/21 seed 5000): thin-map-blob SMEAR-aware clearance — ONE rule
 * shared by the commit gate (PilotPlanner) and the A* inflation (RyanAstar), so the search never
 * threads lanes the commit gate will forever veto (the smoke19/21 crawl-paralysis class).
 *
 * WHY: the 0.25 m grid + 4x4 block-median depth provably DISPLACES THIN structures: a 12 cm true
 * pole maps as a smeared OCC blob 0.34-0.7 m off truth, while a >= 1 m thick wall cannot be
 * displaced meaningfully. CrashEnvelope (per-cell) and BlobEnvelope (FIX 6 closing) certify lanes
 * hugging the smeared blob at 0.65 from mapped cells — yet a 0.5 m map error puts those lanes
 * INSIDE 0.65 of the true surface (smoke19/20 gt_min ~0.02, gt_viol 25+; the committed points sat
 * 0.78-0.90 m from every mapped cell). A thick blob has the map's full quantization guarantee;
 * a thin blob must carry the whole SMEAR budget instead: around it the required clearance is
 * crashContactM + SMEAR_MARGIN_M (0.65 + 0.45 = 1.10 at the live margin), measured as EUCLIDEAN
 * point -> OCC cell VOLUME (the same measurement the GT monitor / CrashEnvelope use, so gate and
 * verdict stay on one yardstick).
 *
 * THIN, precisely (per the locked design): a connected 8-neigh OCC region WITHIN ONE down-layer
 * (the planning slice band — the gate checks every layer its radius reaches, so full vertical
 * extent is covered per layer) whose maximum inscribed axis-aligned thickness is <= 3 cells
 * (0.75 m). Thickness at cell c = min(N-run, E-run) — the longest OCC runs through c along the
 * north and east axes (capped at 4 = the thick witness); the region's thickness is the max over
 * its cells. 1-3-cell wall stubs and single/double-cell smear columns classify THIN; a 4+-cell
 * (>= 1.0 m) cluster is THICK and keeps exactly the pre-FIX-7 behavior (0.65 per-cell + the
 * unchanged FIX 6 closing). Diagonal runs are NOT measured — the estimate is conservative toward
 * THIN for diagonal masses (more clearance demanded, never less). A region whose BFS exceeds
 * MAX_COMPONENT cells is declared THICK (documented cap: absurd snake-like exceptions get the
 * pre-FIX behavior; the smear-blob class is 1-40 cells).
 *
 * COST: per probed point, a (2r/cell+1)^3 window of hash lookups ONLY when a cheap presence
 * bucket (same idiom as BlobEnvelope) says raw OCC lies within r + cell of the point; per probed
 * cell the BFS component visit is O(component x (8 + run caps)) hash lookups, computed at most
 * once per cell per cycle (epoch = the injected nowMs clock, single planner thread — the
 * BlobEnvelope caching idiom), memo-propagated to every cell the BFS touched so all probes near
 * one blob are O(1) after the first.
 */
object ThinBlobClearance {
    /** Extra clearance demanded around THIN map blobs — the grid's measured thin-structure
     *  displacement budget (smoke21: 0.34-0.7 m smear of 12 cm poles; 0.45 m = the locked value). */
    const val SMEAR_MARGIN_M = 0.45f
    /** Max inscribed thickness (cells) that still counts as THIN. */
    const val THIN_MAX_CELLS = 3
    /** BFS visit cap: components bigger than this are declared THICK (see class doc). */
    const val MAX_COMPONENT = 400
    private const val BUCKET = 4           // fine cells per presence-bucket edge (1 m at 0.25 m cells)
    private const val EPS = 1e-5f          // inclusive-boundary convention, same as CrashEnvelope

    /** The clearance a thin blob demands at this crashContactM. */
    fun requiredM(crashContactM: Float): Float = crashContactM + SMEAR_MARGIN_M

    /**
     * p3dc (PLAN-3Db finding 3 + FOL-1 attribution 2-3): the RANGE-DEPENDENT smear budget at probe
     * distance d — [SmearRamp.nearM] for d <= nearD, [SmearRamp.fullM] for d >= fullD, linear in
     * between (pure; clamped at both ends). The SmearRamp constructor enforces slope < 1, hence
     * g(d) := d - smearMarginM(d) is STRICTLY INCREASING: the violation predicate
     * V(d) := d <= crashContactM + smearMarginM(d, ramp) is an initial interval of d, so a probe
     * that scans only the NEAREST thin cell volume stays EXACT (point dirty iff V(min_d); unit-proved
     * in Plan3dSmearRampTest).
     */
    fun smearMarginM(d: Float, ramp: SmearRamp): Float =
        ramp.nearM + (ramp.fullM - ramp.nearM) * ((d - ramp.nearD) / (ramp.fullD - ramp.nearD)).coerceIn(0f, 1f)

    /** p3dc: the clearance a thin blob at probe distance d demands under this ramp (crashContactM + smearMarginM). */
    fun requiredM(crashContactM: Float, d: Float, ramp: SmearRamp): Float = crashContactM + smearMarginM(d, ramp)

    private var epoch = Long.MIN_VALUE
    private var epochGrid: GridView? = null
    private val thinMemo = HashMap<Long, Boolean>()     // cell key -> thin flag (propagated per component)
    private val buckets = HashMap<Long, Boolean>()     // 1 m super-cell OCC presence
    // FIX 10 (D3 perf): memoized per-cell OCC presence (same per-cycle cache idiom, and the top
    // battery cost at 53-83 ms/cycle — the point window re-probes ~1000 cells per sample and the
    // neighbouring samples share almost all of them). Pure caching of grid.query at cell centres;
    // cleared on every clock tick AND grid-instance change, so no aliasing is possible.
    private val occMemo = HashMap<Long, Boolean>(4096)

    private fun occCell(grid: GridView, i: Int, j: Int, k: Int, nowMs: Long, cell: Float): Boolean {
        if (epoch != nowMs || epochGrid !== grid) {
            thinMemo.clear(); buckets.clear(); occMemo.clear(); epoch = nowMs; epochGrid = grid
        }
        val key = key3(k, i, j)
        occMemo[key]?.let { return it }
        val occ = grid.query((i + 0.5f) * cell, (j + 0.5f) * cell, (k + 0.5f) * cell, nowMs) == CellState.OCCUPIED
        occMemo[key] = occ
        return occ
    }

    /**
     * FIX 10: drop every per-cycle cache (thin/bucket/occ) — called by PilotPlanner at each
     * planDetailed entry so grid mutations that do NOT advance the injected clock are visible to
     * the next cycle (same guard rationale as CrashEnvelope.invalidateMemo). NOTE: this also
     * hardens the pre-existing thinMemo/bucket epoch guard against that hazard.
     */
    fun invalidateMemo() { thinMemo.clear(); buckets.clear(); occMemo.clear(); epoch = Long.MIN_VALUE; epochGrid = null; FineFusion.invalidate() }

    /** True when NO point of [pts] violates the thin-blob clearance (p3dc: optional ramp, see pointClear). */
    fun polylineClear(grid: GridView, pts: List<RoutePoint>, crashContactM: Float, nowMs: Long, cell: Float, ramp: SmearRamp? = null): Boolean {
        for (p in pts) if (!pointClear(grid, p.north, p.east, p.down, crashContactM, nowMs, cell, ramp)) return false
        return true
    }

    /**
     * True when the point keeps requiredM(crashContactM) from every THIN OCC blob near it (thick
     * blobs are not this rule's business — CrashEnvelope/BlobEnvelope already cover them at the
     * normal margin). Degenerate configs (crashContactM <= 0 = envelope OFF) always return true,
     * keeping every frozen envelope-off suite byte-identical.
     *
     * p3dc [ramp]: null (DEFAULT — every frozen call site) executes EXACTLY the pre-ramp comparison
     * `minThinDistanceSqToThin > r*r + EPS` (byte-identical verdicts). Non-null applies the
     * range-dependent budget at the FIXED POINT of the predicate: the point is dirty iff
     * minDist <= requiredM(crashContactM, minDist, ramp), evaluated on the raw squared distance
     * returned by minThinDistanceSqToThin (window bound rMax = crashContactM + ramp.fullM). Because
     * g(d) = d - smearMarginM(d) is strictly increasing (SmearRamp slope < 1), V(min_d) holds iff
     * V(d') holds for ANY d', so examining only the nearest thin cell volume is EXACT — no rescan.
     * The comparison stays in squared space (minSq vs requiredM(sqrt(minSq))^2, no distance-rounding
     * round-trips beyond the single sqrt); EPS sits on the MOVE-FAVORABLE side (`minSq > reqSq - EPS`)
     * because the ramp's whole purpose is re-admitting knife-edge legal corridors — and the crash
     * class stays closed either way: the near floor crashContactM + ramp.nearM > crashContactM with a
     * strict margin (0.80 vs 0.65 at the eval constants), far beyond any 1e-5 float tolerance.
     */
    fun pointClear(grid: GridView, n: Float, e: Float, d: Float, crashContactM: Float, nowMs: Long, cell: Float, ramp: SmearRamp? = null): Boolean {
        if (crashContactM <= 0f) return true
        if (ramp == null) {
            // FIX 17 refactor: the window scan moved into minThinDistanceSqToThin; pointClear is now
            // exactly `a thin blob reaches the point`, i.e. min squared point->cell-VOLUME distance
            // within requiredM — identical window, thin classification, presence trigger, EPS and
            // per-cycle memoization as before, so every frozen ThinBlobClearance/pilot result is
            // bit-for-bit the same verdict.
            return minThinDistanceSqToThin(grid, n, e, d, crashContactM, nowMs, cell) > requiredM(crashContactM).let { it * it } + EPS
        }
        val minSq = minThinDistanceSqToThin(grid, n, e, d, crashContactM, nowMs, cell, ramp)
        if (minSq == Float.MAX_VALUE) return true
        val req = requiredM(crashContactM, sqrt(minSq), ramp)
        return minSq > req * req - EPS
    }

    /**
     * FIX 17 (t_bd5a3add, eval_full5 5020/5030 permanent thin-arm stall): the squared EUCLIDEAN
     * distance from the point to the nearest THIN OCC cell VOLUME within requiredM(crashContactM)
     * of it (same cell-VOLUME measurement yardstick as pointClear), or the sentinel
     * [Float.MAX_VALUE] when no thin blob reaches within requiredM (thick clusters and raw-OCC
     * presence outside the thin rule's business never contribute). Same presence trigger, window,
     * thin classification and per-cycle memoization as pointClear (which is now `result > r*r`).
     * Consumed by the PilotPlanner thinPoseEscape policy ONLY (the ThinBlobClearance semantics
     * themselves — one rule shared with RyanAstar — are unchanged).
     *
     * p3dc [ramp]: null keeps the flat window bound r = requiredM(crashContactM) EXACTLY as before.
     * Non-null widens the scan WINDOW / presence trigger / FineFusion probe reach to
     * rMax := crashContactM + ramp.fullM (>= the flat 1.10 upper bound whenever ramp.fullM >= 0.45;
     * at the eval constants rMax == 0.65 + 0.45 == 1.10 EXACTLY, so even the scan window is
     * unchanged at eval defaults). The returned VALUE semantics are unchanged either way: raw
     * squared point->thin-cell-VOLUME distance (or Float.MAX_VALUE when nothing thin reaches the
     * window) — the FIX 17 non-approach consumer compares raw squared distances and must never see a
     * ramp-altered value, only a (possibly) wider scan bound.
     */
    fun minThinDistanceSqToThin(grid: GridView, n: Float, e: Float, d: Float, crashContactM: Float, nowMs: Long, cell: Float, ramp: SmearRamp? = null): Float {
        if (crashContactM <= 0f) return Float.MAX_VALUE
        if (epoch != nowMs || epochGrid !== grid) {
            thinMemo.clear(); buckets.clear(); occMemo.clear(); epoch = nowMs; epochGrid = grid
        }
        // p3dc: ramp==null -> frozen flat r; ramp!=null -> window bound rMax = crashContactM +
        // ramp.fullM (the max the ramp can ever require, so a violating blob is always inside the scan).
        val r = if (ramp == null) requiredM(crashContactM) else crashContactM + ramp.fullM
        // PLAN-3Db step2c: the thin arm consumes the fine grid ONLY when cfg.fineInThinArm (DEFAULT
        // FALSE — the 32-seed eval proved fine-as-thin fusion clogs corridors: stuck 9 -> 20 with
        // >1 m true clearance). Disabled -> the probe is SKIPPED (zero cost, not even a sentinel
        // read) and the verdict + presence trigger below are byte-identical to the pre-2b coarse rule.
        val fineSq = if (FineFusion.thinArmEnabled(grid)) FineFusion.minDistSq(grid, n, e, d, r, nowMs) else Float.MAX_VALUE
        // Presence trigger: a thin blob cell whose VOLUME reaches the point has its CENTRE within
        // r + cell of it per axis; sweep 1 m buckets over that bounding box (cheap, cached).
        val trig = r + cell
        val kLo = floor((d - r) / cell).toInt(); val kHi = floor((d + r) / cell).toInt()
        if (!rawNear(grid, n, e, d, kLo, kHi, trig, nowMs, cell) && fineSq == Float.MAX_VALUE) return Float.MAX_VALUE
        val r2 = r * r + EPS
        val i0 = floor(n / cell).toInt(); val j0 = floor(e / cell).toInt()
        val rad = (r / cell).toInt() + 1
        var minSq = fineSq
        for (k in kLo..kHi) {
            val gd = max(max(k * cell - d, d - (k + 1) * cell), 0f)
            val gd2 = gd * gd
            if (gd2 > r2) continue
            for (di in -rad..rad) {
                val i = i0 + di
                val gn = max(max(i * cell - n, n - (i + 1) * cell), 0f); val gn2 = gn * gn
                for (dj in -rad..rad) {
                    val j = j0 + dj
                    val ge = max(max(j * cell - e, e - (j + 1) * cell), 0f)
                    val distSq = gn2 + ge * ge + gd2
                    if (distSq > r2 || distSq >= minSq) continue
                    if (!occCell(grid, i, j, k, nowMs, cell)) continue
                    if (thinAt(grid, i, j, k, nowMs, cell)) {
                        minSq = distSq
                        if (minSq == 0f) return 0f
                    }
                }
            }
        }
        return minSq
    }

    /**
     * True when the OCCUPIED cell (i,j,k) belongs to a THIN per-layer blob. Per-cycle memoized;
     * the BFS verdict is propagated to every cell the search touched, so repeated probes of one
     * blob cost O(1).
     */
    fun thinAt(grid: GridView, i: Int, j: Int, k: Int, nowMs: Long, cell: Float): Boolean {
        val root = key3(k, i, j)
        thinMemo[root]?.let { return it }
        if (!occCell(grid, i, j, k, nowMs, cell)) return true
        // BFS over the 8-neigh OCC component within the layer, capped at MAX_COMPONENT.
        val queue = ArrayList<Long>(64)
        val visited = HashSet<Long>(128)
        queue.add(root); visited.add(root)
        var head = 0
        var thick = false
        while (head < queue.size) {
            val cellKey = queue[head]; head++
            val ci = unpackI(cellKey); val cj = unpackJ(cellKey); val ck = unpackK(cellKey)
            if (thickAtCell(grid, ci, cj, ck, nowMs, cell) || queue.size > MAX_COMPONENT) { thick = true; break }
            for (di in -1..1) for (dj in -1..1) {
                if (di == 0 && dj == 0) continue
                val ni = ci + di; val nj = cj + dj
                val nkey = key3(ck, ni, nj)
                if (!visited.add(nkey)) continue
                if (occCell(grid, ni, nj, ck, nowMs, cell)) queue.add(nkey)
            }
        }
        val thin = !thick
        for (key in queue) thinMemo[key] = thin
        return thin
    }

    /**
     * THICK witness at cell (i,j,k): the longest OCC runs through the cell along the north and
     * east axes (counted up to THIN_MAX_CELLS+1) are BOTH > THIN_MAX_CELLS. Axis-aligned only —
     * see class doc for the diagonal conservatism statement.
     */
    private fun thickAtCell(grid: GridView, i: Int, j: Int, k: Int, nowMs: Long, cell: Float): Boolean {
        val need = THIN_MAX_CELLS + 1
        if (runLen(grid, i, j, k, 1, 0, nowMs, cell) < need) return false
        return runLen(grid, i, j, k, 0, 1, nowMs, cell) >= need
    }

    /** Consecutive OCC cells through (i,j,k) along (di,dj), counted up to 2*THIN_MAX_CELLS+1. */
    private fun runLen(grid: GridView, i: Int, j: Int, k: Int, di: Int, dj: Int, nowMs: Long, cell: Float): Int {
        var len = 1
        for (s in 1..THIN_MAX_CELLS) {
            if (occCell(grid, i + di * s, j + dj * s, k, nowMs, cell)) len++ else break
        }
        for (s in 1..THIN_MAX_CELLS) {
            if (occCell(grid, i - di * s, j - dj * s, k, nowMs, cell)) len++ else break
        }
        return len
    }

    // --- presence bucket (1 m super-cells), BlobEnvelope idiom ---

    private fun rawNear(grid: GridView, n: Float, e: Float, d: Float, kLo: Int, kHi: Int, trig: Float, nowMs: Long, cell: Float): Boolean {
        val bLo = Math.floorDiv(floor((n - trig) / cell).toInt(), BUCKET)
        val bHi = Math.floorDiv(floor((n + trig) / cell).toInt(), BUCKET)
        val cLo = Math.floorDiv(floor((e - trig) / cell).toInt(), BUCKET)
        val cHi = Math.floorDiv(floor((e + trig) / cell).toInt(), BUCKET)
        for (bi in bLo..bHi) for (bj in cLo..cHi) for (k in kLo..kHi) {
            if (bucket(grid, k, bi, bj, nowMs, cell)) return true
        }
        return false
    }

    private fun bucket(grid: GridView, k: Int, bi: Int, bj: Int, nowMs: Long, cell: Float): Boolean {
        val key = key3(k, bi, bj)
        buckets[key]?.let { return it }
        var hit = false
        outer@ for (u in 0 until BUCKET) {
            val i = bi * BUCKET + u
            val cn = (i + 0.5f) * cell
            for (v in 0 until BUCKET) {
                val j = bj * BUCKET + v
                if (occCell(grid, i, j, k, nowMs, cell)) { hit = true; break@outer }
            }
        }
        buckets[key] = hit
        return hit
    }

    // --- key pack (same 21-bit-per-axis layout as the map key space) ---
    private fun key3(k: Int, i: Int, j: Int): Long {
        val b = 1 shl 20
        return ((i + b).toLong() shl 42) or ((j + b).toLong() shl 21) or (k + b).toLong()
    }
    private fun unpackI(key: Long): Int = ((key shr 42).toInt() and ((1 shl 21) - 1)) - (1 shl 20)
    private fun unpackJ(key: Long): Int = ((key shr 21).toInt() and ((1 shl 21) - 1)) - (1 shl 20)
    private fun unpackK(key: Long): Int = (key.toInt() and ((1 shl 21) - 1)) - (1 shl 20)
}
