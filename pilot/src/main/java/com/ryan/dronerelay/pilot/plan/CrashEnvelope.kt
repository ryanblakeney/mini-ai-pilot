package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.map.VoxelKeys
import kotlin.math.floor
import kotlin.math.max

/**
 * PLAN-3D round 6: the crash-contact envelope.
 *
 * WHY: the PLAN-3D eval verdict calls a CRASH when the true pose point sits closer than the
 * twin's DRONE_CONTACT_M (0.65 m) to any spawned box AABB, but the step-(d) hard rule only
 * rejects OCC cell centres sitting ON the primitive's inflated cell list, and the 91f0a12
 * start-bubble relaxation lets candidates pass with a per-sample "outside OCC" backstop —
 * live seeds 5000-5003 committed paths that grazged boxes at 0.1-0.7 m and were judged
 * crashed. The commit gate built on this object closes that hole: a candidate commits only
 * if every sampled world point of its FULL primitive polyline keeps `cfg.crashContactM`
 * from OCC space.
 *
 * DEFINITION OF "OCC SPACE" AND HONEST COVERAGE GUARANTEE:
 *  - OCC space = the UNION OF OCCUPIED CELL VOLUMES (the mapped obstacle volume), and the
 *    test is EXACT w.r.t. it: the per-axis window below covers every cell whose volume can
 *    reach within the radius and the grid is queried only for cells whose box is already
 *    within it — no more and no less (a centre-based test was rejected first: at a mapped
 *    corner a point 0.48 m from the true AABB is >= 0.65 m from every cell CENTRE, which
 *    let gap-corner grazes through the 0.55 m fixture assertion);
 *  - only what the map actually KNOWS as OCCUPIED counts: UNKNOWN cells (fog, decayed
 *    evidence, outside the ring) guarantee NOTHING;
 *  - versus the TRUE spawned-box AABB: for cell-tiled geometry (every fixture box, any box
 *    whose faces land on cell boundaries) the guarantee is exactly crashContactM from the
 *    true surface. For a live box mapped by depth hits, the occupied cell face sticks out
 *    of the true surface by the surface's sub-cell offset (0 .. ~0.275 m with the 0.025 m
 *    HIT_MARGIN probe, ~0.125 m typical), so the true-AABB guarantee is
 *    crashContactM - that quantisation (typically ~0.5 m at 0.65, worst ~0.37 one face,
 *    less at two-face corners), NEVER more than crashContactM. The fixture tests assert the
 *    TRUE point->AABB distance they measure, not the cell-space margin.
 *
 * COST: per sampled point the window holds (2rc+3)^3 cell boxes with rc = r/cell, but only
 * the ~4/3*pi*(r+halfCell)^3 cells actually within r reach the hash lookup (~125 for
 * r = 0.65 on 0.25 m cells) and the check early-exits on the first violation. PilotPlanner
 * envelope-checks every motion survivor until one commits: measured worst cases with the
 * envelope ON are 0.93 ms/tick mean in a crowded field and 0.28 ms/tick when every
 * survivor is rejected — inside the <3 ms eval plan-mean budget and the 30 ms phone budget.
 */
object CrashEnvelope {

    // FIX 10 (D3 perf, t_bd5a3add smoke23): per-epoch cell-state memo (the ThinBlobClearance
    // thinMemo / BlobEnvelope chunk caching idiom — single planner thread, the grid is immutable
    // inside one plan cycle and every query here sits on a cell CENTRE). Pure caching of
    // grid.query results keyed by the cell index triple; cleared whenever the injected clock
    // advances or a different grid instance is probed, so cross-cycle/cross-grid aliasing is
    // impossible. Measured (probeGateBatteryProfile): this gate = crash 27-39 ms and fog 52-67 ms
    // per all-reject cycle at ~6400 OCC cells; the annulus/fan-out probes hammer the same cells
    // (neighbouring polyline samples share windows) and the exp()-based decay-eff evaluation in
    // RollingGrid.query dominates the saved calls.
    private var memoEpoch = Long.MIN_VALUE
    private var memoGrid: GridView? = null
    private val stateMemo = HashMap<Long, CellState>(4096)

    private fun cellState(grid: GridView, i: Int, j: Int, k: Int, nowMs: Long, cell: Float): CellState {
        if (memoEpoch != nowMs || memoGrid !== grid) {
            stateMemo.clear(); memoEpoch = nowMs; memoGrid = grid
        }
        val key = VoxelKeys.packIdx(i, j, k)
        // containsKey-free probe: HashMap.get returns null only on miss (CellState values are non-null)
        return stateMemo[key] ?: grid.query((i + 0.5f) * cell, (j + 0.5f) * cell, (k + 0.5f) * cell, nowMs)
            .also { stateMemo[key] = it }
    }

    /**
     * FIX 10: drop the cycle cache. The planner calls this at the top of every planDetailed so a
     * caller that MUTATES the grid without advancing the injected clock (Plan3dGateGroundTest's
     * clearGroundPlane idiom) can never be served stale state by the epoch guard alone.
     */
    fun invalidateMemo() { stateMemo.clear(); memoEpoch = Long.MIN_VALUE; memoGrid = null; FineFusion.invalidate() }

    /** True when NO point of [pts] has OCC space within [radius] metres. */
    fun polylineClear(grid: GridView, pts: List<RoutePoint>, radius: Float, nowMs: Long, cell: Float, cs: CSpaceExpander? = null): Boolean {
        for (p in pts) if (!pointClear(grid, p.north, p.east, p.down, radius, nowMs, cell, cs)) return false
        return true
    }

    /**
     * True when the point keeps [radius] metres from every OCCUPIED cell VOLUME (exact test).
     *
     * PLAN-3Db step3 (`cs`, null = byte-identical frozen path): when a [CSpaceExpander] is given,
     * every OCCUPIED CELL's blocking radius grows with its horizontal distance from the expander's
     * origin (the drone) — the coarse-occupancy C-space inflation r(d) applied per occupied cell
     * CENTRE at scan time (max(radius, r(d)) — never below the caller's fixed margin). The window
     * is sized to max(radius, cs.maxRadius) so every cell that can reach is visited; nothing else
     * changes (fine-cell crash arm, fog arm, thin arm all untouched).
     */
    fun pointClear(grid: GridView, n: Float, e: Float, d: Float, radius: Float, nowMs: Long, cell: Float, cs: CSpaceExpander? = null): Boolean {
        if (radius <= 0f && cs == null) return true
        // PLAN-3Db step2c: the crash arm KEEPS the fused fine-cell veto (cfg.fineInCrashArm, DEFAULT
        // TRUE) — this is the arm the eval proved prevents pole crashes: OCCUPIED fine cells (the
        // near-field 0.10 m grid, RollingGrid.fine) count as obstacles of their OWN cell volume at
        // this same margin. Flag off or multi-res disabled => O(1) skip, the verdict is the frozen base.
        if (FineFusion.crashArmEnabled(grid) && FineFusion.blocked(grid, n, e, d, radius, nowMs)) return false
        val r2 = radius * radius + 1e-5f                     // inclusive, matching the step-(d) eps convention
        val winR = if (cs != null) max(radius, cs.maxRadius) else radius   // window bound (== radius frozen path)
        val winR2 = winR * winR + 1e-5f
        val qn = n / cell; val qe = e / cell; val qd = d / cell
        val in0 = floor(qn).toInt(); val ie0 = floor(qe).toInt(); val id0 = floor(qd).toInt()
        val rc = winR / cell
        // The box of cell i+k spans [(i+k)c, (i+k+1)c); its axis gap to the point is
        // max((i+k)c - p, p - (i+k+1)c, 0), so only k in [q - rc - 1, q + rc] can contribute.
        val nLo = ceilI(qn - in0 - rc - 1f); val nHi = floorI(qn - in0 + rc)
        val eLo = ceilI(qe - ie0 - rc - 1f); val eHi = floorI(qe - ie0 + rc)
        val dLo = ceilI(qd - id0 - rc - 1f); val dHi = floorI(qd - id0 + rc)
        var i = nLo
        while (i <= nHi) {
            val a0 = (in0 + i) * cell; val gn = max(max(a0 - n, n - (a0 + cell)), 0f); val qn2 = gn * gn
            var j = eLo
            while (j <= eHi) {
                val b0 = (ie0 + j) * cell; val ge = max(max(b0 - e, e - (b0 + cell)), 0f); val qe2 = qn2 + ge * ge
                if (qe2 <= winR2) {
                    var k = dLo
                    while (k <= dHi) {
                        val c0 = (id0 + k) * cell; val gd = max(max(c0 - d, d - (c0 + cell)), 0f)
                        val vol2 = qe2 + gd * gd
                        // frozen path (cs == null): `vol2 <= r2` exactly as before, same order.
                        // cs != null: additionally blocked when the range-inflated radius of THIS
                        // cell (its centre a0/cell, b0/cell — horizontal d per the design) reaches.
                        if ((vol2 <= r2 || (cs != null && vol2 <= cs.effectiveSq(radius, a0 + cell / 2f, b0 + cell / 2f))) &&
                            cellState(grid, in0 + i, ie0 + j, id0 + k, nowMs, cell) == CellState.OCCUPIED) return false
                        k++
                    }
                }
                j++
            }
            i++
        }
        return true
    }

    /**
     * FIX 3 (t_bd5a3add, smoke16 seed 5000): "fog touching a known obstacle" is NOT committable.
     *
     * WHY: A* passes UNKNOWN fog at unknownCostFactor 3.0 (admissible-fog design) and live seed
     * 5000 aimed at a ~0.75 m gap that read UNKNOWN at plan time between partially-mapped pole
     * columns; the gap materialized (6 UNKNOWN-cycle rejections visible after commitment) only
     * AFTER the commit and the swept box clipped a pole axis (crash box_contact gt_min=0.411).
     * CrashEnvelope can only certify KNOWN occupancy, so motion committed into fog that touches
     * mapped obstacles was never certifiable in the first place.
     *
     * RULE: a point is blocked when it sits within [radius] of an UNKNOWN cell whose 8 horizontal
     * neighbours (same down-layer, +/-1 cell in north/east, including diagonals) contain at least
     * one OCCUPIED cell. UNKNOWN far from any mapped obstacle (open fog) stays passable by
     * design — dead-end escapes across open fog must keep working (see the fogBlock/fogLane
     * fixtures). The check is EXACT w.r.t. that rule: scanning OCCUPIED cells within
     * radius + cell*sqrt2 horizontally suffices because any hostile UNKNOWN U within radius of
     * the point shares its layer with an OCCUPIED 8-neighbour at most cell*sqrt2 further.
     *
     * COST: same window order as pointClear (the horizontal radius grows by ~1.4 cells), and
     * the 8-neighbour fan-out only runs on cells that actually read OCCUPIED (sparse), only for
     * candidates the CrashEnvelope gate already let through.
     */
    fun polylineHostileFogClear(grid: GridView, pts: List<RoutePoint>, radius: Float, nowMs: Long, cell: Float, certifiedClearFromOcc: Float = -1f): Boolean {
        for (p in pts) if (!pointHostileFogClear(grid, p.north, p.east, p.down, radius, nowMs, cell, certifiedClearFromOcc)) return false
        return true
    }

    /**
     * True when the point keeps [radius] metres from every UNKNOWN cell that is 8-adjacent to
     * an OCCUPIED cell.
     *
     * `certifiedClearFromOcc` fast path: when the caller has JUST proven the point keeps that
     * radius from OCC space (PilotPlanner runs CrashEnvelope.pointClear/polylineClear on the
     * same points, same grid tick, immediately before), no OCCUPIED cell volume can lie within
     * it, so the scan skips querying the inner sphere entirely and only sweeps the annulus
     * (certifiedClearFromOcc, radius + cell*sqrt2]. Identical result to the full scan whenever
     * the certificate holds (that is exactly the commit-gate order); default -1 = no certificate,
     * scan everything.
     */
    fun pointHostileFogClear(grid: GridView, n: Float, e: Float, d: Float, radius: Float, nowMs: Long, cell: Float, certifiedClearFromOcc: Float = -1f): Boolean {
        if (radius <= 0f) return true
        val r2 = radius * radius + 1e-5f                  // inclusive, same convention as pointClear
        val ci2 = if (certifiedClearFromOcc > 0f) certifiedClearFromOcc * certifiedClearFromOcc + 1e-5f else -1f
        val rx = radius + cell * 1.4142135f               // horizontal reach to the OCCUPIED owner of a hostile fog cell
        val rx2 = rx * rx + 1e-5f
        val qn = n / cell; val qe = e / cell; val qd = d / cell
        val in0 = floor(qn).toInt(); val ie0 = floor(qe).toInt(); val id0 = floor(qd).toInt()
        val rcx = rx / cell
        val rcz = radius / cell                           // the hostile UNKNOWN shares its layer with its OCCUPIED neighbour
        val nLo = ceilI(qn - in0 - rcx - 1f); val nHi = floorI(qn - in0 + rcx)
        val eLo = ceilI(qe - ie0 - rcx - 1f); val eHi = floorI(qe - ie0 + rcx)
        val dLo = ceilI(qd - id0 - rcz - 1f); val dHi = floorI(qd - id0 + rcz)
        var i = nLo
        while (i <= nHi) {
            val a0 = (in0 + i) * cell; val gn = max(max(a0 - n, n - (a0 + cell)), 0f); val gn2 = gn * gn
            var j = eLo
            while (j <= eHi) {
                val b0 = (ie0 + j) * cell; val ge = max(max(b0 - e, e - (b0 + cell)), 0f); val h2 = gn2 + ge * ge
                if (h2 <= rx2) {
                    var k = dLo
                    while (k <= dHi) {
                        val c0 = (id0 + k) * cell; val gd = max(max(c0 - d, d - (c0 + cell)), 0f); val gd2 = gd * gd
                        if (gd2 <= r2) {
                            val ccN = a0 + cell / 2f; val ccE = b0 + cell / 2f; val ccD = c0 + cell / 2f
                            if (h2 + gd2 > ci2 && cellState(grid, in0 + i, ie0 + j, id0 + k, nowMs, cell) == CellState.OCCUPIED) {
                                var di = -1
                                while (di <= 1) {
                                    var dj = -1
                                    while (dj <= 1) {
                                        if (di != 0 || dj != 0) {
                                            val un = ccN + di * cell; val ue = ccE + dj * cell
                                            val ugn = max(max((un - cell / 2f) - n, n - (un + cell / 2f)), 0f)
                                            val uge = max(max((ue - cell / 2f) - e, e - (ue + cell / 2f)), 0f)
                                            if (ugn * ugn + uge * uge + gd2 <= r2 &&
                                                cellState(grid, in0 + i + di, ie0 + j + dj, id0 + k, nowMs, cell) == CellState.UNKNOWN) return false
                                        }
                                        dj++
                                    }
                                    di++
                                }
                            }
                        }
                        k++
                    }
                }
                j++
            }
            i++
        }
        return true
    }

    // Window bounds carry a 1e-3-cell slack so boundary-touching cells are never dropped by float noise.
    private fun ceilI(v: Float): Int = kotlin.math.ceil(v - 1e-3f).toInt()
    private fun floorI(v: Float): Int = floor(v + 1e-3f).toInt()
}
