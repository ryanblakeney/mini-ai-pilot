package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridView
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

    /** True when NO point of [pts] has OCC space within [radius] metres. */
    fun polylineClear(grid: GridView, pts: List<RoutePoint>, radius: Float, nowMs: Long, cell: Float): Boolean {
        for (p in pts) if (!pointClear(grid, p.north, p.east, p.down, radius, nowMs, cell)) return false
        return true
    }

    /** True when the point keeps [radius] metres from every OCCUPIED cell VOLUME (exact test). */
    fun pointClear(grid: GridView, n: Float, e: Float, d: Float, radius: Float, nowMs: Long, cell: Float): Boolean {
        if (radius <= 0f) return true
        val r2 = radius * radius + 1e-5f                     // inclusive, matching the step-(d) eps convention
        val qn = n / cell; val qe = e / cell; val qd = d / cell
        val in0 = floor(qn).toInt(); val ie0 = floor(qe).toInt(); val id0 = floor(qd).toInt()
        val rc = radius / cell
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
                if (qe2 <= r2) {
                    var k = dLo
                    while (k <= dHi) {
                        val c0 = (id0 + k) * cell; val gd = max(max(c0 - d, d - (c0 + cell)), 0f)
                        if (qe2 + gd * gd <= r2 && grid.query(a0 + cell / 2f, b0 + cell / 2f, c0 + cell / 2f, nowMs) == CellState.OCCUPIED) return false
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
