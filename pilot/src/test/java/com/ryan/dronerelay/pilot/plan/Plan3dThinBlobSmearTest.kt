package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.plan3d.Box
import com.ryan.dronerelay.pilot.plan3d.minBoxClearance
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.floor

/**
 * FIX 7b (t_bd5a3add, smoke19/20/21 seed 5000): THIN-map-blob SMEAR-aware clearance.
 *
 * LIVE EVIDENCE: the 0.25 m grid + 4x4 block-median depth maps a 12 cm true pole as a THIN OCC
 * blob displaced 0.34-0.7 m off truth (smoke21: 0.25 m quantization + angle smear). Committed
 * lanes hugging the smeared blob honored 0.65 per-cell (and even the FIX 6 solid-blob closing,
 * whose 2x2 smear column stays itself under closing) yet crossed the TRUE pole inside 0.65
 * (smoke19/20 gt_min ~0.02, gt_viol 25+). A thin map structure carries the whole smear error
 * budget; a thick (>=4-cell) cluster cannot hide a 12 cm pole inside itself the same way.
 *
 * RULE (one clearance for commit gate AND A* inflation): around a THIN blob — a per-layer
 * 8-connected OCC region whose max axis-aligned inscribed thickness is <= 3 cells (0.75 m) —
 * the required clearance is crashContactM + 0.45 SMEAR (1.10 at the live 0.65). Thick blobs keep
 * crashContactM (per-cell CrashEnvelope) + the unchanged FIX 6 closing (+0.35 slot filling).
 * Toggles with PlanConfig.thinBlobClearance (default ON, envelope-live only).
 *
 * Fixture mirror: a 2x2-cell smeared OCC column 0.265 m north of the true 12 cm pole (smoke21's
 * smear band); an east-west transit line 0.75 m south of the mapped column reads per-cell clear
 * but sits 0.415 m off the TRUE pole — the smoke20 leak class. Coverage math: a blob offset
 * <= ~0.5 m from truth is fully shadowed by the 1.10 thin rule (0.33 gap + 0.12 pole + 0.65).
 */
class Plan3dThinBlobSmearTest {

    private val envCfg = PlanConfig(crashContactM = 0.65f)

    private companion object {
        /** True 0.12x0.12x2.5 m pole (metric only — deliberately NOT painted into any grid). */
        val POLE = Box(1.925f, 1.24f, -1.25f, 0.12f, 0.12f, 2.5f)
        val POLE_LIST = listOf(POLE)

        /** True pole surface faces: n [1.865,1.985], e [1.18,1.30], d [-2.5,0]. */
        const val TRANSIT_N = 1.45f
    }

    /** freeRoom + the smeared 2x2 OCC blob (n [2.25,2.75) x e [1.0,1.5) x full wall height). */
    private fun smearScene(): TestGrid {
        val g = FixtureGrids.freeRoom()
        g.box(2.25f, 2.75f, 1.0f, 1.5f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        return g
    }

    private class Walk(
        val arrived: Boolean,
        val behavior: Behavior,
        val minClear: Float,
        val worst: String,
        val maxRejContact: Int,
        val finalN: Float,
        val finalE: Float,
    )

    /** Plan3dBlobSupportTest harness: 0.5 s integration per cycle, true-AABB metric on commits. */
    private fun walk(g: TestGrid, cfg: PlanConfig, goalN: Float, goalE: Float, cycles: Int): Walk {
        var t = 0L
        val planner = PilotPlanner(g, cfg, RyanAstar(cfg), RyanSafeCheck()) { t }
        var n = TRANSIT_N; var e = -2.5f; var yaw = 90f   // west of the blob, facing east
        var arrived = false; var minClear = Float.MAX_VALUE; var worst = "-"; var maxRej = 0
        var beh = Behavior.CRUISE
        for (i in 0 until cycles) {
            val st = robotAt(n, e, -1f).copy(yawDeg = yaw)
            val o = planner.planDetailed(st, goalN, goalE, -1f, t)
            maxRej = maxOf(maxRej, planner.rejContact)
            beh = o.behavior
            o.chosen?.let { ch ->
                for (p in ch) {
                    val c = minBoxClearance(p.north, p.east, p.down, POLE_LIST)
                    if (c < minClear) { minClear = c; worst = "cycle $i p=(" + "%.2f".format(p.north) + "," + "%.2f".format(p.east) + ")" }
                }
            }
            if (o.behavior == Behavior.ARRIVE) { arrived = true; break }
            if (System.getenv("THIN_TRACE") != null && i % 10 == 0) println("[thin-trace $i] beh=${o.behavior} p=(${("%.2f".format(n))},${("%.2f".format(e))}) yaw=${"%.0f".format(yaw)} cmd=(${("%.2f".format(o.cmd.fwd))},${("%.2f".format(o.cmd.right))},${("%.2f".format(o.cmd.down))}) rej=${planner.rejContact}/${planner.rejCollide}/${planner.rejFog}")
            val (vn, ve) = Geo.bodyToNe(o.cmd.fwd, o.cmd.right, yaw)
            n += vn * 0.5f; e += ve * 0.5f; yaw += o.cmd.yawRate * 0.5f
            if (yaw >= 360f) yaw -= 360f; if (yaw < 0f) yaw += 360f
            t += 500L
        }
        return Walk(arrived, beh, minClear, worst, maxRej, n, e)
    }

    /**
     * T1-REPRO (must hold before AND after the fix): with thin-aware clearance OFF, the gate
     * commits the transit lane hugging the smeared blob — per-cell clear at 0.75-0.80 m of mapped
     * cells while the TRUE pole sits 0.415 m away. This IS the smoke20 leak class; if this ever
     * stops failing the leak geometry or harness regressed, not the fix.
     */
    @Test fun t1_perCellEnvelopeCommitsLaneInsideTruePole_before() {
        val pre = walk(smearScene(), envCfg.copy(thinBlobClearance = false), TRANSIT_N, 5.0f, cycles = 120)
        println("[thin-repro] OFF walk: arrived=${pre.arrived} min_true=${("%.3f".format(pre.minClear))} at ${pre.worst} rejContact=${pre.maxRejContact} end=(${("%.2f".format(pre.finalN))},${("%.2f".format(pre.finalE))})")
        assertTrue(
            "FIX 7b repro must hold: the per-cell envelope alone lets a committed polyline hug the smeared blob and " +
                "cross inside 0.65 of the TRUE pole (got min true clearance ${("%.3f".format(pre.minClear))} m; " +
                "smoke19/20 leaked at ~0.02 m) — " +
                "if this fails the leak geometry or harness regressed, not the fix",
            pre.minClear < 0.65f,
        )
    }

    /**
     * T1-AFTER: with thin-aware clearance ON the planner must never commit a point inside 0.65
     * of the TRUE pole AND must resolve honestly — route around the thin blob (arrive) or brake
     * to hover into LOOK/STUCK (no divergence, no silent thread-through).
     */
    @Test fun t1_thinRule_blocksSmearShadow_andPlannerResolves() {
        val w = walk(smearScene(), envCfg, TRANSIT_N, 5.0f, cycles = 400)
        println("[thin-gate] ON walk: arrived=${w.arrived} beh=${w.behavior} min_true=${("%.3f".format(w.minClear))} at ${w.worst} rejContact=${w.maxRejContact} end=(${("%.2f".format(w.finalN))},${("%.2f".format(w.finalE))})")
        assertTrue(
            "with thin-aware clearance every committed point must keep >= 0.65 m TRUE distance from the pole " +
                "the smeared blob shadows (worst ${("%.3f".format(w.minClear))} m at ${w.worst})",
            w.minClear >= 0.65f,
        )
        assertTrue(
            "the gate must visibly reject smear-shadow candidates (rejContact stayed 0 — the thin rule never fired)",
            w.maxRejContact > 0,
        )
        assertTrue(
            "fixture must resolve: route around the thin blob (arrived) or brake to hover into LOOK/STUCK — " +
                "arrived=${w.arrived} behavior=${w.behavior}",
            w.arrived || w.behavior == Behavior.LOOK || w.behavior == Behavior.STUCK,
        )
    }

    /**
     * T1-gate unit: a transit-line point 0.80 m south of the mapped column, 0.415 m off the TRUE
     * pole — CrashEnvelope clear, BlobEnvelope clear (a 2x2 column is closing-invariant), so the
     * thin rule is the ONLY gate that can reject it. It must.
     */
    @Test fun t1_gateUnit_transitPointPassesOldRulesFailsThinRule() {
        val g = smearScene()
        val now = 0L
        val n = TRANSIT_N; val e = 1.24f; val d = -1.0f
        val perCell = CrashEnvelope.pointClear(g, n, e, d, 0.65f, now, 0.25f)
        val blob = BlobEnvelope.pointBlobClear(g, n, e, d, 0.65f, now, 0.25f)
        val thin = ThinBlobClearance.pointClear(g, n, e, d, 0.65f, now, 0.25f)
        val trueD = minBoxClearance(n, e, d, POLE_LIST)
        println("[thin-gate] transit point ($n,$e,$d): perCellClear=$perCell blobClear=$blob thinClear=$thin trueDist=${("%.3f".format(trueD))}")
        assertTrue("precondition: 0.80 m from the mapped cells must be per-cell clear", perCell)
        assertTrue("precondition: a closing-invariant 2x2 smear column must stay blob-clear at 0.80", blob)
        assertTrue("precondition: the point must violate the true pole", trueD < 0.65f)
        assertTrue("FIX 7b: a point inside the 1.10 thin-blob smear shadow must be rejected", !thin)
        // and a point legitimately outside the smear shadow (>= 1.10 from the blob surface):
        val far = ThinBlobClearance.pointClear(g, 0.30f, 1.24f, -1.0f, 0.65f, now, 0.25f)
        assertTrue("a point >= 1.10 m from the thin blob surface must stay thin-clear", far)
    }

    /**
     * T3 — thick-wall NON-regression: a 5-cell-thick wall is NOT thin; a point 0.70 m off its
     * face must pass every live envelope gate pair (per-cell, blob, thin) unchanged — the thin
     * flag must add zero paralysis around thick structures (the 1.10 band applies to thin only).
     */
    @Test fun t3_thickWall070StaysCommittable() {
        val g = FixtureGrids.freeRoom()
        // n [4.0, 5.25) = 5 cells thick (max inscribed 5 > 3), long in e
        g.box(4.0f, 5.25f, -3.0f, 3.0f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        val now = 0L
        for (e in floatArrayOf(-2.0f, 0.0f, 2.0f)) {
            val n = 3.30f; val d = -1.0f   // exactly 0.70 off the north wall face
            val perCell = CrashEnvelope.pointClear(g, n, e, d, 0.65f, now, 0.25f)
            val blob = BlobEnvelope.pointBlobClear(g, n, e, d, 0.65f, now, 0.25f)
            val thin = ThinBlobClearance.pointClear(g, n, e, d, 0.65f, now, 0.25f)
            val fog = CrashEnvelope.pointHostileFogClear(g, n, e, d, 0.65f, now, 0.25f, 0.65f)
            assertTrue("T3 precondition: 0.70 m off a face is per-cell clear", perCell)
            assertTrue("T3: flat thick face must stay blob-clear (unchanged FIX 6 behaviour)", blob)
            assertTrue("T3: a 5-cell-thick wall is THICK — the thin rule must not fire (point ($n,$e))", thin)
            assertTrue("T3: known-free corridor stays fog-clear", fog)
        }
        // inside the thick blob region's 0.65 per-cell band it must still reject (rule is the
        // normal margin there, and the thin band alone must not block at >= 0.65... sanity):
        val n = 3.30f
        assertTrue("thick-blob thin band alone must not reject a 0.70-clear point with crashContactM=0",
            ThinBlobClearance.pointClear(g, n, 0f, -1.0f, 0.0f, now, 0.25f))
    }

    /** Determinism: same cycle repeated returns the same verdict through the per-cycle cache. */
    @Test fun cacheStableWithinCycle() {
        val g = smearScene()
        val first = ThinBlobClearance.pointClear(g, TRANSIT_N, 1.24f, -1.0f, 0.65f, 1234L, 0.25f)
        val again = ThinBlobClearance.pointClear(g, TRANSIT_N, 1.24f, -1.0f, 0.65f, 1234L, 0.25f)
        val openFar = ThinBlobClearance.pointClear(g, 6.0f, 6.0f, -1.0f, 0.65f, 1234L, 0.25f)
        assertTrue("cache hit must equal first verdict", first == again)
        assertTrue("open-space point far from any thin blob must be clear", openFar)
        // distinct cells of one thin component must agree (memo propagation):
        val a = ThinBlobClearance.pointClear(g, 2.0f, 2.0f, -1.0f, 0.65f, 1235L, 0.25f)   // SW of blob
        val b = ThinBlobClearance.pointClear(g, 3.0f, 2.0f, -1.0f, 0.65f, 1236L, 0.25f)   // NE of blob
        assertTrue("both probes 1.0 m off opposite faces of the thin column are inside the 1.10 shadow", !a && !b)
    }

    /** floor helper alias keeps the file self-documenting for cell math. */
    private fun cellOf(v: Float): Int = floor(v / 0.25f).toInt()
}
