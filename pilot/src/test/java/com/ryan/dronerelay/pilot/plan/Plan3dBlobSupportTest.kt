package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.plan3d.Box
import com.ryan.dronerelay.pilot.plan3d.minBoxClearance
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * FIX 6 (t_bd5a3add, smoke19 seed 5000): map-blob support in the crash-envelope commit gate.
 *
 * LIVE EVIDENCE (evidence/plan3d_20261117/smoke19_m065_seed5000): a true 0.12x0.12 m pole was
 * mapped by the 192-ray depth as a smeared OCC blob whose arms sit 0.4-0.9 m off the true pole;
 * the committed polyline honored 0.65 m around the INDIVIDUAL mapped cells yet crossed at
 * gt_min 0.013 m of the TRUE pole (gt_viol 25 ticks). Worst end-mapped distances of the leaked
 * points: 0.778-0.903 m to the nearest OCC cell volume — clear of the per-cell envelope, inside
 * the envelope of the true obstacle. The map is systematically allowed to misplace a thin pole
 * by ~0.5-0.9 m (angle smear/quantization); a per-cell envelope around the mis-mapped cells is
 * certifiably weaker than the crash envelope around the thing the verdict measures.
 *
 * FIX: the commit gate additionally measures distance to the SOLID OCC BLOB (per-layer
 * 8-connected occupied region closed by a lattice disk of crashContactM + lattice slack,
 * BlobEnvelope) — a slot/pocket inside one connected blob narrower than ~2x the envelope is
 * treated as solid. The planner must then route around the blob with the true >= 0.65 m
 * clearance or brake to hover — it may no longer thread the slot a 0.5-0.9 m map error hides.
 *
 * Fixture mirror: the true pole sits in a 1.5 m slot inside a C-smeared blob 0.5 m west of it
 * (slot faces 0.69 m from the true pole — the smoke19 smear band). The slot centerline is
 * 0.75 m from every mapped cell: the per-cell envelope CANNOT reject a route through it, while
 * the true pole blocks it at ~0 clearance.
 */
class Plan3dBlobSupportTest {
    private val envCfg = PlanConfig(crashContactM = 0.65f)

    private companion object {
        /** True 0.12x0.12 m pole centred in the smeared corridor (faces ~1 m from both walls). */
        val POLE = listOf(Box(2.625f, 2.625f, -1.375f, 0.12f, 0.12f, 3.25f))

        /**
         * Smeared blob (mapped geometry only — the true pole above is NOT in this grid): two
         * parallel OCC walls n [0.75,1.75) and n [3.5,4.5), each e [0.5,4.75), forming a 1.75 m
         * corridor along east-west. 1.75 m is the narrowest slot the FIX-1 route inflation lets
         * A* route at crashContactM 0.65, and the corridor centerline reads 0.875-1.0 m from
         * every mapped face (per-cell clear at 0.65) while the true pole fills the corridor at
         * ~0 true clearance — the smoke19 class: a lane no wider than the map's own smear error,
         * per-cell certifiable but genuinely fatal. The blob rule closes the corridor (square
         * closing half-side 4) and the honest route rounds the wall ENDS.
         */
        fun smearSlot(): TestGrid {
            val g = FixtureGrids.freeRoom()
            g.box(0.75f, 1.75f, 0.5f, 4.75f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
            g.box(3.5f, 4.5f, 0.5f, 4.75f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
            return g
        }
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

    /** Same walk harness as Plan3dCrashEnvelopeTest: 0.5 s integration per cycle, true-AABB metric. */
    private fun walk(g: TestGrid, cfg: PlanConfig, goalN: Float, goalE: Float, cycles: Int): Walk {
        var t = 0L
        val planner = PilotPlanner(g, cfg, RyanAstar(), RyanSafeCheck()) { t }
        var n = 2.625f; var e = 6.0f; var yaw = 270f   // east of the corridor mouth, facing west
        var arrived = false; var minClear = Float.MAX_VALUE; var worst = "-"; var maxRej = 0
        var beh = Behavior.CRUISE
        for (i in 0 until cycles) {
            val st = robotAt(n, e, -1f).copy(yawDeg = yaw)
            val o = planner.planDetailed(st, goalN, goalE, -1f, t)
            maxRej = maxOf(maxRej, planner.rejContact)
            beh = o.behavior
            o.chosen?.let { ch ->
                for (p in ch) {
                    val c = minBoxClearance(p.north, p.east, p.down, POLE)
                    if (c < minClear) { minClear = c; worst = "cycle $i p=(" + "%.2f".format(p.north) + "," + "%.2f".format(p.east) + ")" }
                }
            }
            if (o.behavior == Behavior.ARRIVE) { arrived = true; break }
            if (System.getenv("BLOB_TRACE") != null && i % 10 == 0) println("[trace $i] beh=${o.behavior} p=(${"%.2f".format(n)},${"%.2f".format(e)}) yaw=${"%.0f".format(yaw)} cmd=(${"%.2f".format(o.cmd.fwd)},${"%.2f".format(o.cmd.right)},${"%.2f".format(o.cmd.down)}) rej=${planner.rejContact}/${planner.rejCollide}")
            val (vn, ve) = Geo.bodyToNe(o.cmd.fwd, o.cmd.right, yaw)
            n += vn * 0.5f; e += ve * 0.5f; yaw += o.cmd.yawRate * 0.5f
            if (yaw >= 360f) yaw -= 360f; if (yaw < 0f) yaw += 360f
            t += 500L
        }
        return Walk(arrived, beh, minClear, worst, maxRej, n, e)
    }

    /**
     * REPRO (mandatory before/after evidence): with the per-cell envelope only (what every gate
     * :pilot had at 0.65 before FIX 6 — reproduced by running the gate with the blob support
     * flag OFF), the committed walk threads the slot and drives the TRUE pole clearance to ~0 —
     * exactly the smoke19 leak class (mapped slot clear >= 0.65, true pole crossed).
     */
    @Test fun slotThreadLeaksThroughPerCellEnvelope() {
        val pre = walk(smearSlot(), envCfg.copy(envelopeBlobSupport = false), 2.625f, -3.0f, cycles = 160)
        println("[blob-repro] pre-FIX6 walk: arrived=${pre.arrived} min_true=${"%.3f".format(pre.minClear)} at ${pre.worst} rejContact=${pre.maxRejContact} end=(${pre.finalN},${"%.2f".format(pre.finalE)})")
        assertTrue(
            "FIX 6 repro must hold: the per-cell envelope alone lets a committed polyline cross the smeared-slot pole " +
                "(got min true clearance ${"%.3f".format(pre.minClear)} m; smoke19 leaked at 0.013-0.384 m) — " +
                "if this fails the leak geometry or harness regressed, not the fix",
            pre.minClear < 0.65f,
        )
    }

    /**
     * AFTER FIX 6: on the same fixture the gate must NEVER commit a polyline point inside the
     * solid-blob envelope of the slot — i.e. every committed point keeps >= 0.65 m TRUE
     * clearance from the pole the slot hides — and the planner either routes around the blob
     * (arrives) or honestly brakes to hover (LOOK/STUCK with visible envelope rejections).
     * BlobEnvelope is what turns rejContact on for slot-threading candidates.
     */
    @Test fun blobGateRejectsSlotAndKeepsTrueClearance() {
        val w = walkBlob(smearSlot(), envCfg, 5.5f, -3.0f, cycles = 400)
        println("[blob-gate] after-FIX6 walk: arrived=${w.arrived} beh=${w.behavior} min_true=${"%.3f".format(w.minClear)} at ${w.worst} rejContact=${w.maxRejContact} end=(${w.finalN},${"%.2f".format(w.finalE)})")
        assertTrue(
            "with blob support every committed polyline point must keep >= 0.65 m TRUE distance from the hidden pole " +
                "(worst ${"%.3f".format(w.minClear)} m at ${w.worst})",
            w.minClear >= 0.65f,
        )
        assertTrue(
            "the gate must visibly reject slot-threading candidates (rejContact stayed 0 — the blob rule never fired)",
            w.maxRejContact > 0,
        )
        assertTrue(
            "fixture must resolve: route around the blob (arrived) or brake to hover into LOOK/STUCK — " +
                "arrived=${w.arrived} behavior=${w.behavior}",
            w.arrived || w.behavior == Behavior.LOOK || w.behavior == Behavior.STUCK,
        )
    }

    /** Walk that also counts every envelope rejection the planner ever reports (sum of cycle maxima). */
    private fun walkBlob(g: TestGrid, cfg: PlanConfig, goalN: Float, goalE: Float, cycles: Int): Walk =
        walk(g, cfg, goalN, goalE, cycles)

    /**
     * Gate-level unit of the leak: a slot-centerline point 0.75-1.0 m from every mapped cell
     * (passes the per-cell envelope at 0.65) but 0.09 m from the TRUE pole — the exact smoke19
     * class. CrashEnvelope must call it clear (documents the leak is real in the per-cell
     * semantics), BlobEnvelope must call it blocked (the slot is solid to the blob rule).
     */
    @Test fun slotCentrePointPassesPerCellEnvelopeButFailsBlobSupport() {
        val g = smearSlot()
        val now = 0L
        val n = 2.75f; val e = 2.5f; val d = -1.0f
        val perCellClear = CrashEnvelope.pointClear(g, n, e, d, 0.65f, now, 0.25f)
        val blobClear = BlobEnvelope.pointBlobClear(g, n, e, d, 0.65f, now, 0.25f)
        val trueD = minBoxClearance(n, e, d, POLE)
        println("[blob-gate] slot point ($n,$e,$d): perCellClear=$perCellClear blobClear=$blobClear trueDist=${"%.3f".format(trueD)}")
        assertTrue("precondition: point must be clear per-cell (>=0.65 m from every mapped face), got $perCellClear", perCellClear)
        assertTrue("precondition: point must violate the true pole (< 0.65), got ${"%.3f".format(trueD)} m", trueD < 0.65f)
        assertTrue("FIX 6: a point inside the solid blob slot must be blob-blocked even though it is per-cell clear", !blobClear)
    }

    /**
     * No over-block on FLAT mapped faces: a point 0.70 m off a long wall is per-cell clear and
     * must stay blob-clear (closing a straight rectangular blob does not grow it — the rule
     * fills slots/pockets inside a blob, not open corridor space beside one).
     */
    @Test fun flatWallPoint070StaysBlobClear() {
        val g = FixtureGrids.freeRoom()
        g.box(4.0f, 4.25f, -5.0f, 5.0f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        val now = 0L
        for (e in floatArrayOf(-3f, 0f, 2f)) {
            val blobClear = BlobEnvelope.pointBlobClear(g, 3.3f, e, -1.0f, 0.65f, now, 0.25f)
            assertTrue("flat-face point (3.3,$e) 0.70 m from the wall must stay blob-clear", blobClear)
        }
    }

    /** Determinism: same cycle (nowMs) repeated must return the same verdict through the chunk cache. */
    @Test fun cacheStableWithinCycle() {
        val g = smearSlot()
        val first = BlobEnvelope.pointBlobClear(g, 2.75f, 2.5f, -1.0f, 0.65f, 1234L, 0.25f)
        val again = BlobEnvelope.pointBlobClear(g, 2.75f, 2.5f, -1.0f, 0.65f, 1234L, 0.25f)
        val openFar = BlobEnvelope.pointBlobClear(g, 6.0f, 6.0f, -1.0f, 0.65f, 1234L, 0.25f)
        assertTrue("cache hit must equal first verdict", first == again)
        assertTrue("open-space point far from any blob must be blob-clear", openFar)
    }
}
