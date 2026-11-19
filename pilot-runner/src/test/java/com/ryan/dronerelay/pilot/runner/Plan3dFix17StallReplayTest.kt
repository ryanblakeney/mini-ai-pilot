package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan.PlanConfig
import com.ryan.dronerelay.pilot.plan.PlanOutput
import com.ryan.dronerelay.pilot.plan.RoutePoint
import com.ryan.dronerelay.pilot.plan.ThinBlobClearance
import com.ryan.dronerelay.pilot.ports.RobotState
import org.json.JSONObject
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import java.io.File

/**
 * FIX 17 (t_bd5a3add) REPLAY PINS on the two pinned eval_full5 thin-trap stalls (seeds 5020/5030).
 * Same reconstruction idiom as Plan3dStallSubArmProbeTest (OCC dump + DDA-shadow FREE rebuild,
 * origin = the stall pose, eval's own-cell-FREE ingest marker + ground-plane clear) and the same
 * live cfg wiring (plan3dPlanConfig at the default --plan-contact-m 0.65, plan3dPilotPlanner
 * factory), for exactly the two poses whose probe-measured pose-to-thin-blob clearance (0.949 /
 * 0.893 m) sits BELOW ThinBlobClearance.requiredM(0.65) = 1.10 m:
 *
 *  - escape OFF  -> the planner commits NO motion (pins the reproduced frozen stall; this is what
 *    the probe measured at 276a708 and what cfg OFF reproduces byte-identically after FIX 17);
 *  - escape ON   -> the planner COMMITS motion, and every sample of the committed chosen AND
 *    backup polylines keeps thinDistSq >= poseThinSq - 1e-2 (strict non-approach, PlanConfig
 *    .thinPoseEscape), with the new thin_esc= diag present on the commit tag.
 *
 * Skippable without evidence: missing manifest or OCC dumps assume-skip (probe-test convention).
 */
class Plan3dFix17StallReplayTest {

    private companion object {
        const val MANIFEST = "/tmp/stall_manifest_full5.json"
        const val PLAN_CONTACT_M = 0.65f
        const val GOAL_DOWN = -4.7f                       // eval: goalD = -CRUISE_ALT_M
    }

    private data class Dump(val cells: List<FloatArray>, val tEndMs: Long, val cell: Double)

    private fun loadDump(path: String): Dump {
        val text = File(path).readText()
        val cellRe = Regex(""""cell"\s*:\s*([0-9.]+)""")
        val tEndRe = Regex(""""t_end"\s*:\s*(\d+)""")
        val cellArrRe = Regex("""\[\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*(\d+)\s*]""")
        val cells = cellArrRe.findAll(text).map { m ->
            floatArrayOf(m.groupValues[1].toFloat(), m.groupValues[2].toFloat(), m.groupValues[3].toFloat())
        }.toList()
        check(cells.isNotEmpty()) { "occ dump at $path parsed 0 cells" }
        return Dump(cells, tEndRe.find(text)!!.groupValues[1].toLong(), cellRe.find(text)!!.groupValues[1].toDouble())
    }

    /** Replay grid, verbatim idiom of Plan3dStallSubArmProbeTest.replayGrid, origin = stall pose. */
    private fun replayGrid(dump: Dump, originN: Float, originE: Float, originD: Float): RollingGrid {
        val grid = RollingGrid()
        grid.update(GridPose(dump.tEndMs, originN, originE, originD, 0f, -30f),
            DepthFrame(dump.tEndMs, 1, 1, 2f, 2f, 0.5f, 0.5f, FloatArray(1) { Float.NaN }, FloatArray(1) { 0f }))
        val occ = HashSet<Long>(dump.cells.size * 2)
        for (c in dump.cells) {
            val k = VoxelKeys.keyOf(grid.cfg, c[0], c[1], c[2])
            occ.add(k)
            grid.updateCell(k, grid.cfg.lHit, dump.tEndMs)
        }
        val c = grid.cfg.cell
        val iN = { v: Float -> VoxelKeys.cellIndex(grid.cfg, v) }
        val oi = iN(originN); val oj = iN(originE); val ok = iN(originD)
        for (i in oi - 24..oi + 36) for (j in oj - 24..oj + 24) for (k in ok - 10..ok + 10) {
            if (occ.contains(VoxelKeys.packIdx(i, j, k))) continue
            val cn = (i + 0.5f) * c; val ce = (j + 0.5f) * c; val cd = (k + 0.5f) * c
            var shadowed = false
            val steps = 64
            for (s in 1 until steps) {
                val t = s / steps.toFloat()
                val mn = originN + (cn - originN) * t
                val me = originE + (ce - originE) * t
                val md = originD + (cd - originD) * t
                if (VoxelKeys.packIdx(iN(mn), iN(me), iN(md)) == VoxelKeys.packIdx(i, j, k)) continue
                if (occ.contains(VoxelKeys.packIdx(iN(mn), iN(me), iN(md)))) { shadowed = true; break }
            }
            if (shadowed) continue
            grid.updateCell(VoxelKeys.packIdx(i, j, k), grid.cfg.lFree * 2f, dump.tEndMs)
        }
        return grid
    }

    /** Every sample of the committed chosen AND backup polylines: thinDistSq >= poseThinSq - 1e-2. */
    private fun assertNonApproach(grid: RollingGrid, cfg: PlanConfig, out: PlanOutput, poseSq: Float, now: Long, seed: String) {
        val pts = (out.chosen ?: emptyList<RoutePoint>()) + (out.backup ?: emptyList())
        assertTrue("seed $seed commit must carry polylines", !out.chosen.isNullOrEmpty())
        for (p in pts) {
            val sq = ThinBlobClearance.minThinDistanceSqToThin(grid, p.north, p.east, p.down, PLAN_CONTACT_M, now, cfg.cell)
            assertTrue("seed $seed committed sample (${p.north},${p.east},${p.down}) thinDistSq=$sq approaches below ${poseSq - 0.01f}",
                sq >= poseSq - 0.01f)
        }
    }

    private fun replayCase(seed: String) {
        Assume.assumeTrue("stall manifest missing: $MANIFEST", File(MANIFEST).isFile)
        val spec = JSONObject(File(MANIFEST).readText()).getJSONObject(seed)
        Assume.assumeTrue("occ dump missing for seed $seed", File(spec.getString("occ")).isFile)
        val dump = loadDump(spec.getString("occ"))
        val n = spec.getDouble("stall_pose_n").toFloat()
        val e = spec.getDouble("stall_pose_e").toFloat()
        val d = spec.getDouble("stall_pose_d").toFloat()
        val goalN = spec.getJSONArray("goal_ned").getDouble(0).toFloat()
        val goalE = spec.getJSONArray("goal_ned").getDouble(1).toFloat()
        val now = dump.tEndMs
        val grid = replayGrid(dump, n, e, d)
        // p3dc: pin the FLAT smear rule (smearRamp = null). This test reproduces the FIX 17 thin-
        // trap stall, which is a property of the FLAT 1.10 m smear envelope — the exact class
        // plan3dPlanConfig now opts OUT of via the smear ramp (pose thin clearance 0.949/0.893 m
        // > required(0.949)=0.80: under the eval ramp the pose is legally outside the thin arm and
        // the escape machinery never engages, by design — PLAN-3Db finding 3). The replay keeps
        // every frozen assertion byte-identically by pinning the legacy flat rule HERE (same
        // copy-mechanism this file already uses for thinPoseEscape).
        val base = plan3dPlanConfig(PLAN_CONTACT_M).copy(smearRamp = null)
        // eval ingest markers at the stall: own cell FREE (the robot provably flies inside it),
        // ground-plane band cleared (--ground-elevation-m default 0) — same markers as the probe.
        grid.updateCell(VoxelKeys.keyOf(grid.cfg, n, e, d), grid.cfg.lFree, now)
        clearGroundPlane(grid, 0f, now)
        val st = RobotState(now, n, e, d, 0f, 0f, 0f, 0f)

        // ---- escape OFF: pin the reproduced frozen stall (no commit) — the probe's measurement ----
        val offCfg = base.copy(thinPoseEscape = false)
        val outOff = plan3dPilotPlanner(grid, offCfg) { now }.planDetailed(st, goalN, goalE, GOAL_DOWN, now)
        assertFalse("seed $seed escape-OFF must commit NOTHING (reproduces the frozen thin-trap stall): ${outOff.tag}",
            outOff.tag?.startsWith("cruise") == true)

        // ---- escape ON: commits, strictly non-approach on chosen AND backup polylines ----
        val planner = plan3dPilotPlanner(grid, base) { now }  // default cfg: thinPoseEscape ON
        val out = planner.planDetailed(st, goalN, goalE, GOAL_DOWN, now)
        assertTrue("seed $seed escape-ON must COMMIT motion: ${out.tag}", out.tag?.startsWith("cruise") == true)
        assertTrue("seed $seed escape-ON commit tag must carry the thin_esc= diag: ${out.tag}",
            out.tag!!.contains("thin_esc="))
        val poseSq = ThinBlobClearance.minThinDistanceSqToThin(grid, n, e, d, PLAN_CONTACT_M, now, base.cell)
        assertTrue("seed $seed pose must actually sit inside the thin smear envelope (poseThinSq=$poseSq)",
            poseSq < ThinBlobClearance.requiredM(PLAN_CONTACT_M).let { it * it })
        assertNonApproach(grid, base, out, poseSq, now, seed)

        val chosen = out.chosen!!
        val end = chosen.last()
        println("[fix17-$seed] OFF tag=${outOff.tag} | ON tag=${out.tag} poseThin=%.3fm".format(Math.sqrt(poseSq.toDouble())) +
            " committed=(%.2f,%.2f)->(%.2f,%.2f) d=(%.2f,%.2f)m backupPts=${out.backup?.size ?: 0}".format(
                chosen.first().north, chosen.first().east, end.north, end.east,
                end.north - chosen.first().north, end.east - chosen.first().east))
    }

    @Test fun seed5020_escapeOffStalls_escapeOnCommitsNonApproach() = replayCase("5020")

    @Test fun seed5030_escapeOffStalls_escapeOnCommitsNonApproach() = replayCase("5030")
}
