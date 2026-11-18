package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan.PilotPlanner
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import kotlin.math.hypot
import kotlin.math.min

/**
 * FIX 13 offline fixture (t_bd5a3add smoke25 seed 5001): the spawn-paralysis class, pinned.
 *
 * LIVE EVIDENCE (evidence/plan3d_20261117/smoke25_s5001): the drone oscillated within 0.84 m of
 * spawn for 70 s (goal 8.1 m north, goal_d fell 8.11 -> 7.42 then froze, STUCK at t~50) while the
 * crash-contact gate ("contact" diag column) rejected ~42 of ~48 gate survivors on nearly EVERY
 * tick, including during CRUISE with an all-FREE forward line. The proven cause (offline replay,
 * Plan3dSmoke25 forensics): the eval built its A* with `RyanAstar()` — the DEFAULT PlanConfig
 * (crashContactM = 0, no thin ring) — while PilotPlanner certified commits at 0.65 + smear. The
 * route therefore threaded coarse cells measured 0.64 m centre / 0.50 m VOLUME from a mapped thin
 * pole: every primitive following that route corridor violates the 0.65 crash envelope the twin
 * verdict enforces, so the gate eternally vetoed forward motion (the exact smoke19/21
 * "crawl-paralysis" class FIX 7b promised to eliminate by sharing the thin rule with A*).
 * Only lateral micro-crawls (v=0.33 sidesteps) survived -> net-zero alternation -> STUCK.
 *
 * FIX: `plan3dPilotPlanner` is the single wiring factory that gives RyanAstar the SAME PlanConfig
 * the commit gate certifies with (route inflation = max(pathMargin, crashContactM) + the FIX 7b
 * thin-smear ring, ring >= gate radius by the cell/2 pad). This fixture replays the seed offline
 * from the final OCC dump (same reconstruction idiom as Plan3dSpawnReplayProbeTest: OCC from the
 * dump, shadow-visible FREE, UNKNOWN fog behind blobs) and re-drives the planner at the live 5 Hz
 * cadence with the 0.5 s first-order twin response. FAILS at the HEAD wiring (net_north = 0.77 m,
 * 13 commits, goal_d 8.10 -> 7.37); with the FIX 13 wiring it commits along the bent route to
 * net_north = 5.48 m, goal_d = 3.68 m.
 */
class Plan3dSmoke25ProgressGateTest {

    private companion object {
        const val DIR = "/home/ryan/projects/mini-ai-pilot/evidence/plan3d_20261117/smoke25_s5001"
        const val PLAN_CONTACT_M = 0.65f
    }

    private data class Dump(val cells: List<FloatArray>, val tEndMs: Long, val cell: Double)

    private fun loadDump(path: String): Dump {
        val f = File(path)
        assertTrue("occ dump missing: $path", f.isFile)
        val text = f.readText()
        val cellRe = Regex(""""cell"\s*:\s*([0-9.]+)""")
        val tEndRe = Regex(""""t_end"\s*:\s*(\d+)""")
        val cellArrRe = Regex("""\[\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*(\d+)\s*]""")
        val cells = cellArrRe.findAll(text).map { m ->
            floatArrayOf(m.groupValues[1].toFloat(), m.groupValues[2].toFloat(), m.groupValues[3].toFloat())
        }.toList()
        assertTrue("occ dump at $path parsed 0 cells", cells.isNotEmpty())
        return Dump(cells, tEndRe.find(text)!!.groupValues[1].toLong(), cellRe.find(text)!!.groupValues[1].toDouble())
    }

    /** Replay grid (Plan3dSpawnReplayProbeTest idiom): OCC from the dump; a cell is FREE only if
     *  the segment spawn->cell-centre crosses no OCC cell first (DDA shadow rule), so cells behind
     *  blobs stay UNKNOWN exactly like the live map's never-observed fog. */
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
        val erase = grid.cfg.lFree * 2f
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
            grid.updateCell(VoxelKeys.packIdx(i, j, k), erase, dump.tEndMs)
        }
        return grid
    }

    @Test fun smoke25Seed5001_MakesNetNorthProgress() {
        val dump = loadDump("$DIR/seed5001.occ.json")
        val lines = File("$DIR/seed5001.fpvlog.jsonl").readLines()
        val o0 = org.json.JSONObject(lines[1])
        val pp = o0.getJSONObject("pose").getJSONArray("p")
        val p0 = floatArrayOf(pp.getDouble(0).toFloat(), pp.getDouble(1).toFloat(), pp.getDouble(2).toFloat())
        val goal = o0.getJSONArray("tgt")
        val gN = goal.getDouble(0).toFloat(); val gE = goal.getDouble(1).toFloat(); val gD = goal.getDouble(2).toFloat()
        val gNd = goal.getDouble(0); val gEd = goal.getDouble(1)
        val grid = replayGrid(dump, p0[0], p0[1], p0[2])
        val cfg = plan3dPlanConfig(PLAN_CONTACT_M)
        var now = dump.tEndMs
        // THE wiring under test: exactly the eval construction path (FIX 13 factory).
        val planner: PilotPlanner = plan3dPilotPlanner(grid, cfg) { now }

        var n = p0[0].toDouble(); var e = p0[1].toDouble()
        var vn = 0.0; var ve = 0.0; var vD = 0.0
        var yaw = 0.0
        val dt = 0.2                     // live plan cadence: 5 Hz
        var commits = 0; var brakes = 0
        val startD = hypot(n - gNd, e - gEd)
        repeat(360) {                     // 72 s window (live run died at 72.55 s)
            val st = com.ryan.dronerelay.pilot.ports.RobotState(
                now, n.toFloat(), e.toFloat(), p0[2], vn.toFloat(), ve.toFloat(), vD.toFloat(), yaw.toFloat())
            val outp = planner.planDetailed(st, gN, gE, gD, now)
            // runner fidelity: the eval marks the robot's OWN cell FREE on every depth frame
            grid.updateCell(VoxelKeys.keyOf(grid.cfg, n.toFloat(), e.toFloat(), p0[2]), grid.cfg.lFree, now)
            if (outp.tag?.startsWith("cruise") == true) commits++ else brakes++
            val cmd = outp.cmd
            val (cn, ce) = Geo.bodyToNe(cmd.fwd, cmd.right, yaw.toFloat())
            vn += (cn - vn) * min(1.0, dt / 0.5); ve += (ce - ve) * min(1.0, dt / 0.5)
            vD += (cmd.down - vD) * min(1.0, dt / 0.5)
            n += vn * dt; e += ve * dt
            yaw = (yaw + cmd.yawRate * dt + 360.0) % 360.0
            now += (dt * 1000).toLong()
        }
        val netNorth = n - p0[0]
        val endD = hypot(n - gNd, e - gEd)
        println("[smoke25-fixture] net_north=%.2f net_east=%.2f dist_goal=%.2f (start %.2f) commits=%d brakes=%d"
            .format(netNorth, e - p0[1], endD, startD, commits, brakes))
        // THE pinned symptom at HEAD: goal_d fell only 8.10 -> 7.37 (net north 0.77 m), STUCK.
        assertTrue("FIX 13: planner must drive net north displacement > 2 m toward the goal, got %.2f m".format(netNorth),
            netNorth > 2.0)
        assertTrue("FIX 13: goal distance must close by > 2 m, start=%.2f end=%.2f".format(startD, endD),
            startD - endD > 2.0)
        assertTrue("the progress must be PLANNED motion: commits=%d".format(commits), commits > 20)
    }
}
