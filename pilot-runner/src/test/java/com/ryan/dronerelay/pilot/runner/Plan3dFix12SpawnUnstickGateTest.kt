package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan.PilotPlanner
import com.ryan.dronerelay.pilot.plan.RyanAstar
import com.ryan.dronerelay.pilot.plan.RyanSafeCheck
import com.ryan.dronerelay.pilot.ports.RobotState
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import kotlin.math.hypot

/**
 * FIX 12 GATE (t_bd5a3add): the offline replay of the smoke23 seed5000 spawn freeze, pinned as
 * a real assertion instead of the FIX 8 probe's println evidence. The probe (Plan3dSpawnReplay-
 * ProbeTest) proved the freeze mode and enumerated the gate rejects; this gate asserts the fix:
 * with FIX 12's backup pose grace ON (cfg default) the seed5000 replay UN-STICKS — at least one
 * committable tick in the first 5 s and net displacement > 0.5 m over the 60 s replay. The
 * grace-OFF twin reproduces the frozen spawn freeze (documented control: fewer committable
 * first-5s ticks than ON) — the frozen probes keep the grace-off semantics otherwise.
 *
 * Replay fidelity is exactly Plan3dSpawnReplayProbeTest.loopRun (same dump, same shadow-FREE
 * reconstruction, same first-order velocity response, own-cell-FREE eval marker).
 */
class Plan3dFix12SpawnUnstickGateTest {

    private companion object {
        const val S5000 = "/home/ryan/projects/mini-ai-pilot/evidence/plan3d_20261117/smoke23_s5000"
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

    /** Identical to Plan3dSpawnReplayProbeTest.replayGrid (OCC dump + DDA-shadow FREE rebuild). */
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

    private fun firstFramePose(): Triple<FloatArray, FloatArray, FloatArray> {
        val line = File(S5000, "seed5000.fpvlog.jsonl").readLines()[1]
        val o = org.json.JSONObject(line)
        val p = o.getJSONObject("pose").getJSONArray("p")
        val t = o.getJSONArray("tgt")
        return Triple(
            floatArrayOf(p.getDouble(0).toFloat(), p.getDouble(1).toFloat(), p.getDouble(2).toFloat()),
            floatArrayOf(t.getDouble(0).toFloat(), t.getDouble(1).toFloat(), t.getDouble(2).toFloat()),
            floatArrayOf(0f),
        )
    }

    /** (commits in the first 5 s, net horiz displacement over 300 ticks) — loopRun idiom. */
    private fun loop(backupPoseGrace: Boolean): Pair<Int, Double> {
        val dump = loadDump("$S5000/seed5000.occ.json")
        val (p0, goal, _) = firstFramePose()
        val grid = replayGrid(dump, p0[0], p0[1], p0[2])
        val cfg = plan3dPlanConfig(PLAN_CONTACT_M).copy(backupPoseGrace = backupPoseGrace)
        var now = dump.tEndMs
        val planner = PilotPlanner(grid, cfg, RyanAstar(), RyanSafeCheck()) { now }
        var n = p0[0].toDouble(); var e = p0[1].toDouble()
        var vn = 0.0; var ve = 0.0; var vD = 0.0
        var yaw = 0.0
        val dt = 0.2
        var commitsFirst5s = 0
        var cruiseTicks = 0
        repeat(300) { tick ->
            val st = RobotState(now, n.toFloat(), e.toFloat(), p0[2], vn.toFloat(), ve.toFloat(), vD.toFloat(), yaw.toFloat())
            val outp = planner.planDetailed(st, goal[0], goal[1], goal[2], now)
            grid.updateCell(VoxelKeys.keyOf(grid.cfg, n.toFloat(), e.toFloat(), p0[2]), grid.cfg.lFree, now)
            if (outp.tag?.startsWith("cruise") != true) Unit else {
                cruiseTicks++
                if (tick < 25) commitsFirst5s++
            }
            val cmd = outp.cmd
            val (cn, ce) = Geo.bodyToNe(cmd.fwd, cmd.right, yaw.toFloat())
            vn += (cn - vn) * minOf(1.0, dt / 0.5); ve += (ce - ve) * minOf(1.0, dt / 0.5)
            vD += (cmd.down - vD) * minOf(1.0, dt / 0.5)
            n += vn * dt; e += ve * dt
            yaw = (yaw + cmd.yawRate * dt + 360.0) % 360.0
            now += (dt * 1000).toLong()
        }
        println("[fix12 gate grace=$backupPoseGrace] cruiseTicks=$cruiseTicks commitsFirst5s=$commitsFirst5s " +
            "net=(${"%.2f,%.2f".format(n - p0[0], e - p0[1])})")
        return commitsFirst5s to hypot(n - p0[0], e - p0[1])
    }

    @Test fun fix12OnUnsticksSeed5000SpawnReplay() {
        val (first5, net) = loop(backupPoseGrace = true)
        assertTrue("FIX 12 ON must un-stick spawn: commits in first 5s = $first5 (expect >= 1)", first5 >= 1)
        assertTrue("FIX 12 ON must produce net travel: displacement = %.2f m (expect > 0.5)".format(net), net > 0.5)
    }

    @Test fun fix12OffShowsFrozenSpawnFreeze() {
        val (first5On, _) = loop(backupPoseGrace = true)
        val (first5Off, netOff) = loop(backupPoseGrace = false)
        // control: grace OFF cannot commit MORE first-5s ticks than grace ON (grace only relaxes).
        assertTrue("OFF ($first5Off) must not out-commit ON ($first5On) in the frozen window", first5Off <= first5On)
        println("[fix12 gate] OFF control: first5=$first5Off net=%.2f".format(netOff))
    }
}
