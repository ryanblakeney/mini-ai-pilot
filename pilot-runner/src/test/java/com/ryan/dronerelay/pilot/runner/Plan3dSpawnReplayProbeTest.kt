package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan.BlobEnvelope
import com.ryan.dronerelay.pilot.plan.CrashEnvelope
import com.ryan.dronerelay.pilot.plan.PilotPlanner
import com.ryan.dronerelay.pilot.plan.RoutePoint
import com.ryan.dronerelay.pilot.plan.RyanAstar
import com.ryan.dronerelay.pilot.plan.RyanSafeCheck
import com.ryan.dronerelay.pilot.plan.ThinBlobClearance
import com.ryan.dronerelay.pilot.ports.RobotState
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * DIAG PROBE (t_bd5a3add smoke23 D1): offline replay of the smoke23 spawn oscillation.
 *
 * Both smoke23 seeds froze at the spawn pose for 60 s: brake-to-hover stalls -> LOOK yaw-scan
 * -> rare slow commits under the "(no-progress: stall clock aging)" escape that mutually
 * cancel -> stuck-veto -> verdict no_progress. This probe replays the seed OFFLINE from the
 * end-of-run OCC dump (the same replay idiom as Plan3dGateLeakReproTest) and answers:
 *   1. does a RyanAstar route to the goal EXIST at the spawn pose under FIX 7b thin inflation
 *      (thin blobs inflated by margin+SMEAR+cell/2)? If the spawn sits in a thin-blob shadow
 *      the route is EMPTY, the FIX 4 corridor degenerates to ANY-direction and the observed
 *      net-zero alternation is explained.
 *   2. what rejects every candidate at the spawn pose (rejCollide/free/backup/speed/contact/fog)?
 *   3. closed-loop kinematic replay: does the planner make net goal progress or oscillate?
 *   4. (D3) component-level ms of planDetailed on the seed5001-class map (~6400 OCC cells).
 *
 * Free-space reconstruction honesty note: the dump stores OCCUPIED cells only; the live map's
 * FREE cells (DDA ray passes) are reconstructed as a generous box around the spawn MINUS a
 * 1-cell UNKNOWN fog frontier around every OCC cell (so the FIX 3 hostile-fog gate still sees
 * a frontier like the live map). The reconstruction is OPTIMISTIC vs live (more FREE than the
 * real first-frame map), so a defect that reproduces here is proven in the conservative
 * direction for the no-commit side, and honest on the gate geometry itself.
 */
class Plan3dSpawnReplayProbeTest {

    private companion object {
        const val S5000 = "/home/ryan/projects/mini-ai-pilot/evidence/plan3d_20261117/smoke23_s5000"
        const val S5001 = "/home/ryan/projects/mini-ai-pilot/evidence/plan3d_20261117/smoke23_s5001"
        const val PLAN_CONTACT_M = 0.65f
        const val GOAL_DOWN = -4.7f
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

    /** Replay grid: OCC from the dump. FREE is reconstructed the way the LIVE map could have
     *  seen it: the drone stood at the origin and yaw-scanned 360 deg, so a cell is FREE only
     *  if the segment origin->cell centre crosses no OCC cell first (DDA shadow rule: cells
     *  behind a blob were never observed and stay UNKNOWN). UNKNOWN in shadow also recreates
     *  the live freeOk and hostile-fog rejections. */
    private fun replayGrid(dump: Dump, originN: Float, originE: Float, originD: Float): RollingGrid {
        val grid = RollingGrid()
        // 1x1 zero-confidence depth frame: sets the ring origin, inserts nothing (conf < minConf).
        grid.update(GridPose(dump.tEndMs, originN, originE, originD, 0f, -30f),
            DepthFrame(dump.tEndMs, 1, 1, 2f, 2f, 0.5f, 0.5f, FloatArray(1) { Float.NaN }, FloatArray(1) { 0f }))
        val occ = HashSet<Long>(dump.cells.size * 2)
        for (c in dump.cells) {
            val k = VoxelKeys.keyOf(grid.cfg, c[0], c[1], c[2])
            occ.add(k)
            grid.updateCell(k, grid.cfg.lHit, dump.tEndMs)
        }
        // Shadow-visible FREE region around the spawn (n -6..9, e -6..6, down -5.9..-3.4).
        val c = grid.cfg.cell
        val erase = grid.cfg.lFree * 2f
        val iN = { v: Float -> VoxelKeys.cellIndex(grid.cfg, v) }
        val oi = iN(originN); val oj = iN(originE); val ok = iN(originD)
        for (i in oi - 24..oi + 36) for (j in oj - 24..oj + 24) for (k in ok - 10..ok + 10) {
            if (occ.contains(VoxelKeys.packIdx(i, j, k))) continue
            val cn = (i + 0.5f) * c; val ce = (j + 0.5f) * c; val cd = (k + 0.5f) * c
            // march origin -> cell centre in half-cell steps; first OCCUPIED intermediate wins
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

    private fun firstFramePose(seedDir: String, seed: Int): Triple<FloatArray, FloatArray, FloatArray> {
        // (pose p, goal tgt, initial yaw deg) from the first fpvlog frame
        val line = File(seedDir, "seed$seed.fpvlog.jsonl").readLines()[1]
        val o = org.json.JSONObject(line)
        val p = o.getJSONObject("pose").getJSONArray("p")
        val t = o.getJSONArray("tgt")
        return Triple(
            floatArrayOf(p.getDouble(0).toFloat(), p.getDouble(1).toFloat(), p.getDouble(2).toFloat()),
            floatArrayOf(t.getDouble(0).toFloat(), t.getDouble(1).toFloat(), t.getDouble(2).toFloat()),
            floatArrayOf(0f),
        )
    }

    @Test fun probeSpawnRouteAndGates() {
        for ((name, dir, seed) in listOf(
            Triple("seed5000", S5000, 5000), Triple("seed5001", S5001, 5001))) {
            val dump = loadDump("$dir/seed$seed.occ.json")
            val (p0, goal, _) = firstFramePose(dir, seed)
            val grid = replayGrid(dump, p0[0], p0[1], p0[2])
            val cfg = plan3dPlanConfig(PLAN_CONTACT_M)
            val state = RobotState(dump.tEndMs, p0[0], p0[1], p0[2], 0f, 0f, 0f, 0f)

            println("[$name] dump cells=${dump.cells.size} pose=(${p0[0]},${p0[1]},${p0[2]}) goal=(${goal[0]},${goal[1]},${goal[2]})")

            // --- 1) route existence at the spawn pose ---
            val route = RyanAstar().route(grid, state, goal[0], goal[1], goal[2], dump.tEndMs)
            println("[$name] ASTAR route size=${route.size}" + (if (route.isEmpty()) " <== EMPTY ROUTE (corridor dead)" else
                " first_leg=" + "%.2f,%.2f".format(route[1].north.toDouble(), route[1].east.toDouble())))

            // --- spawn-cell thin-shadow diagnosis: is the pose inside the thin-blob envelope? ---
            val poseThin = ThinBlobClearance.pointClear(grid, p0[0], p0[1], p0[2], PLAN_CONTACT_M, dump.tEndMs, grid.cfg.cell)
            val poseCrash = CrashEnvelope.pointClear(grid, p0[0], p0[1], p0[2], PLAN_CONTACT_M, dump.tEndMs, grid.cfg.cell)
            val poseBlob = BlobEnvelope.pointBlobClear(grid, p0[0], p0[1], p0[2], PLAN_CONTACT_M, dump.tEndMs, grid.cfg.cell)
            println("[$name] pose inside envelopes: thinClear=$poseThin crashClear=$poseCrash blobClear=$poseBlob")

            // --- 2) gate rejection breakdown at spawn across a yaw sweep ---
            val planner = PilotPlanner(grid, cfg, RyanAstar(), RyanSafeCheck()) { dump.tEndMs }
            for (yaw in intArrayOf(0, 45, 90, 180, 270)) {
                val s = state.copy(yawDeg = yaw.toFloat())
                val outp = planner.planDetailed(s, goal[0], goal[1], goal[2], dump.tEndMs)
                val cm = outp.cmd
                println("[$name] yaw=$yaw tag=${outp.tag?.take(70)} rej=${planner.rejCollide}/${planner.rejFree}/${planner.rejBackup}/${planner.rejSpeed}/${planner.rejContact}/${planner.rejFog}/${planner.rejCorridor} cmd=(%.2f,%.2f,%.2f,%.0f)".format(cm.fwd, cm.right, cm.down, cm.yawRate))
            }

            // --- 4) D3 perf breakdown on this map ---
            var tot = 0L; var mx = 0L; var astarTot = 0L
            val diagA = RyanAstar()
            repeat(30) { t ->
                val yaw = (t * 12) % 360
                val s = state.copy(yawDeg = yaw.toFloat())
                val ta = System.nanoTime()
                diagA.route(grid, s, goal[0], goal[1], goal[2], dump.tEndMs + t)
                astarTot += System.nanoTime() - ta
                val t0 = System.nanoTime()
                planner.planDetailed(s, goal[0], goal[1], goal[2], dump.tEndMs + t)
                val dt = (System.nanoTime() - t0) / 1_000_000
                tot += dt; if (dt > mx) mx = dt
            }
            println("[$name] PERF planDetailed mean=${tot / 30.0} ms max=$mx ms | A* mean=${astarTot / 30.0 / 1e6} ms")
        }
    }

    /**
     * D3 component profile: the WORST-CASE gate battery — every one of the 135 candidates gets
     * the full 4-gate battery on both its polyline and its backup line (what the planner pays
     * on a tick where NOTHING commits, i.e. the live stall-tick class that showed 40-99 ms).
     */
    @Test fun probeGateBatteryProfile() {
        for ((name, dir, seed) in listOf(
            Triple("seed5000", S5000, 5000), Triple("seed5001", S5001, 5001))) {
            val dump = loadDump("$dir/seed$seed.occ.json")
            val (p0, goal, _) = firstFramePose(dir, seed)
            val grid = replayGrid(dump, p0[0], p0[1], p0[2])
            val cfg = plan3dPlanConfig(PLAN_CONTACT_M)
            val lib = com.ryan.dronerelay.pilot.plan.PrimitiveLibrary.shared(cfg)
            val now = dump.tEndMs
            val cell = grid.cfg.cell
            for (yawDeg in floatArrayOf(0f, 150f)) {
                val origin = RoutePoint(p0[0], p0[1], p0[2])
                val cands = lib.forYaw(yawDeg, origin)
                val polylines = ArrayList<List<RoutePoint>>(260)
                for (c in cands) {
                    polylines.add(c.worldPoints)
                    // approximate backup line: straight continuation of the commit-slice velocity
                    val p5 = c.worldPoints[5]; val p0f = c.worldPoints[0]
                    val vn = (p5.north - p0f.north) / cfg.commitSliceS
                    val ve = (p5.east - p0f.east) / cfg.commitSliceS
                    val v = hypot(vn.toDouble(), ve.toDouble()).toFloat()
                    val len = v * cfg.latencyS + v * v / (2f * cfg.brakeAccel)
                    val line = if (len < 1e-4f) listOf(p5, p5) else List(8) { i ->
                        val t = len * i / 7f
                        RoutePoint(p5.north + (if (v > 0) vn / v * t else 0f), p5.east + (if (v > 0) ve / v * t else 0f), p5.down)
                    }
                    polylines.add(line)
                }
                var tCrash = 0L; var tBlob = 0L; var tThin = 0L; var tFog = 0L
                for (rep in 0 until 5) {
                    val t = now + rep   // fresh epoch per rep (memo clears like a fresh cycle)
                    var t0 = System.nanoTime()
                    for (pl in polylines) CrashEnvelope.polylineClear(grid, pl, cfg.crashContactM, t, cell)
                    tCrash += System.nanoTime() - t0
                    t0 = System.nanoTime()
                    for (pl in polylines) BlobEnvelope.polylineBlobClear(grid, pl, cfg.crashContactM, t, cell)
                    tBlob += System.nanoTime() - t0
                    t0 = System.nanoTime()
                    for (pl in polylines) ThinBlobClearance.polylineClear(grid, pl, cfg.crashContactM, t, cell)
                    tThin += System.nanoTime() - t0
                    t0 = System.nanoTime()
                    for (pl in polylines) CrashEnvelope.polylineHostileFogClear(grid, pl, cfg.crashContactM, t, cell, cfg.crashContactM)
                    tFog += System.nanoTime() - t0
                }
                println("[$name] BATTERY yaw=$yawDeg polylines=${polylines.size} per-cycle ms: crash=${tCrash / 5 / 1e6} blob=${tBlob / 5 / 1e6} thin=${tThin / 5 / 1e6} fog=${tFog / 5 / 1e6}")
            }
        }
    }

    /**
     * 3) Closed-loop kinematic replay: 60 s at 5 Hz plan ticks, first-order velocity response
     * to the committed command (tau 0.5 s), SafetyLayer skipped (eval showed it pass-through).
     * Prints the commit stream + net displacement — the oscillation symptom.
     */
    @Test fun probeClosedLoopOscillation() = loopRun(thinOn = true)

    /** A/B: thin-blob rule off — does the spawn freeze survive without FIX 7b's rejection zone? */
    @Test fun probeClosedLoopThinAB() = loopRun(thinOn = false)

    private fun loopRun(thinOn: Boolean) {
        val dump = loadDump("$S5000/seed5000.occ.json")
        val (p0, goal, _) = firstFramePose(S5000, 5000)
        val grid = replayGrid(dump, p0[0], p0[1], p0[2])
        val cfg = plan3dPlanConfig(PLAN_CONTACT_M).copy(thinBlobClearance = thinOn)
        var now = dump.tEndMs
        val planner = PilotPlanner(grid, cfg, RyanAstar(), RyanSafeCheck()) { now }
        var n = p0[0].toDouble(); var e = p0[1].toDouble()
        var vn = 0.0; var ve = 0.0; var vD = 0.0
        var yaw = 0.0
        val dt = 0.2
        val commits = ArrayList<String>()
        var sumCollide = 0L; var sumFree = 0L; var sumBackup = 0L; var sumSpeed = 0L
        var sumContact = 0L; var sumFog = 0L; var sumCorr = 0L; var sumAlt = 0L
        var brakes = 0; var cruiseTicks = 0
        var commitsFirst5s = 0; var msTotal = 0L
        repeat(300) { tick ->
            val st = RobotState(now, n.toFloat(), e.toFloat(), p0[2], vn.toFloat(), ve.toFloat(), vD.toFloat(), yaw.toFloat())
            val tPlan0 = System.nanoTime()
            val outp = planner.planDetailed(st, goal[0], goal[1], goal[2], now)
            msTotal += (System.nanoTime() - tPlan0) / 1_000_000
            sumCollide += planner.rejCollide; sumFree += planner.rejFree; sumBackup += planner.rejBackup
            sumSpeed += planner.rejSpeed; sumContact += planner.rejContact; sumFog += planner.rejFog
            sumCorr += planner.rejCorridor; sumAlt += planner.rejAltern
            // runner fidelity: the eval marks the robot's OWN cell FREE on every depth frame
            // (Plan3dEval ingest-fix comment); the loop must do the same or the slice gate starves
            // exactly like a never-repainted map.
            grid.updateCell(VoxelKeys.keyOf(grid.cfg, n.toFloat(), e.toFloat(), p0[2]), grid.cfg.lFree, now)
            if (outp.tag?.startsWith("cruise") != true) brakes++ else {
                cruiseTicks++
                // FIX 11 metric: committable ticks in the first 5 s (25 ticks at 5 Hz).
                if (tick < 25) commitsFirst5s++
            }
            val cmd = outp.cmd
            val (cn, ce) = Geo.bodyToNe(cmd.fwd, cmd.right, yaw.toFloat())
            vn += (cn - vn) * minOf(1.0, dt / 0.5); ve += (ce - ve) * minOf(1.0, dt / 0.5)
            vD += (cmd.down - vD) * minOf(1.0, dt / 0.5)
            n += vn * dt; e += ve * dt
            yaw = (yaw + cmd.yawRate * dt + 360.0) % 360.0
            if (outp.tag?.startsWith("cruise") == true) commits.add("t=${(tick * dt)} ${outp.tag?.take(52)} yaw=%.0f pos=(%.2f,%.2f) cmd=(%.2f,%.2f,%.2f,%.0f) vel=(%.2f,%.2f)".format(yaw, n, e, cmd.fwd, cmd.right, cmd.down, cmd.yawRate, vn, ve))
            now += (dt * 1000).toLong()
        }
        val dGoal = hypot(n - goal[0], e - goal[1])
        println("[loop thin=$thinOn] commits=${commits.size} brakeTicks=$brakes cruiseTicks=$cruiseTicks net=(${"%.2f,%.2f".format(n - p0[0], e - p0[1])}) dist_goal_now=${"%.2f".format(dGoal)} (start ${"%.2f".format(hypot(goal[0] - p0[0], goal[1] - p0[1]))})")
        println("[loop thin=$thinOn] FIX11 committable-first-5s=$commitsFirst5s/25 ticks (${"%.0f".format(commitsFirst5s * 100.0 / 25)}%) planDetailed mean=${msTotal / 300.0} ms")
        println("[loop thin=$thinOn] rej sums collide=$sumCollide free=$sumFree backup=$sumBackup speed=$sumSpeed contact+blob+thin=$sumContact fog=$sumFog corridor=$sumCorr altern=$sumAlt")
        for (c in commits.take(30)) println("[loop]  $c")
    }
}
