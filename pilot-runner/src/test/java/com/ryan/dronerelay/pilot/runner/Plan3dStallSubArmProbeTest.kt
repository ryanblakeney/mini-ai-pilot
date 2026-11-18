package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan.BlobEnvelope
import com.ryan.dronerelay.pilot.plan.BlindBandVeto
import com.ryan.dronerelay.pilot.plan.CrashEnvelope
import com.ryan.dronerelay.pilot.plan.PlanConfig
import com.ryan.dronerelay.pilot.plan.PrimitiveCandidate
import com.ryan.dronerelay.pilot.plan.PrimitiveLibrary
import com.ryan.dronerelay.pilot.plan.RoutePoint
import com.ryan.dronerelay.pilot.plan.ThinBlobClearance
import com.ryan.dronerelay.pilot.ports.RobotState
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assume
import org.junit.Test
import java.io.File
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * PROBE (t_bd5a3add attempt 17): CONTACT SUB-ARM DECOMPOSITION on the seven pinned eval_full5
 * STUCK poses — measurement ONLY, zero :pilot changes. The eval_full5 verdict showed 15 STUCK
 * seeds whose console rej histograms (collide/free/backup/speed/contact/fog) name only the
 * AGGREGATE contact arm; the contact battery inside PilotPlanner is six-plus sub-rules in a
 * fixed gate order (raw per-cell CrashEnvelope on the chosen polyline, the same envelope on the
 * backup braking line, BlobEnvelope x2, ThinBlobClearance x2, hostile-fog x2, then the FIX 14
 * blind band). This probe replays each stall pose offline on the end-of-seed OCC dump and
 * attributes every motion candidate that reaches the battery to the FIRST sub-rule that vetoes
 * it, in exactly that gate order, plus pose-level clearance metrics vs the mapped OCC space.
 *
 * Fidelity: same replay idiom as Plan3dSpawnReplayProbeTest (OCC dump + DDA-shadow FREE
 * rebuild, reconstruction origin = the STALL pose, eval's own-cell-FREE ingest marker and
 * ground-plane clear), the same wrapper chain + cfg the live eval wires through
 * plan3dPlanConfig/plan3dPilotPlanner at the default --plan-contact-m 0.65. First-veto
 * attribution is per candidate, so it does not depend on the scoring order of the battery.
 *
 * Skippable without evidence: missing manifest or missing OCC dumps assume-skip the test.
 * The only assertions are table sanity (veto sub-arm counts sum to the candidates that reached
 * the battery; the mirrored collide/free arms agree with the live planner's own counters) —
 * the NUMBERS are the deliverable.
 */
class Plan3dStallSubArmProbeTest {

    private companion object {
        const val MANIFEST = "/tmp/stall_manifest_full5.json"
        const val PLAN_CONTACT_M = 0.65f
        const val GOAL_DOWN = -4.7f                       // eval: goalD = -CRUISE_ALT_M
        // mirrors of PilotPlanner's private battery constants (kept literal + named here)
        const val FIRST_SLICE_POSE_GRACE = 0.5f           // FIX 11a grace radius
        const val BUBBLE_MIN_CLEAR_M = 0.30f              // round-6 start-bubble backstop
        const val STALL_EPS = 0.05f                       // zero-motion filter
    }

    private data class Dump(val cells: List<FloatArray>, val tEndMs: Long, val cell: Double)

    private fun loadDump(path: String): Dump {
        val f = File(path)
        val text = f.readText()
        val cellRe = Regex(""""cell"\s*:\s*([0-9.]+)""")
        val tEndRe = Regex(""""t_end"\s*:\s*(\d+)""")
        val cellArrRe = Regex("""\[\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*(\d+)\s*]""")
        val cells = cellArrRe.findAll(text).map { m ->
            floatArrayOf(m.groupValues[1].toFloat(), m.groupValues[2].toFloat(), m.groupValues[3].toFloat())
        }.toList()
        check(cells.isNotEmpty()) { "occ dump at $path parsed 0 cells" }
        return Dump(cells, tEndRe.find(text)!!.groupValues[1].toLong(), cellRe.find(text)!!.groupValues[1].toDouble())
    }

    /** Replay grid, verbatim idiom of Plan3dSpawnReplayProbeTest.replayGrid, origin = stall pose. */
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

    /** Backup braking line — exact copy of PilotPlanner.backupLine's frozen-contract arithmetic. */
    private fun backupLine(commit: RoutePoint, velN: Float, velE: Float, cfg: PlanConfig): List<RoutePoint> {
        val v = hypot(velN.toDouble(), velE.toDouble()).toFloat()
        val len = v * cfg.latencyS + v * v / (2f * cfg.brakeAccel)
        if (len < 1e-4f) return listOf(commit, commit)
        val ux = velN / v
        val ue = velE / v
        val n = min(32, max(2, (len / 0.25f).toInt() + 1))
        val out = ArrayList<RoutePoint>(n)
        for (i in 0 until n) {
            val t = len * i / (n - 1)
            out.add(RoutePoint(commit.north + t * ux, commit.east + t * ue, commit.down))
        }
        return out
    }

    /** Euclidean distance from (n,e,d) to an OCC cell VOLUME centred at c (0 inside). */
    private fun volDist(n: Float, e: Float, d: Float, c: FloatArray, half: Float): Double {
        val gn = max(max(c[0] - half - n, n - (c[0] + half)), 0f).toDouble()
        val ge = max(max(c[1] - half - e, e - (c[1] + half)), 0f).toDouble()
        val gd = max(max(c[2] - half - d, d - (c[2] + half)), 0f).toDouble()
        return sqrt(gn * gn + ge * ge + gd * gd)
    }

    private data class Row(
        val seed: String, val survived: Int,
        val rawEnv: Int, val backupEnv: Int, val blob: Int, val blobBackup: Int,
        val thin: Int, val thinBackup: Int, val fog: Int,
        val postContact: Int, val bandVeto: Int, val committed: Boolean,
    )

    private fun probeSeed(seed: String, spec: JSONObject): Row {
        val dump = loadDump(spec.getString("occ"))
        val n = spec.getDouble("stall_pose_n").toFloat()
        val e = spec.getDouble("stall_pose_e").toFloat()
        val d = spec.getDouble("stall_pose_d").toFloat()
        val goalN = spec.getJSONArray("goal_ned").getDouble(0).toFloat()
        val goalE = spec.getJSONArray("goal_ned").getDouble(1).toFloat()
        val now = dump.tEndMs
        val grid = replayGrid(dump, n, e, d)
        val cfg = plan3dPlanConfig(PLAN_CONTACT_M)          // the live eval wiring at 0.65
        // eval ingest markers at the stall: own cell FREE (the robot provably flies inside it),
        // ground-plane band cleared (--ground-elevation-m default 0).
        grid.updateCell(VoxelKeys.keyOf(grid.cfg, n, e, d), grid.cfg.lFree, now)
        clearGroundPlane(grid, 0f, now)

        println("[stall-$seed] pose=($n,$e,$d) goal=($goalN,$goalE,$GOAL_DOWN) occCells=${dump.cells.size} " +
            "t_last_plan=${spec.getDouble("t_last_plan")}s d_goal=${spec.getDouble("d_goal_m")}m")

        // ---- LIVE planner pass at the stall pose (yaw 0, hover) — reproduces the STUCK tick ----
        val planner = plan3dPilotPlanner(grid, cfg) { now }   // same factory, same wrapper chain
        val outp = planner.planDetailed(RobotState(now, n, e, d, 0f, 0f, 0f, 0f), goalN, goalE, GOAL_DOWN, now)
        val committed = outp.tag?.startsWith("cruise") == true
        println("[stall-$seed] planner tag=${outp.tag} committed=$committed " +
            "rej c/f/b/s/cont/fog/band=${planner.rejCollide}/${planner.rejFree}/${planner.rejBackup}/" +
            "${planner.rejSpeed}/${planner.rejContact}/${planner.rejFog}/${planner.rejBand}")

        // ---- offline decomposition (mirror of PilotPlanner's arm + battery order) ----
        val cell = cfg.cell
        assertEquals("dump cell size must equal cfg.cell (seed $seed)", cfg.cell.toDouble(), dump.cell, 1e-6)
        val commitIdx = (cfg.commitSliceS / cfg.dtS).toInt()
        val cands = PrimitiveLibrary.shared(cfg).forYaw(0f, RoutePoint(n, e, d))
        val startCentre = floatArrayOf(
            floor(n / cell) * cell + cell / 2f,
            floor(e / cell) * cell + cell / 2f,
            floor(d / cell) * cell + cell / 2f,
        )
        val nearEps = cfg.pathMargin * cfg.pathMargin + 1e-6f
        val graceSq = FIRST_SLICE_POSE_GRACE * FIRST_SLICE_POSE_GRACE
        var rejCollide = 0; var rejFree = 0
        val survivors = ArrayList<PrimitiveCandidate>()
        for (c in cands) {
            var hit = false; var nearHit = false; var x = 0
            while (x < c.cells.size) {
                val di = c.cells[x]; val dj = c.cells[x + 1]; val dk = c.cells[x + 2]
                val qn = startCentre[0] + di * cell; val qe = startCentre[1] + dj * cell; val qd = startCentre[2] + dk * cell
                if (grid.query(qn, qe, qd, now) == CellState.OCCUPIED) {
                    val zn = di * cell; val ze = dj * cell; val zd = dk * cell
                    if (zn * zn + ze * ze + zd * zd > nearEps) { hit = true; break }
                    nearHit = true
                }
                x += 3
            }
            if (hit) { rejCollide++; continue }
            if (nearHit) {
                for (i in commitIdx + 1 until c.worldPoints.size) {
                    val p = c.worldPoints[i]
                    if (!CrashEnvelope.pointClear(grid, p.north, p.east, p.down, BUBBLE_MIN_CLEAR_M, now, cell)) {
                        rejCollide++; hit = true; break
                    }
                }
                if (hit) continue
            }
            var freeOk = true
            for (i in 0..min(commitIdx, c.worldPoints.size - 1)) {
                val p = c.worldPoints[i]
                val cs = grid.query(p.north, p.east, p.down, now)
                if (cs == CellState.FREE) continue
                if (cfg.firstSlicePoseGrace && cs != CellState.OCCUPIED) {
                    val dn = p.north - n; val de = p.east - e; val dd = p.down - d
                    if (dn * dn + de * de + dd * dd <= graceSq) continue
                }
                freeOk = false; break
            }
            if (!freeOk) { rejFree++; continue }
            survivors.add(c)
        }
        // mirror-fidelity check: the offline arms must reproduce the live planner's own counters
        assertEquals("mirror rejCollide must match planner (seed $seed)", planner.rejCollide, rejCollide)
        assertEquals("mirror rejFree must match planner (seed $seed)", planner.rejFree, rejFree)

        var survived = 0
        var rawEnv = 0; var backupEnv = 0; var blob = 0; var blobBackup = 0
        var thin = 0; var thinBackup = 0; var fog = 0; var postContact = 0; var bandVeto = 0
        for (c in survivors) {
            val p0 = c.worldPoints[0]; val pc = c.worldPoints[commitIdx]
            val vn = (pc.north - p0.north) / cfg.commitSliceS
            val ve = (pc.east - p0.east) / cfg.commitSliceS
            if (hypot(vn.toDouble(), ve.toDouble()) <= STALL_EPS) continue   // zero-motion: not a motion decision
            survived++
            val bk = backupLine(pc, vn, ve, cfg)
            when {
                !CrashEnvelope.polylineClear(grid, c.worldPoints, PLAN_CONTACT_M, now, cell) -> rawEnv++
                !CrashEnvelope.polylineClear(grid, bk, PLAN_CONTACT_M, now, cell) -> backupEnv++
                cfg.envelopeBlobSupport && !BlobEnvelope.polylineBlobClear(grid, c.worldPoints, PLAN_CONTACT_M, now, cell) -> blob++
                cfg.envelopeBlobSupport && !BlobEnvelope.polylineBlobClear(grid, bk, PLAN_CONTACT_M, now, cell) -> blobBackup++
                cfg.thinBlobClearance && !ThinBlobClearance.polylineClear(grid, c.worldPoints, PLAN_CONTACT_M, now, cell) -> thin++
                cfg.thinBlobClearance && !ThinBlobClearance.polylineClear(grid, bk, PLAN_CONTACT_M, now, cell) -> thinBackup++
                !CrashEnvelope.polylineHostileFogClear(grid, c.worldPoints, PLAN_CONTACT_M, now, cell, PLAN_CONTACT_M) -> fog++
                !CrashEnvelope.polylineHostileFogClear(grid, bk, PLAN_CONTACT_M, now, cell, PLAN_CONTACT_M) -> fog++
                else -> {
                    postContact++
                    if (cfg.blindBandVeto && !(BlindBandVeto.polylineBlindFree(grid, c.worldPoints, d, now) &&
                            BlindBandVeto.polylineBlindFree(grid, bk, d, now))) bandVeto++
                }
            }
        }
        assertEquals("veto sub-arms must sum to battery survivors (seed $seed)",
            survived, rawEnv + backupEnv + blob + blobBackup + thin + thinBackup + fog + postContact)

        // ---- pose-level envelope metrics (vs the mapped OCC space the gate sees) ----
        val half = cell / 2f
        var occVol = Double.POSITIVE_INFINITY
        for (cc in dump.cells) occVol = min(occVol, volDist(n, e, d, cc, half))
        var thinVol = Double.POSITIVE_INFINITY
        for (cc in dump.cells) {
            if (grid.query(cc[0], cc[1], cc[2], now) != CellState.OCCUPIED) continue   // thinAt vacuously true for non-OCC
            val i = floor(cc[0] / cell).toInt(); val j = floor(cc[1] / cell).toInt(); val k = floor(cc[2] / cell).toInt()
            if (ThinBlobClearance.thinAt(grid, i, j, k, now, cell)) thinVol = min(thinVol, volDist(n, e, d, cc, half))
        }
        val crashClear = CrashEnvelope.pointClear(grid, n, e, d, PLAN_CONTACT_M, now, cell)
        val thinClear = ThinBlobClearance.pointClear(grid, n, e, d, PLAN_CONTACT_M, now, cell)
        val blobClear = BlobEnvelope.pointBlobClear(grid, n, e, d, PLAN_CONTACT_M, now, cell)
        println("[stall-$seed] arms: collide=$rejCollide free=$rejFree motionSurvivors=$survived | " +
            "post-contact survivors=$postContact (band-vetoed $bandVeto, other gates ${postContact - bandVeto})")
        println(("[stall-$seed] pose metrics: occ_vol_m=%.3f inside_crash_env=%b thin_blob_m=%.3f " +
            "inside_thin_env=%b blob_bubble_inside=%b").format(
                occVol, !crashClear,
                if (thinVol.isInfinite()) Double.POSITIVE_INFINITY else thinVol,
                !thinClear, !blobClear))

        return Row(seed, survived, rawEnv, backupEnv, blob, blobBackup, thin, thinBackup, fog, postContact, bandVeto, committed)
    }

    @Test fun stallSubArmDecomposition() {
        Assume.assumeTrue("stall manifest missing: $MANIFEST", File(MANIFEST).isFile)
        val root = JSONObject(File(MANIFEST).readText())
        val seeds = root.keys().asSequence().toList().sorted()
        for (s in seeds) {
            Assume.assumeTrue("occ dump missing for seed $s",
                File(root.getJSONObject(s).getString("occ")).isFile)
        }
        val rows = seeds.map { probeSeed(it, root.getJSONObject(it)) }
        assertEquals("manifest must pin 7 stall seeds", 7, rows.size)

        println("---- STALL CONTACT SUB-ARM DECOMPOSITION — eval_full5 " +
            "(plan-contact-m 0.65, live cfg via plan3dPlanConfig, stall pose, yaw 0, hover) ----")
        println("seed   | survived-to-contact | vetoed: raw-env | backup-env | blob | blob-backup | thin | thin-backup | fog | committed")
        for (r in rows) {
            println("%-6s | %19d | %13d | %10d | %4d | %11d | %4d | %11d | %3d | %9s".format(
                r.seed, r.survived, r.rawEnv, r.backupEnv, r.blob, r.blobBackup,
                r.thin, r.thinBackup, r.fog, if (r.committed) "YES" else "no"))
        }
        val tSurv = rows.sumOf { it.survived }; val tRaw = rows.sumOf { it.rawEnv }
        val tBk = rows.sumOf { it.backupEnv }; val tBlob = rows.sumOf { it.blob }; val tBlobBk = rows.sumOf { it.blobBackup }
        val tThin = rows.sumOf { it.thin }; val tThinBk = rows.sumOf { it.thinBackup }; val tFog = rows.sumOf { it.fog }
        println("%-6s | %19d | %13d | %10d | %4d | %11d | %4d | %11d | %3d | %9s".format(
            "TOTAL", tSurv, tRaw, tBk, tBlob, tBlobBk, tThin, tThinBk, tFog,
            if (rows.any { it.committed }) "some" else "none"))
    }
}
