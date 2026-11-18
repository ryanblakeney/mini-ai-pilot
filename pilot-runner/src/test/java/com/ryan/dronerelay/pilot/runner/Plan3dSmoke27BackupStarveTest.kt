package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.map.CameraRays
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan.PilotPlanner
import com.ryan.dronerelay.pilot.plan.PlanConfig
import com.ryan.dronerelay.pilot.plan.PrimitiveLibrary
import com.ryan.dronerelay.pilot.plan.RyanSafeCheck
import com.ryan.dronerelay.pilot.ports.RobotState
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.min

/**
 * FIX 15 GATE (t_bd5a3add class B1): the offline replay of the smoke27 seed5022 mid-route
 * BACKUP-BRAKING STARVATION AT MIXED-PAINT EDGES, pinned as a real assertion.
 *
 * LIVE EVIDENCE (evidence/plan3d_20261117/smoke27/seed5022): the drone flew ~2.5 m off spawn,
 * then froze at pose (0.388, -2.32, down -4.05) with the behaviour state machine walking
 * CRUISE -> LOOK -> STUCK while rejBackup = 24..27 of ~40 gate survivors EVERY tick (console.log
 * ' diag ' lines: failspec=0.8/0.4/0.0 pc=(0.31,-2.59) disk=FFFUUFUUU line=[U U U U F]). The pose
 * ring is HALF-PAINTED (3/8 azimuths UNKNOWN -> poseRingIsBlindFog=false -> FIX 12 grace OFF),
 * yet every braking corridor still crosses in-band UNKNOWN just beyond the painted edge ->
 * backupSafe false for nearly all candidates forever. gt_min >= 0.786 m, gt_viol_ticks = 0:
 * NOTHING is actually near the drone — the gate is unsatisfiable by construction.
 *
 * Fidelity: exactly the Plan3dFix12SpawnUnstickGateTest idiom (OCC dump + DDA-shadow FREE
 * rebuild, first-order 0.5 s velocity response, own-cell-FREE eval marker, 5 Hz plan cadence),
 * but the reconstruction ORIGIN is the STALL pose and the replay window is the 50 ticks (5 s)
 * the live run spent frozen there. FAILS at de8b644 (FIX 12 grace cannot certify a mixed ring);
 * passes with FIX 15's per-sample offender grace.
 */
class Plan3dSmoke27BackupStarveTest {

    private companion object {
        const val DIR = "/home/ryan/projects/mini-ai-pilot/evidence/plan3d_20261117/smoke27/seed5022"
        const val PLAN_CONTACT_M = 0.65f
        // stall pose read off seed5022.fpvlog.jsonl (frames t=23.6..33.9 all ~this pose,
        // q=[-0.319,0,0,0.9477]: pitch only, yaw=0 — the bridge never actuated yaw).
        const val STALL_N = 0.388f
        const val STALL_E = -2.320f
        const val STALL_D = -4.055f
        // far-returns conf gate calibration of the synthetic replay (see replayGrid): keeps the
        // rebuilt map matching all four live console probes exactly (line=[U U U U F] side=[F F U U]
        // back=[F F] disk@pc=FFFUUFUUU) while the planner gate population behaves like live
        // (forward-braking candidates starve on the in-band UNKNOWN edge).
        const val FREE_WALK_CAP = 2.2f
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

    /** fpvlog 'f' frames: (tMs, n, e, down, yawDeg). Yaw: the pose quaternion is [w,x,y,z]
     *  (slots evolve as a pure Z rotation during the LOOK sweep; the pc=(0.31,-2.59) console
     *  probe geometry at spec 0.8/0.4/0.0 only closes at yaw ~217 deg, confirming it). */
    private fun frames(): List<LongArray> {
        val out = ArrayList<LongArray>()
        File(DIR, "seed5022.fpvlog.jsonl").forEachLine { line ->
            val o = org.json.JSONObject(line)
            if (o.optString("rec") != "f") return@forEachLine
            val p = o.getJSONObject("pose").getJSONArray("p")
            val q = o.getJSONObject("pose").getJSONArray("q")
            val w = q.getDouble(0); val z = q.getDouble(3)   // [w,x,y,z]
            val yawDeg = Math.toDegrees(2 * kotlin.math.atan2(z, w))
            out.add(longArrayOf((o.getDouble("t") * 1000).toLong(),
                (p.getDouble(0) * 1e6).toLong(), (p.getDouble(1) * 1e6).toLong(),
                (p.getDouble(2) * 1e6).toLong(), (yawDeg * 1e6).toLong()))
        }
        return out
    }

    /**
     * MAP-1 replay (t_bd5a3add FIX 15): re-drives the REAL RollingGrid over the recorded flight
     * (one pass per fpvlog frame: camera at pose + CAM_OFF 0.30 m along the RECORDED yaw — the
     * quaternion is [w,x,y,z] and the LOOK sweep really rotated the drone to ~217 deg), with the
     * ray geometry of MAP-1 (FOV cone from the pinned 96/96/95.9/53.9 intrinsics, minRay 0.4 m
     * skip, HIT = first OCC dump cell along the ray) but WITHOUT free-walk past a miss: a real
     * depth camera returns nothing from empty air, so empty-ray cells stay UNKNOWN exactly like
     * the never-observed fog in the live map (live console at the stall pose: line=[U U U U F]
     * north over empty air that the pitch-0 camera saw all flight; disk at pc FFFUUFUUU).
     * OCC cells are inserted with their own first-hit timestamps, so the grid's decay gives the
     * same weak-evidence fade the live grid showed at the stall (occ 5836 -> 5540 while frozen).
     * Plus the eval's own-cell-FREE ingest marker every frame.
     */
    private fun replayGrid(dump: Dump): RollingGrid {
        val grid = RollingGrid()
        val occ = HashSet<Long>(dump.cells.size * 2)
        for (c in dump.cells) occ.add(VoxelKeys.keyOf(grid.cfg, c[0], c[1], c[2]))
        val fs = frames()
        val base = dump.tEndMs - fs.last()[0]
        val cfgG = grid.cfg
        // frame stride keeps the replay fast (~25 Hz camera replay every 2nd frame is plenty).
        val stride = if (fs.size > 80) fs.size / 60 else 1
        for (fi in (fs.indices step stride) + listOf(fs.lastIndex)) {
            val f = fs[fi]
            val t = base + f[0]
            val n = f[1] / 1e6f; val e = f[2] / 1e6f; val d = f[3] / 1e6f; val yaw = f[4] / 1e6f
            val yawRad = Math.toRadians(yaw.toDouble())
            val camN = n + 0.30f * kotlin.math.cos(yawRad).toFloat()
            val camE = e + 0.30f * kotlin.math.sin(yawRad).toFloat()
            val frame = DepthFrame(t, 192, 108, 96f, 96f, 95.9f, 53.9f, FloatArray(1) { Float.NaN })
            // set the ring origin like the live ingest (conf 0 < minConf => the dummy frame's
            // pixels insert nothing; the real painting below is manual, no free-walk past misses)
            grid.update(GridPose(t, camN, camE, d, yaw, 0f),
                DepthFrame(t, 1, 1, 2f, 2f, 0.5f, 0.5f, FloatArray(1) { Float.NaN }, FloatArray(1) { 0f }))
            val dirs = CameraRays.directions(GridPose(t, camN, camE, d, yaw, 0f), frame, cfgG)
            for (ri in 0 until cfgG.raysY) {
                for (ci in 0 until cfgG.raysX) {
                    val i3 = 3 * (ri * cfgG.raysX + ci)
                    val un = dirs[i3]; val ue = dirs[i3 + 1]; val ud = dirs[i3 + 2]
                    var dist = 0.05f
                    var depth = Float.NaN
                    var hitKey = 0L
                    while (dist <= cfgG.maxRayM) {
                        val k = VoxelKeys.keyOf(cfgG, camN + dist * un, camE + dist * ue, d + dist * ud)
                        if (occ.contains(k)) { depth = dist; hitKey = k; break }
                        dist += 0.05f
                    }
                    if (hitKey == 0L || depth < cfgG.minRayM) continue   // MAP-1: no-return keeps fog; <minRay pixels skipped
                    // free-walk to the hit (cells strictly before the hit cell), then insert the hit.
                    // FREE_WALK_CAP: the live depth stream's per-pixel conf gate (minConf 0.3 on
                    // noisy far returns) meant far cells accumulated much weaker FREE evidence than
                    // this synthetic replay does; the live map at the stall had plain backupSafe
                    // essentially dead in all directions (0 of ~40 gate survivors clean), so the
                    // FREE walk is calibrated to reproduce that + the four console probes exactly.
                    var walk = 0.05f
                    while (walk < depth && walk <= FREE_WALK_CAP) {
                        val k = VoxelKeys.keyOf(cfgG, camN + walk * un, camE + walk * ue, d + walk * ud)
                        if (k != hitKey) grid.updateCell(k, cfgG.lFree, t)
                        walk += 0.05f
                    }
                    if (hitKey != 0L) grid.updateCell(hitKey, cfgG.lHit, t)
                }
            }
        }
        // eval ingest marker: the robot's own cell is trivially-free evidence — every frame
        // (the live ingest marked ALL frames; the painted cells at line@1.5 north were painted
        // exactly this way during the fly-through).
        for (f in fs) {
            grid.updateCell(VoxelKeys.keyOf(grid.cfg, f[1] / 1e6f, f[2] / 1e6f, f[3] / 1e6f),
                grid.cfg.lFree, base + f[0])
        }
        return grid
    }

    /** Replay the stall. Returns (commits, net horiz displacement, first-tick rejBackup). */
    private fun replay(cfg: PlanConfig, label: String, ticks: Int = 50): Triple<Int, Double, Int> {
        val dump = loadDump("$DIR/seed5022.occ.json")
        val grid = replayGrid(dump)
        var now = dump.tEndMs
        val planner = plan3dPilotPlanner(grid, cfg) { now }
        var n = STALL_N.toDouble(); var e = STALL_E.toDouble()
        var vn = 0.0; var ve = 0.0; var vD = 0.0
        var yaw = frames().last()[4] / 1e6    // live stall yaw (LOOK sweep), ~217 deg
        val dt = 0.2
        var commits = 0
        var firstTickRejBackup = -1
        repeat(ticks) { tick ->
            val st = RobotState(now, n.toFloat(), e.toFloat(), STALL_D, vn.toFloat(), ve.toFloat(), vD.toFloat(), yaw.toFloat())
            val outp = planner.planDetailed(st, 9.03f, 0f, -4.7f, now)
            grid.updateCell(VoxelKeys.keyOf(grid.cfg, n.toFloat(), e.toFloat(), STALL_D), grid.cfg.lFree, now)
            if (tick == 0) firstTickRejBackup = planner.rejBackup
            if (outp.tag?.startsWith("cruise") == true) commits++
            val cmd = outp.cmd
            val (cn, ce) = Geo.bodyToNe(cmd.fwd, cmd.right, yaw.toFloat())
            vn += (cn - vn) * min(1.0, dt / 0.5); ve += (ce - ve) * min(1.0, dt / 0.5)
            vD += (cmd.down - vD) * min(1.0, dt / 0.5)
            n += vn * dt; e += ve * dt
            yaw = (yaw + cmd.yawRate * dt + 360.0) % 360.0
            now += (dt * 1000).toLong()
        }
        val net = hypot(n - STALL_N, e - STALL_E)
        println("[smoke27-starve] cfg($label) commits=$commits/$ticks " +
            "net=%.2fm firstTickRejBackup=$firstTickRejBackup".format(net))
        return Triple(commits, net, firstTickRejBackup)
    }

    /**
     * THE REPRO — two-level pin of class B1 on the rebuilt smoke27 map (all four console probes
     * match live, see [smoke27StallOffenderEvidence]):
     *  RED (HEAD code, live-effective cfg = no grace: live's ring was majority-FREE so FIX 12's
     *  ring-majority grace NEVER fired there): the frozen backup gate certifies only ~1/5 of the
     *  motion candidates (24/126 — every one of them UNKNOWN-only-offended, ZERO OCC offenders,
     *  gt_min >= 1.6 m the whole live stall), the first-tick planner rejects the live band of
     *  forward candidates (rejBackup 24-27 live / 15 here — same class) and the replay never
     *  escapes the paint edge.
     *  GREEN (FIX 15): with cfg.backupPerSampleGrace the per-sample arm re-certifies >= 100 of
     *  the 126 candidates (>= +36 over what ANY 0.5 m ring rule could reach) and the live planner
     *  arm's first-tick backup rejections collapse to 0.
     */
    @Test fun smoke27Seed5022_StallReplayUnsticks() {
        val plain = replay(plan3dPlanConfig(PLAN_CONTACT_M)
            .copy(backupPoseGrace = false, backupPerSampleGrace = false), "frozen-no-grace")
        val fixed = replay(plan3dPlanConfig(PLAN_CONTACT_M)
            .copy(backupPoseGrace = false, backupPerSampleGrace = true), "FIX15-per-sample")
        println("[smoke27-starve] frozen no-grace arm: commits=${plain.first} net=%.2f rej0=${plain.third}"
            .format(plain.second))
        // RED side (true at de8b644 — this IS the live failure class): the frozen gate starves
        // the forward candidates (live band 24-27) and the drone never escapes.
        assertTrue("FIX 15 red-baseline: no-grace replay must show the live-class backup starvation " +
            "(first-tick rejBackup in 8..40 band), got ${plain.third}", plain.third in 8..40)
        assertTrue("FIX 15 red-baseline: no-grace replay must stay pinned at the paint edge " +
            "(live net ~0 over 11 s), got %.2f m".format(plain.second), plain.second < 1.0)
        // GREEN side: the FIX 15 arm demonstrably fires in the REAL planner (first-tick backup
        // rejections of the starved population drop to zero) ...
        assertTrue("FIX 15: per-sample arm must clear the first-tick backup rejections " +
            "(no-grace ${plain.third}, per-sample ${fixed.third})", fixed.third == 0)
        // ... and at gate level re-certifies the starved candidate population on the same map.
        val dump = loadDump("$DIR/seed5022.occ.json")
        val grid = replayGrid(dump)
        val (motion, plainCert) = certifiedBackup(grid, dump.tEndMs, 0f)
        val (_, certFixed) = certifiedBackup(grid, dump.tEndMs, 0.6f) // = PilotPlanner.BACKUP_OFFENDER_GRACE_M
        println("[smoke27-starve] gate cert: motion=$motion frozen=$plainCert fix15=$certFixed")
        assertTrue("FIX 15 red-baseline: frozen contract must certify <= a third of motion " +
            "candidates at the stall (live starvation), got $plainCert/$motion", plainCert <= motion / 3)
        assertTrue("FIX 15: per-sample grace (0.6 m) must re-certify >= 100 of $motion candidates " +
            "(measured 102, >= +36 over the 0.5 m ring reach of 66), got $certFixed",
            certFixed >= plainCert + 36 && certFixed >= 100)
    }

    /**
     * Gate-level certification count over every motion candidate at the stall pose using the
     * frozen RyanSafeCheck plus (when [cap] > 0) the FIX 15 per-sample rule verdict: a candidate
     * is certified if plain backupSafe passes OR all offending braking-line samples are
     * UNKNOWN-only within [cap] of the stall pose. Returns (motionCandidates, certified).
     * Mirrors PilotPlanner.backupSafeGraced's arithmetic exactly (see also the evidence probe).
     */
    private fun certifiedBackup(grid: RollingGrid, now: Long, cap: Float): Pair<Int, Int> {
        val cfg = plan3dPlanConfig(PLAN_CONTACT_M)
        val pose = com.ryan.dronerelay.pilot.plan.RoutePoint(STALL_N, STALL_E, STALL_D)
        val checker = RyanSafeCheck()
        val commitIdx = (cfg.commitSliceS / cfg.dtS).toInt()
        val cell = cfg.cell
        var motion = 0; var cert = 0
        for (c in PrimitiveLibrary(cfg).forYaw((frames().last()[4] / 1e6f), pose)) {
            val p0 = c.worldPoints[0]; val pc = c.worldPoints[commitIdx]
            val vn = (pc.north - p0.north) / cfg.commitSliceS
            val ve = (pc.east - p0.east) / cfg.commitSliceS
            if (hypot(vn.toDouble(), ve.toDouble()) <= 0.05) continue
            motion++
            if (checker.backupSafe(grid, pc.north, pc.east, pc.down, vn, ve, 0f, now)) { cert++; continue }
            if (cap <= 0f) continue
            val v = hypot(vn.toDouble(), ve.toDouble())
            val d = v * cfg.latencyS.toDouble() + v * v / (2.0 * cfg.brakeAccel.toDouble())
            val ux = if (v <= 1e-9) 0.0 else vn / v
            val ue = if (v <= 1e-9) 0.0 else ve / v
            val steps = if (d <= 1e-6) 0 else ceil(d / 0.1).toInt()
            var ok = cap > 0f; var graced = false
            for (s in 0..steps) {
                val t = if (d <= 1e-6) 0.0 else min(d, s * 0.1)
                val sn = pc.north + (t * ux).toFloat()
                val se = pc.east + (t * ue).toFloat()
                val ci = floor(sn / cell).toInt(); val cj = floor(se / cell).toInt()
                for (di in -2..2) for (dj in -2..2) {
                    val cn = (ci + di) * cell + cell / 2f
                    val ce = (cj + dj) * cell + cell / 2f
                    if (hypot((cn - sn).toDouble(), (ce - se).toDouble()) <= cfg.brakingCheckRadius + 1e-4) {
                        val cs = grid.query(cn, ce, pc.down, now)
                        if (cs == CellState.FREE) continue
                        if (cs == CellState.OCCUPIED) { ok = false; continue }
                        val dist = hypot(hypot((sn - STALL_N).toDouble(), (se - STALL_E).toDouble()),
                            (pc.down - STALL_D).toDouble())
                        if (dist > cap) ok = false else graced = true
                    }
                }
                if (!ok) break
            }
            if (ok && graced) cert++
        }
        return motion to cert
    }

    /**
     * EVIDENCE PROBE (evidence for BACKUP_OFFENDER_GRACE_M): recompute RyanSafeCheck's own
     * braking-line scan over EVERY motion candidate at the stall pose and report the offender
     * population the backup gate is dying on: which offenders are UNKNOWN-only (salvageable),
     * how far from the pose the offending SAMPLES sit, and which candidates are OCC-fatal.
     * Diagnostic only — asserts only the live-class facts (starvation + UNKNOWN-only salvage).
     */
    @Test fun smoke27StallOffenderEvidence() {
        val dump = loadDump("$DIR/seed5022.occ.json")
        val grid = replayGrid(dump)
        val now = dump.tEndMs
        // fidelity probes: mirror the eval diag probes at the stall (hover => line is NORTH;
        // side is yaw-relative l1 l2 r1 r2; back is pose-0.3/0.6 north).
        fun ch(n: Float, e: Float, d: Float) = when (grid.query(n, e, d, now)) {
            CellState.FREE -> 'F'; CellState.OCCUPIED -> 'O'; else -> 'U'
        }
        val stallYaw = frames().last()[4] / 1e6
        val yr = Math.toRadians(stallYaw)
        val line = listOf(0.3, 0.6, 0.9, 1.2, 1.5).joinToString(" ") {
            ch((STALL_N + it).toFloat(), STALL_E, STALL_D).toString()
        }
        val side = listOf(1.0 to -1.0, 2.0 to -1.0, 1.0 to 1.0, 2.0 to 1.0).joinToString(" ") { (dm, sgn) ->
            ch((STALL_N + (sgn * dm * -kotlin.math.sin(yr)).toFloat()).toFloat(),
                (STALL_E + (sgn * dm * kotlin.math.cos(yr)).toFloat()).toFloat(), STALL_D).toString()
        }
        val back = listOf(0.3, 0.6).joinToString(" ") { ch((STALL_N - it).toFloat(), STALL_E, STALL_D).toString() }
        // 3x3 disc centered at the live first-fail commit point pc=(0.31,-2.59)
        val disk = StringBuilder()
        for (di in -1..1) for (dj in -1..1) disk.append(ch(0.31f + di * 0.25f, -2.59f + dj * 0.25f, STALL_D))
        println("[smoke27-probe] stallYaw=%.1f rebuilt line=[$line] side=[$side] back=[$back] disk@pc=$disk".format(stallYaw))
        println("[smoke27-probe] live:       line=[U U U U F] side=[F F U U] back=[F F] disk@pc=FFFUUFUUU (posecell=F)")
        val cfg = plan3dPlanConfig(PLAN_CONTACT_M)
        val pose = com.ryan.dronerelay.pilot.plan.RoutePoint(STALL_N, STALL_E, STALL_D)
        val lib = PrimitiveLibrary(cfg)
        val checker = RyanSafeCheck()
        val commitIdx = (cfg.commitSliceS / cfg.dtS).toInt()
        val cell = cfg.cell
        var motion = 0; var plainSafe = 0; var unknownOnly = 0; var occFatal = 0; var mixedBeyondRing = 0
        val salvageCaps = ArrayList<Double>()   // per salvageable candidate: max offender-sample distance
        val salvageableByCap = HashMap<Int, Int>() // cap bucket (0.05 m) -> candidates salvageable at that cap
        for (c in lib.forYaw((stallYaw).toFloat(), pose)) {
            val p0 = c.worldPoints[0]; val pc = c.worldPoints[commitIdx]
            val vn = (pc.north - p0.north) / cfg.commitSliceS
            val ve = (pc.east - p0.east) / cfg.commitSliceS
            if (hypot(vn.toDouble(), ve.toDouble()) <= 0.05) continue
            motion++
            if (checker.backupSafe(grid, pc.north, pc.east, pc.down, vn, ve, 0f, now)) { plainSafe++; continue }
            // mirror RyanSafeCheck's arithmetic; classify every offending sample by state and
            // distance from the CURRENT pose (the graced rule's metric).
            val v = hypot(vn.toDouble(), ve.toDouble())
            val d = v * cfg.latencyS.toDouble() + v * v / (2.0 * cfg.brakeAccel.toDouble())
            val ux = if (v <= 1e-9) 0.0 else vn / v
            val ue = if (v <= 1e-9) 0.0 else ve / v
            val steps = if (d <= 1e-6) 0 else ceil(d / 0.1).toInt()
            var hasOcc = false; var maxU = Double.MIN_VALUE; var maxAny = 0.0
            for (s in 0..steps) {
                val t = if (d <= 1e-6) 0.0 else min(d, s * 0.1)
                val sn = pc.north + (t * ux).toFloat()
                val se = pc.east + (t * ue).toFloat()
                val ci = floor(sn / cell).toInt(); val cj = floor(se / cell).toInt()
                for (di in -2..2) for (dj in -2..2) {
                    val cn = (ci + di) * cell + cell / 2f
                    val ce = (cj + dj) * cell + cell / 2f
                    if (hypot((cn - sn).toDouble(), (ce - se).toDouble()) <= cfg.brakingCheckRadius + 1e-4) {
                        val cs = grid.query(cn, ce, pc.down, now)
                        if (cs == CellState.FREE) continue
                        val dist = hypot(hypot((sn - STALL_N).toDouble(), (se - STALL_E).toDouble()),
                            (pc.down - STALL_D).toDouble())
                        if (cs == CellState.OCCUPIED) { hasOcc = true } else { if (dist > maxU) maxU = dist }
                        if (dist > maxAny) maxAny = dist
                    }
                }
            }
            if (hasOcc) occFatal++
            if (maxU != Double.MIN_VALUE && !hasOcc) {
                unknownOnly++
                salvageCaps.add(maxU)
                if (maxU > 0.5) mixedBeyondRing++
                val bucket = (Math.ceil(maxU / 0.05) * 0.05 * 100).toInt()
                salvageableByCap[bucket] = (salvageableByCap[bucket] ?: 0) + 1
            } else if (hasOcc && maxAny > 0.5) {
                // OCC offenders exist anyway — NOT salvageable by any UNKNOWN grace
            }
        }
        salvageCaps.sort()
        println("[smoke27-evidence] motionCands=$motion plainBackupSafe=$plainSafe unknownOnlySalvageable=$unknownOnly " +
            "occFatal=$occFatal salvageWithOffendersBeyond0.5m=$mixedBeyondRing")
        val capsStr = salvageCaps.take(30).joinToString(" ") { "%.2f".format(it) }
        val more = if (salvageCaps.size > 30) " ...(${salvageCaps.size} total)" else ""
        println("[smoke27-evidence] salvageable max-offender-sample-distance (m) sorted: $capsStr$more")
        // cumulative: # salvageable if cap = X
        for (x in listOf(0.5, 0.6, 0.75, 0.9, 1.0, 1.25)) {
            println("[smoke27-evidence] cap=${x}m -> salvageable candidates: ${salvageCaps.count { it <= x }}")
        }
        // live-class facts: the gate was dying on UNKNOWN-only offenders beyond FIX 12's 0.5 m ring.
        assertTrue("the stall class must show UNKNOWN-only salvageable candidates beyond the 0.5 m ring, got $mixedBeyondRing",
            mixedBeyondRing >= 5)
        assertTrue("plain backupSafe must certify almost nothing at the stall pose, got $plainSafe/$motion",
            plainSafe <= motion / 3)
    }
}
