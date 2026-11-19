package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.log.FpvlogWriter
import com.ryan.dronerelay.pilot.map.GridView
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan.Behavior
import com.ryan.dronerelay.pilot.plan.FollowTarget
import com.ryan.dronerelay.pilot.plan.RoutePoint
import com.ryan.dronerelay.pilot.plan.followCarrot
import com.ryan.dronerelay.pilot.plan.followCarrotHysteresis
import com.ryan.dronerelay.pilot.plan.followStallMs
import com.ryan.dronerelay.pilot.plan.hoverLookCmd
import com.ryan.dronerelay.pilot.plan.standoffBand
import com.ryan.dronerelay.pilot.plan3d.Box
import com.ryan.dronerelay.pilot.plan3d.FollowMonitor
import com.ryan.dronerelay.pilot.plan3d.FollowVerdict
import com.ryan.dronerelay.pilot.plan3d.FollowVerdictHit
import com.ryan.dronerelay.pilot.plan3d.PoseTrue
import com.ryan.dronerelay.pilot.plan3d.VerdictMonitor
import com.ryan.dronerelay.pilot.plan3d.boxesFromJsonArray
import com.ryan.dronerelay.pilot.plan3d.horizDist
import com.ryan.dronerelay.pilot.plan3d.minBoxClearance
import com.ryan.dronerelay.pilot.plan3d.pointBoxDistance
import com.ryan.dronerelay.pilot.plan3d.twinContactDistanceM
import com.ryan.dronerelay.pilot.plan3d.parseDepthJson
import com.ryan.dronerelay.pilot.plan3d.parsePoseTrue
import com.ryan.dronerelay.pilot.predict.LatencyPredictor
import com.ryan.dronerelay.pilot.ports.RobotState
import com.ryan.dronerelay.pilot.safety.SafetyAction
import com.ryan.dronerelay.pilot.safety.SafetyConfig
import com.ryan.dronerelay.pilot.safety.SafetyInput
import com.ryan.dronerelay.pilot.safety.SafetyLayer
import com.ryan.dronerelay.pilot.sim.SimCodec
import org.json.JSONArray
import org.json.JSONObject
import java.io.BufferedOutputStream
import java.io.DataInputStream
import java.io.DataOutputStream
import java.io.File
import java.net.Socket
import java.util.concurrent.ConcurrentLinkedQueue
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicReference
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.ceil
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.system.exitProcess

/**
 * FOL-1 FOLLOW-WITH-AVOIDANCE CLOSED-LOOP EVAL. Plan3dEval's sibling: the same rig choreography
 * (scene_load -> takeoff -> climb -> settle -> spawn-guard -> depth -> closed 150 ms plan loop ->
 * alt floor/ceiling + stale-feed guards -> verdict -> land), but the GOAL is a moving person the
 * bridge walks through the scene:
 *
 *   C  target_spawn / target_walk / target_stop       (bridge contract, verified on simvm 9930)
 *   G  ~10 Hz {t,n,e,alt,yaw_deg,speed,done}         alt = object CENTER above ground
 *
 * Each plan tick the carrot is followCarrot(person, drone) (lead + standoff, pilot-pure), handed
 * to PilotPlanner as an ordinary goal; cfg.wVisibility > 0 activates the FOL-1 visibility term so
 * the planner prefers candidates whose endpoint still SEES the person (keep-in-view). A person
 * column mask (clearPersonColumn) keeps the walking person from mapping as a wall, and the person
 * is a moving Box for every crash/GT clearance check. Per-seed metrics: in_view_frac, occl_frac,
 * distance stats, plus the PLAN-3Da plan_ms / gt_min / gt_viol columns.
 *
 * Usage: PlanFollowEval [--seeds 5000] [--sim-host h[:p]] [--follow-scenes fol1_scenes.json]
 *                       [--out-dir plan_follow_eval] [--max-s 180] [--rays 448] [--standoff 4]
 *                       [--w-vis 0.8] [--lead 0.3] [--target-lead 1.0] [--walk-speed 0.7]
 *                       [--speed-floor 0.6] [--nose-bias 0.5] [--stuck-hover-s 5]
 *                       [--hyst-release 1.5] [--hyst-stall 0.15] [--dry]
 * Exit 0 even on seed failures (it is an eval); non-zero only for connect/infra failures.
 */

private const val F_CAM_OFF_M = 0.30f        // depth viewpoint ahead of pose (SIM-1 calibration, = FollowCam default)
private const val F_CRASH_MARGIN_M = 0.65f   // twin DRONE_CONTACT_M contact sphere (same semantics as Plan3dEval FIX 7a)
private const val F_CRUISE_ALT_M = 4.7f      // locked cruise altitude AGL
private const val F_SEND_INTERVAL_MS = 95L   // >= 10 Hz V cadence
private const val PERSON_CENTER_ALT_M = 0.875f
// FOL-1 FIX 2 (smoke seed5000: alt sank to 3.3 m because the default -0.25 climb sits under the
// twin's sub-0.35 m/s dead zone and never actuates — FIX-11b lesson). The FOLLOW runner arms a
// stronger climb and engages BEFORE the sink reaches 4.0 m; band release stays 4.55 (parameter
// defaults keep the frozen Plan3dAltFloorTest semantics untouched).
private const val F_FOLLOW_FLOOR_CLIMB_DOWN = -0.45f
private const val F_FOLLOW_FLOOR_ENGAGE_AGL_M = 4.25f

/** One follow scene: the person's walk polyline in ground (n,e) metres + person dimensions. */
data class FollowSceneDef(
    val seed: Int,
    val path: List<DoubleArray>,
    val speed: Float,
    val personW: Float,
    val personH: Float,
)

/** Latest parsed G frame (local receive clock tMs, PILOT-CORE clock rule). */
data class FollowG(val tMs: Long, val n: Float, val e: Float, val alt: Float,
                   val yawDeg: Float, val speed: Float, val done: Boolean)

fun loadFollowScenes(path: String): Map<Int, FollowSceneDef> {
    val root = JSONObject(File(path).readText())
    val map = LinkedHashMap<Int, FollowSceneDef>()
    val seeds = root.getJSONArray("seeds")
    for (i in 0 until seeds.length()) {
        val s = seeds.getJSONObject(i)
        val arr = s.getJSONArray("path")
        val pts = ArrayList<DoubleArray>(arr.length())
        for (j in 0 until arr.length()) {
            val p = arr.getJSONArray(j)
            pts.add(doubleArrayOf(p.getDouble(0), p.getDouble(1)))
        }
        require(pts.size >= 2) { "scene ${s.getInt("seed")}: path needs >= 2 points" }
        val person = s.getJSONObject("person")
        map[s.getInt("seed")] = FollowSceneDef(
            s.getInt("seed"), pts,
            s.optDouble("speed", 1.0).toFloat(),
            person.getDouble("w").toFloat(), person.getDouble("h").toFloat(),
        )
    }
    return map
}

/** Parse a bridge `G` follow-target payload (recvMs = LOCAL receive time, never j.t). */
fun parseFollowG(j: JSONObject, recvMs: Long): FollowG = FollowG(
    recvMs,
    j.getDouble("n").toFloat(), j.getDouble("e").toFloat(), j.getDouble("alt").toFloat(),
    j.optDouble("yaw_deg", 0.0).toFloat(), j.optDouble("speed", 0.0).toFloat(),
    j.optBoolean("done", false),
)

/**
 * Target ground velocity: finite difference of G positions over the newest samples inside a 1 s
 * sliding window; falls back to speed*cos/sin(yaw) when fewer than two usable samples exist or the
 * window is too short. Pure — pinned by PlanFollowEvalTest.
 */
fun followTargetVel(samples: List<Triple<Long, Float, Float>>, speed: Float, yawDeg: Float): Pair<Float, Float> {
    if (samples.size >= 2) {
        val last = samples.last()
        val first = samples.first { last.first - it.first <= 1_000 }
        val dt = (last.first - first.first) / 1_000.0
        if (dt >= 0.4) {
            return Pair(((last.second - first.second) / dt).toFloat(), ((last.third - first.third) / dt).toFloat())
        }
    }
    val r = Math.toRadians(yawDeg.toDouble())
    return Pair((speed * cos(r)).toFloat(), (speed * sin(r)).toFloat())
}

/** The person as a TRUE box for crash/GT checks: w x w footprint, h tall, centred at alt above the floor. */
fun personBoxOf(g: FollowG, w: Float, h: Float): Box =
    Box(g.n, g.e, -g.alt, w, w, h)

/**
 * TARGET MASK: free-mark every cell whose CENTRE sits within [radiusM] HORIZONTALLY of the person
 * and whose down-centre is inside [downLoM, downHiM] (the person column: feet 0 .. head -1.75 plus
 * slack, locked [-1.85, 0.1] by the FOL1 contract). A walking person is not an obstacle to map;
 * without this the depth paint would let the drone fear the very person it must follow. Iterates
 * the cell lattice directly (not just painted cells) so UNKNOWN cells in the column become honest
 * FREE evidence; same eraseDelta saturation trick as clearGroundPlane. Returns cells marked.
 */
fun clearPersonColumn(
    grid: GridView, targetN: Float, targetE: Float, nowMs: Long,
    radiusM: Float = 0.75f, downLoM: Float = -1.85f, downHiM: Float = 0.1f,
): Int {
    val c = grid.cfg.cell
    val eraseDelta = grid.cfg.lMin - grid.cfg.lMax
    val i0 = VoxelKeys.cellIndex(grid.cfg, targetN - radiusM)
    val i1 = VoxelKeys.cellIndex(grid.cfg, targetN + radiusM)
    val j0 = VoxelKeys.cellIndex(grid.cfg, targetE - radiusM)
    val j1 = VoxelKeys.cellIndex(grid.cfg, targetE + radiusM)
    val k0 = VoxelKeys.cellIndex(grid.cfg, downLoM)
    val k1 = VoxelKeys.cellIndex(grid.cfg, downHiM)
    var marked = 0
    var i = i0
    while (i <= i1) {
        var j = j0
        while (j <= j1) {
            var k = k0
            while (k <= k1) {
                grid.updateCell(VoxelKeys.packIdx(i, j, k), eraseDelta, nowMs)
                marked++
                k++
            }
            j++
        }
        i++
    }
    return marked
}

/**
 * Project world point (pn,pe,pd) into the D-frame pixel space with the camera at pose + fwd*camOff
 * (yaw-then-pitch NED axes, pitch negative = down). Null when xFwd <= frontMinM or the pixel falls
 * outside [0,w) x [0,h). Pure — pinned by PlanFollowEvalTest.
 */
fun projectCamPoint(
    pn: Float, pe: Float, pd: Float,
    poseN: Float, poseE: Float, poseD: Float, yawDeg: Float, pitchDeg: Float, camOffM: Float,
    fx: Float, fy: Float, cx: Float, cy: Float, w: Int, h: Int, frontMinM: Float = 0.3f,
): Pair<Int, Int>? {
    val yaw = Math.toRadians(yawDeg.toDouble())
    val pitch = Math.toRadians(pitchDeg.toDouble())
    val cyw = cos(yaw).toFloat(); val syw = sin(yaw).toFloat()
    val cp = cos(pitch).toFloat(); val sp = sin(pitch).toFloat()
    val camN = poseN + camOffM * cyw
    val camE = poseE + camOffM * syw
    val vn = pn - camN; val ve = pe - camE; val vd = pd - poseD
    val xF = vn * (cp * cyw) + ve * (cp * syw) + vd * (-sp)
    if (xF <= frontMinM) return null
    val xR = vn * (-syw) + ve * cyw
    val xD = vn * (sp * cyw) + ve * (sp * syw) + vd * cp
    val col = Math.round(cx + fx * xR / xF).toInt()
    val row = Math.round(cy + fy * xD / xF).toInt()
    return if (col in 0 until w && row in 0 until h) Pair(col, row) else null
}

/**
 * Occlusion test: sample the drone->point segment every ~stepM metres (ENDPOINTS EXCLUDED — the
 * target point sitting near a box must not self-occlude); occluded when any interior sample lies
 * inside (or within epsM of) one of [boxes]. The person box itself is excluded from the boxes by
 * the caller. Pure.
 */
fun rayOccludedByBoxes(
    n0: Float, e0: Float, d0: Float, n1: Float, e1: Float, d1: Float,
    boxes: List<Box>, stepM: Float = 0.1f, epsM: Float = 0.05f,
): Boolean {
    if (boxes.isEmpty()) return false
    val dn = n1 - n0; val de = e1 - e0; val dd = d1 - d0
    val len = sqrt(dn * dn + de * de + dd * dd)
    if (len < 2f * stepM) return false
    val steps = max(2, ceil(len / stepM).toInt())
    for (s in 1 until steps) {
        val t = s.toFloat() / steps
        val n = n0 + dn * t; val e = e0 + de * t; val d = d0 + dd * t
        for (b in boxes) if (pointBoxDistance(n, e, d, b, 0f) < epsM) return true
    }
    return false
}

private class FollowResultsFile(val path: File) {
    val rows = JSONArray()
    fun add(row: JSONObject) { rows.put(row); path.writeText(rows.toString(1) + "\n") }
}

fun main(args: Array<String>) {
    // ---- FOL-1b changes to the FOLLOW runner defaults (this card) --------------------------
    // standoff 5 -> 4 (nose-bias keeps the person centred at the tighter band edge),
    // speed-floor 0.9 -> 0.6 (P3Dc: the margin rescale did NOT close the 0.24-0.48 m smear
    // leaks; 3/16 crashes measured at floor 0.9, floor 0.4 never moved the twin — the honest
    // envelope is 0.6), NEW nose-bias 0.5 (wNoseBias -> noseConeAlign centres the person),
    // NEW stuck-hover-s 5 (north-star rule 7: after 5 s with no CRUISE/ARRIVE commit, hold
    // position + proportional nose-on-target yaw; altitude stays with the planner), NEW
    // carrot hysteresis --hyst-release 1.5 / --hyst-stall 0.15 (seed-5014 oscillation kill).
    // speedCap = max(1.5, floor+0.3) is unchanged.
    val parsed = try { SimpleArgs.parse(args) } catch (e: IllegalArgumentException) {
        System.err.println("[follow] ${e.message}"); exitProcess(64)
    }
    val scenesPath = SimpleArgs.str(parsed, "follow-scenes",
        "/home/ryan/projects/mini-ai-pilot/pilot/nav1r/fol1_scenes.json")
    val outDir = File(SimpleArgs.str(parsed, "out-dir", "plan_follow_eval")).apply { mkdirs() }
    val maxMs = (SimpleArgs.float(parsed, "max-s", 180f) * 1000L).toLong()
    val planContactM = SimpleArgs.float(parsed, "plan-contact-m", 0.65f)
    val groundElevDownM = SimpleArgs.float(parsed, "ground-elevation-m", 0f)
    val gridCfg = try { plan3dGridConfig(SimpleArgs.int(parsed, "rays", 448)) } catch (e: IllegalArgumentException) {
        System.err.println("[follow] --rays: ${e.message}"); exitProcess(64)
    }
    val leadS = SimpleArgs.float(parsed, "lead", 0.3f)
    val standoffM = SimpleArgs.float(parsed, "standoff", 4f)   // FOL-1b: 5 -> 4 (nose-bias keeps the target centred at the tighter standoff)
    val wVis = SimpleArgs.float(parsed, "w-vis", 0.8f)
    val targetLeadS = SimpleArgs.float(parsed, "target-lead", 1.0f)
    val walkSpeed = SimpleArgs.float(parsed, "walk-speed", 0.7f)
    // FOL-1 FIX 3 (smoke seed5000: committed slices were 0.33-0.56 m/s vs a 1.0 m/s walker —
    // the twin actuates 0.4-commands at ~0.33, FIX-11b). commitSpeedFloorMps raised in FOLLOW
    // mode, and speedCap follows the floor (max(1.5, floor+0.3)) so a high floor is never
    // rejected by the speed-rule cap. Pure config — no unit test; logged once per seed.
    // FOL-1b: 0.9 -> 0.6. P3Dc evidence: the margin rescale did NOT close the 0.24-0.48 m
    // smear leaks — 3/16 crashes measured at floor 0.9 while floor 0.4 never moved the twin;
    // the honest envelope is 0.6 (was: the 2026-11-19 A2 winner arm walk=0.7 floor=0.9).
    val speedFloor = SimpleArgs.float(parsed, "speed-floor", 0.6f)
    // FOL-1b NOSE-ON-TARGET YAW BIAS: weight on noseConeAlign in the planner score (0 disables).
    val noseBias = SimpleArgs.float(parsed, "nose-bias", 0.5f)
    // FOL-1b HOVER-AND-LOOK (north-star rule 7): seconds without a real motion commit (CRUISE or
    // ARRIVE) before the hover+look override arms; 0 disables.
    val stuckHoverS = SimpleArgs.float(parsed, "stuck-hover-s", 5f)
    // FOL-1b CARROT HYSTERESIS (seed-5014 oscillation class): re-anchor when the raw carrot has
    // drifted >= release metres AND the measured target speed is >= stall metres/second.
    val hystReleaseM = SimpleArgs.float(parsed, "hyst-release", 1.5f)
    val hystStallMps = SimpleArgs.float(parsed, "hyst-stall", 0.15f)
    val stuckHoverMs = (stuckHoverS * 1000L).toLong()
    val dry = parsed["dry"] == "true"
    val seeds = try {
        if (parsed.containsKey("seeds")) parseSeedSpec(parsed["seeds"]!!) else null
    } catch (e: IllegalArgumentException) { System.err.println("[follow] --seeds: ${e.message}"); exitProcess(64) }
    val scenes = try { loadFollowScenes(scenesPath) } catch (e: Exception) {
        System.err.println("[follow] cannot load follow scenes from $scenesPath: ${e.message}"); exitProcess(1)
    }
    val seedList = seeds ?: scenes.keys.toList()

    if (dry) {
        println("[follow] DRY scenes=${scenes.size} seeds=${seedList.size} standoff=${standoffBand(standoffM)} " +
            "w_vis=$wVis target_lead=$targetLeadS walk=$walkSpeed rays=${gridCfg.raysX}x${gridCfg.raysY} lead=$leadS " +
            "speed_floor=$speedFloor nose_bias=$noseBias stuck_hover_s=$stuckHoverS hyst=${hystReleaseM}m/${hystStallMps}mps")
        for (seed in seedList) {
            val sc = scenes[seed] ?: continue
            val len = sc.path.zipWithNext { a, b -> hypot(b[0] - a[0], b[1] - a[1]) }.sum()
            println("[follow] DRY seed=$seed wp=${sc.path.size} path_len_m=%.1f start=(%.1f,%.1f) end=(%.1f,%.1f)".format(
                len, sc.path.first()[0], sc.path.first()[1], sc.path.last()[0], sc.path.last()[1]))
        }
        exitProcess(0)
    }

    val sim = try { SimpleArgs.resolveSimEndpoint(parsed) } catch (e: IllegalArgumentException) {
        System.err.println("[follow] ${e.message}"); exitProcess(64)
    }
    var sock: Socket? = null
    for (i in 0 until 5) {
        try { sock = Socket(sim.host, sim.port).apply { tcpNoDelay = true }; break } catch (e: Exception) {
            println("[follow] connect ${i + 1}/5 failed: ${e.message}"); if (i < 4) Thread.sleep(2_000)
        }
    }
    val s = sock ?: run { System.err.println("[follow] CONNECT_FAIL ${sim.host}:${sim.port}"); exitProcess(1) }
    val out = DataOutputStream(BufferedOutputStream(s.getOutputStream()))
    val inp = DataInputStream(s.getInputStream())
    val sendLock = Any()
    val send: (Char, String) -> Boolean = { type, json ->
        synchronized(sendLock) {
            try { out.write(SimCodec.frame(type, json.toByteArray())); out.flush(); true } catch (e: Exception) { false }
        }
    }
    val sink = SimSink(send)

    // ---- reader thread: LOCAL stamps everywhere (PILOT-CORE clock rule) ----
    val latestDepth = AtomicReference<Pair<com.ryan.dronerelay.pilot.map.DepthFrame, Long>?>(null)
    val latestPose = AtomicReference<PoseTrue?>(null)
    val flyingSeen = AtomicBoolean(false)
    val sReplies = ConcurrentLinkedQueue<JSONObject>()
    val gFrames = ConcurrentLinkedQueue<Pair<JSONObject, Long>>()
    val readerLost = AtomicBoolean(false)
    Thread {
        try {
            while (true) {
                val (type, payload) = SimCodec.readFrame(inp) ?: break
                val now = System.currentTimeMillis()
                try {
                    when (type) {
                        'D' -> latestDepth.set(Pair(parseDepthJson(String(payload), now), now))
                        'P' -> latestPose.set(parsePoseTrue(String(payload), now))
                        'S' -> sReplies.add(JSONObject(String(payload)))
                        'G' -> gFrames.add(Pair(JSONObject(String(payload)), now))
                        'T' -> if (JSONObject(String(payload)).optBoolean("flying", false)) flyingSeen.set(true)
                        else -> Unit
                    }
                } catch (e: Exception) { System.err.println("[follow] bad ${type} frame: ${e.message}") }
            }
        } catch (_: Exception) { }
        readerLost.set(true)
    }.apply { isDaemon = true; name = "follow-read" }.start()

    send('C', """{"cmd":"enable"}""")
    println("[follow] connected ${sim.host}:${sim.port} seeds=${seedList.size} out=${outDir} rays=${gridCfg.raysX}x${gridCfg.raysY} " +
        "lead_s=$leadS standoff=${standoffBand(standoffM)} w_vis=$wVis target_lead=$targetLeadS walk=$walkSpeed")
    val tConn = System.currentTimeMillis()
    while (latestPose.get() == null) {
        if (readerLost.get() || System.currentTimeMillis() - tConn > 15_000) {
            System.err.println("[follow] no P pose within 15 s — bridge not streaming"); exitProcess(1)
        }
        Thread.sleep(20)
    }

    val results = FollowResultsFile(File(outDir, "results.json"))
    val counts = LinkedHashMap<String, Int>()
    for (v in listOf("ok", "crashed", "stuck", "lost", "scene_fail")) counts[v] = 0
    for (seed in seedList) {
        val scene = scenes[seed]
        if (scene == null) { println("[seed $seed] SKIP no follow scene in $scenesPath"); continue }
        val r = runFollowSeed(seed, scene, send, sink, latestDepth, latestPose, sReplies, gFrames, readerLost,
            outDir, maxMs, planContactM, groundElevDownM, gridCfg, leadS, standoffM, wVis, targetLeadS, walkSpeed,
            speedFloor, noseBias, stuckHoverMs, hystReleaseM, hystStallMps)
        results.add(r)
        val v = r.getString("verdict")
        counts[v] = (counts[v] ?: 0) + 1
    }
    send('C', """{"cmd":"disable"}""")

    println("---- FOL-1 FOLLOW RESULTS ----")
    println("%-8s %-9s %-14s %6s %10s %9s %16s %10s".format("seed", "verdict", "reason", "t_s", "in_view", "occl", "dist mean/min/max", "over12"))
    for (i in 0 until results.rows.length()) {
        val r = results.rows.getJSONObject(i)
        println("%-8d %-9s %-14s %6s %10s %9s %16s %10s".format(
            r.getInt("seed"), r.getString("verdict"), r.optString("reason", "-"),
            ff(r, "t_s"), ff(r, "in_view_frac"), ff(r, "occl_frac"),
            "%.1f/%.1f/%.1f".format(r.optDouble("dist_mean_m", 0.0), r.optDouble("dist_min_m", 0.0), r.optDouble("dist_max_m", 0.0)),
            ff(r, "dist_over12_frac")))
    }
    println("SUMMARY ok=${counts["ok"]} crash=${counts["crashed"]} stuck=${counts["stuck"]} lost=${counts["lost"]}" +
        (if ((counts["scene_fail"] ?: 0) > 0) " scene_fail=${counts["scene_fail"]}" else ""))
    exitProcess(0)
}

private fun ff(r: JSONObject, key: String): String =
    if (r.has(key) && !r.isNull(key)) "%.3f".format(r.getDouble(key)) else "-"

private fun runFollowSeed(
    seed: Int, scene: FollowSceneDef,
    send: (Char, String) -> Boolean, sink: SimSink,
    latestDepth: AtomicReference<Pair<com.ryan.dronerelay.pilot.map.DepthFrame, Long>?>,
    latestPose: AtomicReference<PoseTrue?>,
    sReplies: ConcurrentLinkedQueue<JSONObject>,
    gFrames: ConcurrentLinkedQueue<Pair<JSONObject, Long>>,
    readerLost: AtomicBoolean,
    outDir: File, maxMs: Long, planContactM: Float, groundElevDownM: Float,
    gridCfg: com.ryan.dronerelay.pilot.map.GridConfig, leadS: Float,
    standoffM: Float, wVis: Float, targetLeadS: Float, walkSpeed: Float,
    speedFloor: Float, noseBias: Float, stuckHoverMs: Long,
    hystReleaseM: Float, hystStallMps: Float,
): JSONObject {
    val row = JSONObject().put("seed", seed)
    fun done(verdict: String, reason: String, extra: JSONObject.() -> Unit = {}): JSONObject {
        row.put("verdict", verdict).put("reason", reason); extra(row); return row
    }
    println("[seed $seed] scene_load")
    System.out.flush()
    send('C', """{"cmd":"scene_load","seed":$seed}""")
    var reply: JSONObject? = null
    val tWait = System.currentTimeMillis()
    while (reply == null) {
        val it = sReplies.iterator()
        while (it.hasNext()) {
            val r = it.next()
            if (r.optString("kind") == "scene_load") { it.remove(); reply = r; break }
        }
        if (reply == null) {
            if (readerLost.get() || System.currentTimeMillis() - tWait > 30_000)
                return done("scene_fail", if (readerLost.get()) "link_lost" else "scene_timeout")
            Thread.sleep(20)
        }
    }
    val rep = reply
    if (rep.has("error") && !rep.isNull("error")) {
        println("[seed $seed] SCENE_FAIL ${rep.getString("error")}")
        return done("scene_fail", rep.getString("error"))
    }
    val boxes: List<Box> = rep.optJSONArray("obstacles")?.let { boxesFromJsonArray(it) } ?: emptyList()
    val startNED = rep.optJSONArray("start_ned")?.let {
        if (it.length() == 3) doubleArrayOf(it.getDouble(0), it.getDouble(1), it.getDouble(2)) else null
    }
    println("[seed $seed] scene loaded obstacles=${boxes.size} wp=${scene.path.size}")

    var lastPoseSeen: PoseTrue? = null
    var lastPoseChangeMs = System.currentTimeMillis()
    fun freshPose(): PoseTrue? {
        val p = latestPose.get()
        if (p !== lastPoseSeen) { lastPoseSeen = p; lastPoseChangeMs = System.currentTimeMillis() }
        return p
    }

    // ---- takeoff / climb / settle (identical choreography to Plan3dEval) ----
    sink.takeoff { _, m -> println("[seed $seed] takeoff $m") }
    val tFly = System.currentTimeMillis()
    while (true) {
        val p = freshPose()
        if (p != null && p.alt >= 2f) break
        if (readerLost.get()) return done("lost", "link_lost")
        if (simStall(System.currentTimeMillis(), lastPoseChangeMs)) return done("lost", "sim_stall")
        if (System.currentTimeMillis() - tFly > 60_000) return done("lost", "takeoff_timeout")
        Thread.sleep(50)
    }
    println("[seed $seed] airborne alt=%.1f".format(latestPose.get()!!.alt))
    val tClimb = System.currentTimeMillis()
    var lastSend = 0L
    while (true) {
        val p = freshPose() ?: break
        if (abs(p.alt - F_CRUISE_ALT_M) <= 0.15f) break
        val now = System.currentTimeMillis()
        if (now - lastSend >= F_SEND_INTERVAL_MS) {
            val downCmd = if (p.alt > F_CRUISE_ALT_M + 0.15f) 0.4f else -0.4f
            sink.sendVel(VelCmd(0f, 0f, downCmd, 0f)); lastSend = now
        }
        if (readerLost.get()) return done("lost", "link_lost")
        if (simStall(now, lastPoseChangeMs)) return done("lost", "sim_stall")
        if (now - tClimb > 60_000) return done("lost", "climb_timeout")
        Thread.sleep(40)
    }
    val tSettle = System.currentTimeMillis()
    var calmSince = -1L
    while (true) {
        val p = freshPose() ?: break
        val now = System.currentTimeMillis()
        if (VerdictMonitor.speed(p.velN, p.velE, p.velD) <= 0.15f) {
            if (calmSince < 0) calmSince = now else if (now - calmSince >= 1_500) break
        } else calmSince = -1L
        if (readerLost.get()) return done("lost", "link_lost")
        if (simStall(now, lastPoseChangeMs)) return done("lost", "sim_stall")
        if (now - tSettle > 60_000) return done("lost", "settle_timeout")
        Thread.sleep(50)
    }
    val p0 = latestPose.get() ?: return done("lost", "link_lost")
    val spawnClr = twinContactDistanceM(p0.north, p0.east, p0.down, boxes, F_CRASH_MARGIN_M)
    val spawnBad = spawnInvalidReason(p0.north, p0.east, p0.alt, startNED, spawnClr)
    if (spawnBad != null) {
        println("[seed $seed] SPAWN_INVALID: $spawnBad")
        return done("lost", "spawn_invalid")
    }

    // ---- grid + first-depth self-contact guard (Plan3dEval FIX H/I, same rules) ----
    val grid = RollingGrid(gridCfg)
    var firstDepth: com.ryan.dronerelay.pilot.map.DepthFrame? = null
    run {
        val tGuard = System.currentTimeMillis()
        var dep = latestDepth.get()
        while (dep == null && !readerLost.get() && System.currentTimeMillis() - tGuard < 5_000) {
            Thread.sleep(50); dep = latestDepth.get()
        }
        if (dep == null) {
            println("[seed $seed] selfcontact: skipped (no depth frame within 5 s)")
        } else {
            firstDepth = dep.first
            val gNow = System.currentTimeMillis()
            val gYaw = Math.toRadians(p0.yawDeg.toDouble())
            grid.update(GridPose(gNow, p0.north + F_CAM_OFF_M * cos(gYaw).toFloat(),
                p0.east + F_CAM_OFF_M * sin(gYaw).toFloat(), p0.down, p0.yawDeg, dep.first.camPitchDeg), dep.first)
            clearGroundPlane(grid, groundElevDownM, gNow)
            grid.updateCell(VoxelKeys.keyOf(grid.cfg, p0.north, p0.east, p0.down), grid.cfg.lFree, gNow)
            val occ = grid.occupancySnapshot(gNow).map {
                val c = VoxelKeys.centerOf(grid.cfg, it.first)
                doubleArrayOf(c[0].toDouble(), c[1].toDouble(), c[2].toDouble())
            }
            val failM = selfContactRadiusM(p0.north, p0.east, p0.down, occ)
            if (failM != null) {
                println("[seed $seed] selfcontact m=%.1f".format(failM))
                return done("lost", "spawn_invalid")
            }
        }
    }
    val camPitchDeg = firstDepth?.camPitchDeg ?: -15f

    // ---- FOL-1: spawn + walk the person (bridge contract, alt = CENTER above ground) ----
    gFrames.clear()
    val p0wp = scene.path.first()
    send('C', JSONObject()
        .put("cmd", "target_spawn").put("n", p0wp[0]).put("e", p0wp[1])
        .put("alt", PERSON_CENTER_ALT_M.toDouble()).put("w", scene.personW.toDouble())
        .put("h", scene.personH.toDouble()).put("yaw_deg", 0.0).toString())
    var ack = waitSReply(sReplies, "target_spawn", 10_000, readerLost)
    if (ack == null) println("[seed $seed] WARN no target_spawn ack within 10 s (continuing)")
    val pathArr = JSONArray()
    for (wp in scene.path) pathArr.put(JSONArray().put(wp[0]).put(wp[1]))
    send('C', JSONObject()
        .put("cmd", "target_walk").put("speed", walkSpeed.toDouble())
        .put("path", pathArr).put("loop", false).toString())
    ack = waitSReply(sReplies, "target_walk", 10_000, readerLost)
    if (ack == null) println("[seed $seed] WARN no target_walk ack within 10 s (continuing)")

    // ---- closed loop ----
    val flightStart = System.currentTimeMillis()
    val writer = FpvlogWriter(File(outDir, "seed$seed.fpvlog.jsonl").path, "follow seed $seed", flightStart / 1000.0)
    val predictor = LatencyPredictor(leadS)
    require(planContactM > 0f) { "plan envelope disabled: crashContactM must be > 0 (got $planContactM)" }
    val planCfg = plan3dPlanConfig(planContactM).copy(
        wVisibility = wVis,
        camPitchDeg = camPitchDeg,
        followStandoffM = standoffBand(standoffM),
        commitSpeedFloorMps = speedFloor,
        speedCap = max(1.5f, speedFloor + 0.3f),
        wNoseBias = noseBias,   // FOL-1b: nose-on-target yaw bias (0 disables the term)
    )
    println("[seed $seed] follow cfg commitSpeedFloor=" + speedFloor + " m/s speedCap=" + planCfg.speedCap +
        " m/s standoff=" + standoffBand(standoffM) + " w_vis=" + wVis + " nose_bias=" + noseBias +
        " stuck_hover_s=" + (stuckHoverMs / 1000f) + " hyst=" + hystReleaseM + "m/" + hystStallMps + "mps")
    val planner = plan3dPilotPlanner(grid, planCfg) { System.currentTimeMillis() }
    val safety = SafetyLayer(SafetyConfig())
    val endN = scene.path.last()[0].toFloat(); val endE = scene.path.last()[1].toFloat()
    val monitor = FollowMonitor(timeoutMs = maxMs, progressWindowMs = 40_000L)
        .apply { start(flightStart, p0.north, p0.east, endN, endE) }

    var lastPoseRef: PoseTrue? = null
    var lastDepthRef: Pair<com.ryan.dronerelay.pilot.map.DepthFrame, Long>? = null
    var lastSendMs = 0L
    var lastPlanMs = -1_000L
    var lastDepthRecvMs = flightStart
    var lastCmd = VelCmd.ZERO
    var altFloorActive = false
    var altCeilActive = false
    var pred: RobotState? = null
    var lastBehavior: Behavior? = null
    var lastTag: String? = null
    val planSamples = ArrayList<Long>()
    var gtMin = Double.POSITIVE_INFINITY
    var gtViol = 0
    val gtMargin = F_CRASH_MARGIN_M.toDouble()

    // follow state
    var gState: FollowG? = null
    val gHist = ArrayDeque<Triple<Long, Float, Float>>()   // (tMs, n, e) inside the 1 s velocity window
    var firstGMs = -1L
    // FOL-1b follow state: carrot hysteresis anchor (re-anchored in the plan tick), hover-and-look
    // stall tracking — lastCommitMs marks the last REAL motion commit (CRUISE/ARRIVE) and starts
    // counting from flightStart; hoverActive is the rule-7 override latch, hoverTicks its counter.
    var frozenCarrot: RoutePoint? = null
    var lastCommitMs = flightStart
    var hoverActive = false
    var hoverTicks = 0

    // metrics
    var metricTicks = 0
    var inviewTicks = 0
    var occlTicks = 0
    var distSum = 0.0; var distMin = Double.MAX_VALUE; var distMax = -Double.MAX_VALUE; var over12 = 0
    var lastInView = false
    var lastDist = Double.NaN
    var planTicks = 0

    var verdict = "lost"; var reason = "link_lost"; var crashed = false
    val cruiseDown = -F_CRUISE_ALT_M

    while (true) {
        val now = System.currentTimeMillis()
        if (simStall(now, lastPoseChangeMs)) { verdict = "lost"; reason = "sim_stall"; break }
        val p = freshPose()
        if (p != null && p !== lastPoseRef) {
            lastPoseRef = p
            val robot = RobotState(p.tMs, p.north, p.east, p.down, p.velN, p.velE, p.velD, p.yawDeg)
            if (robot.valid) pred = predictor.predict(robot)
        }
        // ---- drain G frames ----
        while (true) {
            val g = gFrames.poll() ?: break
            val st = parseFollowG(g.first, g.second)
            gState = st
            if (firstGMs < 0) { firstGMs = now; println("[seed $seed] G target live at t=%.1fs".format((now - flightStart) / 1000.0)) }
            gHist.addLast(Triple(g.second, st.n, st.e))
            while (gHist.size > 2 && gHist.first().first < g.second - 1_500) gHist.removeFirst()
        }
        if (firstGMs < 0 && now - flightStart > 20_000) { verdict = "lost"; reason = "no_g_frames"; break }
        val g = gState
        // ---- depth ingest ----
        val depth = latestDepth.get()
        if (depth != null && depth !== lastDepthRef && p != null && pred != null) {
            lastDepthRef = depth
            lastDepthRecvMs = now
            val yawRad = Math.toRadians(p.yawDeg.toDouble())
            grid.update(GridPose(now, p.north + F_CAM_OFF_M * cos(yawRad).toFloat(), p.east + F_CAM_OFF_M * sin(yawRad).toFloat(),
                p.down, p.yawDeg, depth.first.camPitchDeg), depth.first)
            grid.updateCell(VoxelKeys.keyOf(grid.cfg, p.north, p.east, p.down), grid.cfg.lFree, now)
            clearGroundPlane(grid, groundElevDownM, now)
            if (g != null) clearPersonColumn(grid, g.n, g.e, now)
            if (now - lastPlanMs >= 150 && g != null && pred != null) {     // >=5 Hz plan cadence
                lastPlanMs = now
                val (vN, vE) = followTargetVel(gHist.toList(), g.speed, g.yawDeg)
                val target = FollowTarget(g.n, g.e, -g.alt, vN, vE)
                val rawCarrot = followCarrot(target, RoutePoint(p.north, p.east, p.down),
                    standoffM, cruiseDown, leadS = targetLeadS, speedScale = planCfg.followSpeedScale)
                // FOL-1b CARROT HYSTERESIS (seed-5014 class): the issued goal re-anchors only when the
                // MEASURED target speed (hypot of the finite-difference velocity, not the scene walk
                // speed) is >= stall AND the raw carrot drifted >= release; until then the frozen anchor
                // is issued, so a slowing near target cannot flip the carrot side every tick.
                val (carrot, newFrozen) =
                    followCarrotHysteresis(frozenCarrot, rawCarrot, hypot(vN, vE), hystReleaseM, hystStallMps)
                frozenCarrot = newFrozen
                val t0 = System.nanoTime()
                val outp = planner.planDetailed(pred, carrot.north, carrot.east, carrot.down, now)
                planSamples.add((System.nanoTime() - t0) / 1_000_000)
                lastBehavior = outp.behavior; lastTag = outp.tag
                // FOL-1b HOVER-AND-LOOK (north-star rule 7): CRUISE/ARRIVE is a real motion commit and
                // re-arms the stall timer; no commit for --stuck-hover-s seconds overrides the planner
                // command with a position hold that yaws the camera nose proportionally onto the
                // ground-truth target and passes the planner's own down-command through (altitude
                // stays with planner + floor). The override is still vetted by safety + alt floor.
                if (outp.behavior == Behavior.CRUISE || outp.behavior == Behavior.ARRIVE) {
                    lastCommitMs = now; hoverActive = false
                } else if (stuckHoverMs > 0 && wVis > 0f && followStallMs(now, lastCommitMs) >= stuckHoverMs) {
                    hoverActive = true
                }
                if (hoverActive) hoverTicks++
                val cmdIn = if (hoverActive)
                    hoverLookCmd(p.north, p.east, p.yawDeg, g.n, g.e, outp.cmd.down)
                else outp.cmd
                // person-aware true-box set for GT + committed checks
                val personBox = personBoxOf(g, scene.personW, scene.personH)
                val boxesNow = boxes + personBox
                if (outp.chosen != null) {
                    val cm = fPolyMin(outp.chosen, boxesNow)
                    val bm = fPolyMin(outp.backup, boxesNow)
                    val tickMin = min(cm, bm)
                    if (tickMin < gtMin) gtMin = tickMin
                    if (tickMin <= gtMargin) {
                        gtViol++
                        if (gtViol == 1) println("[seed $seed] GT_VIOLATION t=%.1fs chosen_min=%s bk_min=%s".format(
                            (now - flightStart) / 1000.0, fmtF(cm), fmtF(bm)))
                    }
                }
                planTicks++
                if (planTicks % 10 == 1) {
                    val spd = hypot(hypot(p.velN.toDouble(), p.velE.toDouble()), p.velD.toDouble())
                    // single-arg format calls (FOL-1 smoke class: one giant 20-arg format threw
                    // IllegalFormatConversionException at runtime; per-value formatting is robust)
                    val iv = if (lastInView) "1" else "0"
                    val doneS = if (g.done) "1" else "0"
                    println("[seed $seed] diag t=" + "%.1f".format((now - flightStart) / 1000.0) +
                        " dist=" + "%.2f".format(lastDist) + " inview=" + iv +
                        " pose=(" + "%.1f".format(p.north) + "," + "%.1f".format(p.east) + "," + "%.1f".format(p.alt) + ")" +
                        " tgt=(" + "%.1f".format(g.n) + "," + "%.1f".format(g.e) + "," + "%.1f".format(g.alt) + ")" +
                        " carrot=(" + "%.1f".format(carrot.north) + "," + "%.1f".format(carrot.east) + ")" +
                        " speed=" + "%.2f".format(spd) + " b=" + outp.behavior +
                        " hover=" + (if (hoverActive) "1" else "0") +
                        " rej=" + planner.rejCollide + "/" + planner.rejFree + "/" + planner.rejBackup +
                        "/" + planner.rejSpeed + "/" + planner.rejContact + "/" + planner.rejFog +
                        " done=" + doneS)
                    System.out.flush()
                }
                val res = safety.filter(cmdIn, SafetyInput(now, now, p.tMs, p.alt, p.north, p.east, p.yawDeg, 100, null, true))
                if (res.action != SafetyAction.NONE) println("[seed $seed] safety ${res.action}: ${res.reasons}")
                val floored = applyAltFloor(res.cmd, p.alt, altFloorActive,
                    climbDown = F_FOLLOW_FLOOR_CLIMB_DOWN, engageAglM = F_FOLLOW_FLOOR_ENGAGE_AGL_M)
                altFloorActive = floored.second
                val ceiled = applyAltCeiling(floored.first, p.alt, altCeilActive)
                altCeilActive = ceiled.second
                lastCmd = ceiled.first
                val yawRad2 = Math.toRadians(p.yawDeg.toDouble())
                val q = doubleArrayOf(cos(yawRad2 / 2), 0.0, 0.0, sin(yawRad2 / 2))
                try {
                    writer.frame(
                        (now - flightStart) / 1000.0,
                        doubleArrayOf(p.north.toDouble(), p.east.toDouble(), p.down.toDouble()), q,
                        doubleArrayOf(carrot.north.toDouble(), carrot.east.toDouble(), carrot.down.toDouble()),
                        lastTag + " b=" + lastBehavior +
                            " inview=" + (if (lastInView) 1 else 0) +
                            (if (lastDist.isFinite()) " dist=%.2f".format(lastDist) else ""),
                        outp.chosen?.let { fitF(it) }, outp.backup?.let { fitF(it) },
                        outp.candidates.take(8).map { fitF(it) },
                    )
                } catch (e: IllegalArgumentException) {
                    try {
                        writer.frame((now - flightStart) / 1000.0,
                            doubleArrayOf(p.north.toDouble(), p.east.toDouble(), p.down.toDouble()), q, null,
                            "log_degraded: ${e.message}")
                    } catch (_: Exception) { }
                }
            }
        }
        if (p == null) { Thread.sleep(40); continue }

        // ---- IN-VIEW metric EVERY loop tick (~10 Hz), person-aware distance stats ----
        if (g != null) {
            val dep = depth?.first ?: latestDepth.get()?.first
            if (dep != null) {
                val pts = listOf(Triple(g.n, g.e, 0f), Triple(g.n, g.e, -g.alt), Triple(g.n, g.e, -scene.personH))
                var anyProj = false; var anyVis = false
                for (pt in pts) {
                    val px = projectCamPoint(pt.first, pt.second, pt.third,
                        p.north, p.east, p.down, p.yawDeg, dep.camPitchDeg, F_CAM_OFF_M,
                        dep.fx, dep.fy, dep.cx, dep.cy, dep.width, dep.height)
                    if (px != null) {
                        anyProj = true
                        if (!rayOccludedByBoxes(p.north, p.east, p.down, pt.first, pt.second, pt.third, boxes)) {
                            anyVis = true; break
                        }
                    }
                }
                metricTicks++
                if (anyVis) inviewTicks++ else if (anyProj) occlTicks++
                lastInView = anyVis
            }
            val dn = (g.n - p.north).toDouble(); val de = (g.e - p.east).toDouble(); val dd = (-g.alt - p.down).toDouble()
            lastDist = sqrt(dn * dn + de * de + dd * dd)
            distSum += lastDist
            if (lastDist < distMin) distMin = lastDist
            if (lastDist > distMax) distMax = lastDist
            if (lastDist > 12.0) over12++
        }

        // ---- verdict machine: person box joins the contact geometry ----
        val personBox = g?.let { personBoxOf(it, scene.personW, scene.personH) }
        val clrBoxes = if (personBox != null) boxes + personBox else boxes
        val clr = twinContactDistanceM(p.north, p.east, p.down, clrBoxes, F_CRASH_MARGIN_M)
        val hit: FollowVerdictHit? = monitor.tick(now, p.alt, p.north, p.east, clr, g?.done ?: false)
        if (hit != null) {
            verdict = when (hit.verdict) {
                FollowVerdict.OK -> "ok"; FollowVerdict.CRASHED -> "crashed"
                FollowVerdict.STUCK -> "stuck"; FollowVerdict.LOST -> "lost"
            }
            reason = hit.reason; crashed = hit.verdict == FollowVerdict.CRASHED
            break
        }
        if (readerLost.get()) break
        val resendCmd = staleFeedCmd(now, lastDepthRecvMs, lastCmd)
        if (now - lastSendMs >= F_SEND_INTERVAL_MS) { sink.sendVel(resendCmd); lastSendMs = now }
        Thread.sleep(40)
    }
    writer.close()
    send('C', """{"cmd":"target_stop"}""")
    if (crashed) repeat(3) { sink.sendVel(VelCmd.ZERO); Thread.sleep(20) }
    sink.land { _, _ -> }
    if (reason != "sim_stall") {
        val tLand = System.currentTimeMillis()
        while (true) {
            val p = latestPose.get()
            if ((p != null && p.alt <= 0.3f) || readerLost.get() || System.currentTimeMillis() - tLand > 20_000) break
            Thread.sleep(100)
        }
    }
    val fin = latestPose.get()
    val tS = (System.currentTimeMillis() - flightStart) / 1000.0
    val inViewFrac = if (metricTicks > 0) inviewTicks.toDouble() / metricTicks else Double.NaN
    val occlFrac = if (metricTicks > 0) occlTicks.toDouble() / metricTicks else Double.NaN
    val distMean = if (metricTicks > 0 && gState != null) distSum / metricTicks else Double.NaN
    // FOL-1b: fraction of PLAN-loop ticks spent under the hover-and-look override (rule 7).
    val hoverFrac = if (planTicks > 0) hoverTicks.toDouble() / planTicks else Double.NaN
    println(("[seed $seed] verdict=$verdict reason=$reason t=%.1fs in_view_frac=%s occl_frac=%s dist=%.2f/%.2f/%.2f over12=%.3f gt_min=%s gt_viol=%d".format(
        tS, fv(inViewFrac), fv(occlFrac), distMean,
        if (distMin == Double.MAX_VALUE) Double.NaN else distMin,
        if (distMax == -Double.MAX_VALUE) Double.NaN else distMax,
        if (metricTicks > 0) over12.toDouble() / metricTicks else Double.NaN,
        fmtF(gtMin), gtViol)) + " hover_frac=" + fv(hoverFrac))
    System.out.flush()

    val mean = if (planSamples.isEmpty()) 0.0 else planSamples.sum().toDouble() / planSamples.size
    val mx = if (planSamples.isEmpty()) 0.0 else planSamples.max().toDouble()
    row.put("verdict", verdict).put("reason", reason)
        .put("t_s", roundF(tS))
        .put("in_view_frac", roundF(inViewFrac))
        .put("occl_frac", roundF(occlFrac))
        .put("dist_mean_m", roundF(distMean))
        .put("dist_min_m", roundF(if (distMin == Double.MAX_VALUE) Double.NaN else distMin))
        .put("dist_max_m", roundF(if (distMax == -Double.MAX_VALUE) Double.NaN else distMax))
        .put("dist_over12_frac", roundF(if (metricTicks > 0) over12.toDouble() / metricTicks else Double.NaN))
        .put("hover_frac", roundF(hoverFrac))
        .put("plan_ms_mean", roundF(mean)).put("plan_ms_max", roundF(mx))
        .put("gt_min_clearance_m", round3F(if (gtMin.isInfinite()) Double.NaN else gtMin))
        .put("gt_viol_ticks", gtViol)
        .put("reached_end", verdict == "ok")
        .put("final_n", numF(fin?.north?.toDouble() ?: Double.NaN))
        .put("final_e", numF(fin?.east?.toDouble() ?: Double.NaN))
        .put("final_alt", numF(fin?.alt?.toDouble() ?: Double.NaN))
    return row
}

private fun waitSReply(q: ConcurrentLinkedQueue<JSONObject>, kind: String, timeoutMs: Long, readerLost: AtomicBoolean): JSONObject? {
    val t0 = System.currentTimeMillis()
    while (true) {
        val it = q.iterator()
        while (it.hasNext()) {
            val r = it.next()
            if (r.optString("kind") == kind) { it.remove(); return r }
        }
        if (readerLost.get() || System.currentTimeMillis() - t0 > timeoutMs) return null
        Thread.sleep(20)
    }
}

private fun fPolyMin(pts: List<RoutePoint>?, boxes: List<Box>): Double {
    if (pts.isNullOrEmpty()) return Double.POSITIVE_INFINITY
    var best = Double.POSITIVE_INFINITY
    for (q in pts) for (b in boxes) {
        val d = pointBoxDistance(q.north, q.east, q.down, b, 0f).toDouble()
        if (d < best) best = d
    }
    return best
}

private fun fitF(pts: List<RoutePoint>): List<DoubleArray> {
    var step = 1
    while ((pts.size + step - 1) / step > 32) step++
    val out = ArrayList<DoubleArray>(33)
    var i = 0
    while (i < pts.size) { out.add(doubleArrayOf(pts[i].north.toDouble(), pts[i].east.toDouble(), pts[i].down.toDouble())); i += step }
    return out
}

private fun roundF(x: Double): Any = if (x.isFinite()) Math.round(x * 100) / 100.0 else JSONObject.NULL
private fun round3F(x: Double): Any = if (x.isFinite()) Math.round(x * 1000) / 1000.0 else JSONObject.NULL
private fun numF(x: Double): Any = if (x.isFinite()) Math.round(x * 100) / 100.0 else JSONObject.NULL
private fun fmtF(x: Double): String = if (x.isFinite()) "%.3f".format(x) else "inf"
private fun fv(x: Double): String = if (x.isFinite()) "%.3f".format(x) else "-"
