package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.log.FpvlogWriter
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.plan.Behavior
import com.ryan.dronerelay.pilot.plan.CrashEnvelope
import com.ryan.dronerelay.pilot.plan.PilotPlanner
import com.ryan.dronerelay.pilot.plan.RyanAstar
import com.ryan.dronerelay.pilot.plan.RyanSafeCheck
import com.ryan.dronerelay.pilot.plan.RoutePoint
import com.ryan.dronerelay.pilot.plan3d.Box
import com.ryan.dronerelay.pilot.plan3d.EvalVerdict
import com.ryan.dronerelay.pilot.plan3d.PoseTrue
import com.ryan.dronerelay.pilot.plan3d.VerdictConfig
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
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.GridConfig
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
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.system.exitProcess

/**
 * PLAN-3D CLOSED-LOOP EVAL (PLAN3D_EVAL_DECISIONS.md): perfect-eyes closed loop
 * depth -> MAP-1 RollingGrid -> Ryan A-Star/Safe pilot -> sim, one seed at a time over one
 * socket. Verdicts per seed: arrived / crashed / stuck / lost (see VerdictMonitor).
 * FIX 7a: the CRASH verdict is the twin's physical contact sphere — Euclidean point->true-AABB
 * surface distance <= 0.65 (CRASH_MARGIN_M), measured by the shared twinContactDistanceM that
 * the GT monitor uses too; the per-face inflated AABB is NOT the verdict rule.
 *
 * Usage: Plan3dEval [--seeds 5000-5031,6000-6002] [--sim-host h[:p]] [--scenes <json>]
 *                   [--out-dir plan3d_eval] [--max-s 180] [--plan-contact-m 0.65]
 *                   [--ground-elevation-m 0] [--rays 192] [--lead 0.3] [--dry]
 *                   [--ig-weight W] [--capture <dir>]
 * Exit 0 even on seed failures (it is an eval); non-zero only for connect/infra failures.
 * WEAVE-2R: --ig-weight W turns on the soft weaveInformation term (results row gains
 * ig_weight / weave_active_s / weave_active_pct / ig_ticks); --capture writes the WEAVE-1/CAM-O
 * bundle per seed under <dir>/plan3d_seed<S>/ (Plan3dCapture). Both are OPT-IN: with neither
 * flag the runner's wire traffic, stdout and results.json row shape are byte-identical to base.
 */

/** One eval scene (from plan3d_scenes.json). obstacles here are the fallback; the scene_load
 *  bridge reply carries the authoritative spawned boxes. */
data class SceneDef(val seed: Int, val dGoalM: Float, val obstacles: List<Box>)

/** `--seeds 5000-5031,6000` parser (pure, unit-tested). Empty/blank -> default 32-route set. */
fun parseSeedSpec(spec: String): List<Int> {
    val out = LinkedHashSet<Int>()
    for (tok in spec.split(',').map { it.trim() }.filter { it.isNotEmpty() }) {
        val dash = tok.indexOf('-')
        if (dash > 0) {
            val a = tok.substring(0, dash).toIntOrNull()
            val b = tok.substring(dash + 1).toIntOrNull()
            require(a != null && b != null && a <= b) { "bad seed range '$tok'" }
            for (s in a..b) out.add(s)
        } else out.add(tok.toIntOrNull() ?: throw IllegalArgumentException("bad seed '$tok'"))
    }
    return out.toList()
}

/**
 * `--rays N` -> GridConfig (t_bd5a3add): raysX = N, raysY = N*9/16 — the 16:9 aspect of the
 * bridge capture, integer-exact at every size the bridge ships: 448->252 (PLAN-3Db NEW DEFAULT
 * INTENT: the phone's native 448x252 native depth, ray-per-pixel with sx=sy=1 and the -15 deg
 * gimbal pitch carried in DepthFrame.camPitchDeg), 192->108 (the FIX G D frame's native w x h,
 * still the flag DEFAULT and fully working: 64 rays across a 192-wide frame subsamples the
 * angles 3x and lets thin 12 cm poles fall BETWEEN rays, a verified crash root cause),
 * 96->54, 64->36. parseDepthJson already scales intrinsics to the D frame's own w/h generically,
 * so at rays = the D frame's width the DepthFrame and the grid share pixel space exactly
 * (see DepthParse192x108Test, DepthParse448x252Test).
 */
fun plan3dGridConfig(rays: Int): GridConfig {
    require(rays > 0) { "--rays must be > 0 (got $rays)" }
    return GridConfig(raysX = rays, raysY = rays * 9 / 16)
}

fun loadScenes(path: String): Map<Int, SceneDef> {
    val root = JSONObject(File(path).readText())
    val map = LinkedHashMap<Int, SceneDef>()
    val seeds = root.getJSONArray("seeds")
    for (i in 0 until seeds.length()) {
        val s = seeds.getJSONObject(i)
        map[s.getInt("seed")] = SceneDef(
            s.getInt("seed"), s.getDouble("d_goal_m").toFloat(), boxesFromJsonArray(s.getJSONArray("obstacles")),
        )
    }
    return map
}

private const val CAM_OFF_M = 0.30f          // depth viewpoint ahead of pose (SIM-1 calibration)
private const val CRASH_MARGIN_M = 0.65f     // twin DRONE_CONTACT_M — as a EUCLIDEAN contact SPHERE around the true
                                             // box surface (twinContactDistanceM, FIX 7a), never a per-face AABB inflation
private const val CRUISE_ALT_M = 4.7f        // locked cruise altitude AGL
private const val SEND_INTERVAL_MS = 95L     // >= 10 Hz V cadence (Main.kt discipline)

// ---- FIX 9 (t_bd5a3add smoke23, PLAN-3D round 8): RUNNER ALTITUDE FLOOR ----
// smoke23 s5000/5001 sagged 5.25 -> 3.64 m AGL during the spawn stall: the planner's descend
// primitives plus brake-to-hover hold no altitude on the twin (the runner's altitude regulator
// ran only in the pre-loop settle), and the alt even FELL despite up-commands (twin response lag).
// The runner therefore OWNS the floor during the mission: below ALT_FLOOR_AGL_M every descending
// command (down > 0 = descending) is clamped and a gentle climb replaces it until the command
// band 4.55..4.85 m is re-entered, then the planner regains full vertical freedom between 4.0 and
// 8.0 m (wall overfly up to 7.2 m AGL stays legal — the floor never touches climbs or levels).
internal const val ALT_FLOOR_AGL_M = 4.0f
internal const val ALT_FLOOR_BAND_LO_M = 4.55f
internal const val ALT_FLOOR_BAND_HI_M = 4.85f
private const val ALT_FLOOR_CLIMB_DOWN = -0.25f   // gentle climb (VelCmd.down: negative = UP)

/**
 * FIX 9: one step of the runner altitude floor. Returns the (possibly rewritten) command and the
 * new active flag. Engaged when measured AGL drops below ALT_FLOOR_AGL_M; while engaged any
 * descending or level down-command becomes a gentle climb (planner climbs stronger than -0.25 are
 * kept); released once the pose is back inside [ALT_FLOOR_BAND_LO_M, ALT_FLOOR_BAND_HI_M].
 * Pure function — pinned by Plan3dAltFloorTest.
 */
internal fun applyAltFloor(cmd: VelCmd, altAgl: Float, floorActive: Boolean): Pair<VelCmd, Boolean> {
    var active = floorActive
    if (!active && altAgl < ALT_FLOOR_AGL_M) active = true
    // release at the band's LOWER edge: an overshoot above 4.85 must never keep forcing a climb
    if (active && altAgl >= ALT_FLOOR_BAND_LO_M) active = false
    if (!active) return cmd to false
    // clamp ALL descent to a gentle climb; preserve a stronger planner climb if one exists
    val down = if (cmd.down > ALT_FLOOR_CLIMB_DOWN) ALT_FLOOR_CLIMB_DOWN else cmd.down
    return VelCmd(cmd.fwd, cmd.right, down, cmd.yawRate) to true
}

// ---- FIX 16a (t_bd5a3add eval_full5, PLAN3D_C_FORENSICS.md): STALE-DEPTH-FEED HOVER GUARD ----
// BOTH remaining crashes (5000, 5031) show a ~20.2 s gap between the last planner cycle and
// the verdict: the D (depth) feed goes stale, the 10 Hz re-send loop kept streaming the last
// velocity command through the outage, and the drone glided OUTSIDE planner activity into
// geometry at 0.65-0.69 m. The twin has no terrain-aware failsafe, so the runner owns the
// feed-freshness rule: once D has been absent longer than [staleMs], the re-send stream
// hovers (VelCmd.ZERO) instead of replaying a command the planner can no longer justify.
// When D resumes, lastDepthRecvMs refreshes on the next ingest and the normal plan path
// updates lastCmd again — no other state is needed. Pure function — pinned by
// Plan3dStaleFeedTest (mirrors applyAltFloor's pure-fn discipline).
internal fun staleFeedCmd(nowMs: Long, lastDepthRecvMs: Long, lastCmd: VelCmd, staleMs: Long = 1_000): VelCmd =
    if (nowMs - lastDepthRecvMs > staleMs) VelCmd.ZERO else lastCmd

// ---- FIX 16b (t_bd5a3add eval_full5): RUNNER ALTITUDE CEILING (FIX 9 mirror) ----
// The thin seeds 6000/6001/6002 slowly CLIMB from 5.2 m past 9 m AGL while cruising forward
// and die at the AGL fence band [0.5, 9] (VerdictConfig.altMaxM = 9, reason fence_alt). FIX 9
// already owns the floor; this is its exact mirror on the ceiling: above ALT_CEIL_AGL_M every
// ASCENDING command (down < 0 = climbing) is rewritten to a gentle descent (+0.25 m/s down;
// stronger planner descents are kept) until the pose is back at or below ALT_CEIL_BAND_LO_M.
// The band [7.55, 8.0] never touches level flight or descents, so wall overfly geometry below
// the fence stays legal. Pure function + active flag — pinned by Plan3dAltCeilingTest.
internal const val ALT_CEIL_AGL_M = 8.0f
internal const val ALT_CEIL_BAND_LO_M = 7.55f
private const val ALT_CEIL_DESCENT_DOWN = 0.25f     // gentle descent (VelCmd.down: positive = DOWN)

/**
 * FIX 16: one step of the runner altitude ceiling. Returns the (possibly rewritten) command
 * and the new active flag. Engaged when measured AGL rises ABOVE ALT_CEIL_AGL_M; while engaged
 * any climbing or level up-command becomes a gentle descent (planner descents stronger than
 * +0.25 are kept); released once the pose is back at or below ALT_CEIL_BAND_LO_M.
 * Pure function — pinned by Plan3dAltCeilingTest.
 */
internal fun applyAltCeiling(cmd: VelCmd, altAgl: Float, ceilActive: Boolean): Pair<VelCmd, Boolean> {
    var active = ceilActive
    if (!active && altAgl > ALT_CEIL_AGL_M) active = true
    // release at the band's UPPER edge: an undershoot below 7.55 must never keep forcing a descent
    if (active && altAgl <= ALT_CEIL_BAND_LO_M) active = false
    if (!active) return cmd to false
    // clamp ALL climb to a gentle descent; preserve a stronger planner descent if one exists
    val down = if (cmd.down < ALT_CEIL_DESCENT_DOWN) ALT_CEIL_DESCENT_DOWN else cmd.down
    return VelCmd(cmd.fwd, cmd.right, down, cmd.yawRate) to true
}

private class ResultsFile(val path: File) {
    val rows = JSONArray()
    fun add(row: JSONObject) { rows.put(row); path.writeText(rows.toString(1) + "\n") }
}

fun main(args: Array<String>) {
    val parsed = try { SimpleArgs.parse(args) } catch (e: IllegalArgumentException) {
        System.err.println("[plan3d] ${e.message}"); exitProcess(64)
    }
    val sim = try { SimpleArgs.resolveSimEndpoint(parsed) } catch (e: IllegalArgumentException) {
        System.err.println("[plan3d] ${e.message}"); exitProcess(64)
    }
    val scenesPath = SimpleArgs.str(parsed, "scenes", "/home/ryan/projects/mini-ai-pilot/pilot/nav1r/plan3d_scenes.json")
    val outDir = File(SimpleArgs.str(parsed, "out-dir", "plan3d_eval")).apply { mkdirs() }
    val maxMs = (SimpleArgs.float(parsed, "max-s", 180f) * 1000L).toLong()
    // FIX H (t_bd5a3add smoke8, 2026-11-17): plan envelope REVERTED 0.95 -> 0.35 (pilot default,
    // the scale the median-64x36 smokes flew fine with). The FIX D2 experiment (plan margin ABOVE
    // the verdict margin) was disproved on the true 192x108 depth: the memory grid legitimately
    // marks ground-surface OCCUPIED cells whose centres lie within 0.95 m of the drone's OWN
    // z-band at hover (ground return down≈-4.7 vs pose down -4.70), so the braking-envelope check
    // self-collided with the GROUND at worldPoints[0] and every airborne tick rejected ALL 135
    // primitives (measured diag rej=78/39/6/0/6: slot1 collision 78, slot2 notBackupSafe 39) while
    // the probe line ahead was all-FREE — motionless hover at the spawn pose, stuck after 60 s,
    // yet gt_min 1.03 m with 0 violations: the grid was CORRECT and the 0.95 margin was the lie.
    // The envelope GUARANTEE is therefore asserted OFFLINE by the GT monitor below: any TRUE
    // box-clearance <= CRASH_MARGIN_M (0.65, verdict margin unchanged) on a committed polyline
    // prints GT_VIOLATION and counts into gt_viol_ticks per seed — the pass bar stays verdict
    // arrive WITH 0 violations. An OCC cell inside this plan margin at spawn is caught early by
    // the self-contact guard in runSeed (verdict spawn_invalid, never stuck).
    // FIX 5 (t_bd5a3add forensics seed5000, PLAN3D_FORENSICS_5000.md): default RAISED 0.35 -> 0.65
    // = the eval crash envelope (CRASH_MARGIN_M below). The FIX 3 commit gate rejects any committed
    // pass coming within crashContactM of UNKNOWN cells ADJACENT to OCCUPIED ones. At the smoke
    // margin 0.9 that rejection zone blanketed the mapped boxes whole and the only committable
    // escapes pointed into UNTOUCHED fog — where the invisible thin poles live (seed5000: gate
    // vetoed every northward move, the stall escape fled east through fog and box_contacted an
    // unmapped 12 cm pole). At 0.65 the corner-grazing passes stay rejected while northward travel
    // through fog adjacent to the mapped block remains committable, so the planner commits TOWARD
    // the goal (FIX 4 corridor keeps the escape on the route) instead of being herded into fog.
    // FIX H's revert reason no longer applies at 0.65: FIX I grounds the plane (mapped ground
    // returns are pushed FREE every ingest), so the own-z-band ground self-collision that made
    // 0.95 hover-lock cannot recur. The FIX 3 gate logic itself is UNCHANGED — this is the margin
    // default only.
    val planContactM = SimpleArgs.float(parsed, "plan-contact-m", 0.65f)
    // FIX I (t_bd5a3add): ground-plane down-coordinate (runner NED frame, down POSITIVE). The
    // scene convention (plan3d_scenes.json) is start alt = metres ABOVE the floor, so the floor
    // sits at down 0 by default; --ground-elevation-m overrides for pits/ roofs. OCCUPIED cells
    // in the surface band (one cell of this value, see clearGroundPlane) are pushed back to FREE
    // on every ingest: mapped ground returns must never veto the flight envelope (smoke8/9 ground
    // self-collision), while deeper cells stay OCCUPIED so descent stays honestly blocked.
    val groundElevDownM = SimpleArgs.float(parsed, "ground-elevation-m", 0f)
    // --rays (t_bd5a3add): grid ray budget. DEFAULT 192 = the D frame's native width (192x108
    // since FIX G) so every ray samples a distinct pixel — the old GridConfig() default of
    // 64x36 mapped 64 rays onto the 192-wide frame (CameraRays.pixelOf), a 3x angular
    // subsample that let thin 12 cm poles fall between rays (verified crash root cause).
    // --lead: LatencyPredictor lead in seconds (planner plans from the state this far ahead).
    val gridCfg = try { plan3dGridConfig(SimpleArgs.int(parsed, "rays", 192)) } catch (e: IllegalArgumentException) {
        System.err.println("[plan3d] --rays: ${e.message}"); exitProcess(64)
    }
    val leadS = SimpleArgs.float(parsed, "lead", 0.3f)
    // WEAVE-2R D-1: --ig-weight W (default unset = 0 = base behavior) -> plan3dPlanConfig.
    val igWeight = try { SimpleArgs.float(parsed, "ig-weight", 0f) } catch (e: IllegalArgumentException) {
        System.err.println("[plan3d] --ig-weight: ${e.message}"); exitProcess(64)
    }
    // WEAVE-2R D-2: --capture <dir> -> WEAVE-1/CAM-O bundle per seed under <dir>/plan3d_seed<S>/
    val captureRoot = parsed["capture"]?.let { d ->
        if (d == "true") { System.err.println("[plan3d] --capture requires a directory"); exitProcess(64) }
        File(d).apply { mkdirs() }
    }
    val dry = parsed["dry"] == "true"
    val seeds = try {
        if (parsed.containsKey("seeds")) parseSeedSpec(parsed["seeds"]!!) else (5000..5031).toList()
    } catch (e: IllegalArgumentException) { System.err.println("[plan3d] --seeds: ${e.message}"); exitProcess(64) }
    val scenes = try { loadScenes(scenesPath) } catch (e: Exception) {
        System.err.println("[plan3d] cannot load scenes from $scenesPath: ${e.message}"); exitProcess(1)
    }

    // ---- connect (same choreography as Main.kt) ----
    var sock: Socket? = null
    for (i in 0 until 5) {
        try { sock = Socket(sim.host, sim.port).apply { tcpNoDelay = true }; break } catch (e: Exception) {
            println("[plan3d] connect ${i + 1}/5 failed: ${e.message}"); if (i < 4) Thread.sleep(2_000)
        }
    }
    val s = sock ?: run { System.err.println("[plan3d] CONNECT_FAIL ${sim.host}:${sim.port}"); exitProcess(1) }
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
    // WEAVE-2R D-2: latest 'C' capture reply (only ever populated when --capture sent one;
    // the DEFAULT path never requests and the reader's 'C' branch never fires).
    val latestCapture = AtomicReference<Plan3dCapture.Reply?>(null)
    val flyingSeen = AtomicBoolean(false)
    val sReplies = ConcurrentLinkedQueue<JSONObject>()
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
                        'T' -> if (JSONObject(String(payload)).optBoolean("flying", false)) flyingSeen.set(true)
                        'C' -> SimCodec.parseCaptureReply(payload)?.let {
                            latestCapture.set(Plan3dCapture.Reply(it.first, it.second, now))
                        }
                        else -> Unit   // 'T' telemetry ignored for eval (P.true is richer)
                    }
                } catch (e: Exception) { System.err.println("[plan3d] bad ${type} frame: ${e.message}") }
            }
        } catch (_: Exception) { }
        readerLost.set(true)
    }.apply { isDaemon = true; name = "plan3d-read" }.start()

    send('C', """{"cmd":"enable"}""")
    println("[plan3d] connected ${sim.host}:${sim.port} seeds=${seeds.size} out=${outDir} dry=$dry rays=${gridCfg.raysX}x${gridCfg.raysY} lead_s=$leadS" +
        (if (igWeight != 0f) " ig_weight=$igWeight" else "") +
        (if (captureRoot != null) " capture=$captureRoot" else ""))

    // wait for a first P so infra problems surface once, not per seed
    val tConn = System.currentTimeMillis()
    while (latestPose.get() == null) {
        if (readerLost.get() || System.currentTimeMillis() - tConn > 15_000) {
            System.err.println("[plan3d] no P pose within 15 s — bridge not streaming"); exitProcess(1)
        }
        Thread.sleep(20)
    }

    val results = ResultsFile(File(outDir, "results.json"))
    val allPlanMs = ArrayList<Long>()
    val counts = LinkedHashMap<String, Int>()
    for (v in EvalVerdict.entries) counts[v.name.lowercase()] = 0
    var sceneFails = 0

    for (seed in seeds) {
        val scene = scenes[seed]
        if (scene == null) { println("[seed $seed] SKIP no scene in $scenesPath"); continue }
        val r = runSeed(seed, scene, send, sink, latestDepth, latestPose, sReplies, readerLost, outDir, maxMs, dry, planContactM, groundElevDownM, gridCfg, leadS, igWeight, captureRoot, latestCapture)
        results.add(r)
        val v = r.getString("verdict")
        counts[v] = (counts[v] ?: 0) + 1
        if (v == "scene_fail") sceneFails++
        (r.optJSONArray("plan_ms_samples")?.let { arr -> (0 until arr.length()).map { arr.getLong(it) } } ?: emptyList())
            .let { allPlanMs.addAll(it) }
    }
    send('C', """{"cmd":"disable"}""")

    // ---- final table + SUMMARY ----
    println("---- PLAN-3D RESULTS ----")
    println("%-8s %-9s %-14s %6s %8s %8s %8s %10s".format("seed", "verdict", "reason", "t_s", "err_m", "plan_ms", "max_ms", "clr_m"))
    for (i in 0 until results.rows.length()) {
        val r = results.rows.getJSONObject(i)
        println("%-8d %-9s %-14s %6s %8s %8s %8s %10s".format(
            r.getInt("seed"), r.getString("verdict"), r.optString("reason", "-"),
            fmt(r, "t_s"), fmt(r, "reached_err_m"), fmt(r, "planner_mean_ms"), fmt(r, "planner_max_ms"), fmt(r, "min_clearance_m")))
    }
    val mean = if (allPlanMs.isEmpty()) 0.0 else allPlanMs.sum().toDouble() / allPlanMs.size
    val maxM = if (allPlanMs.isEmpty()) 0.0 else allPlanMs.max().toDouble()
    println("SUMMARY arrive=${counts["arrived"]} crash=${counts["crashed"]} stuck=${counts["stuck"]} lost=${counts["lost"]}" +
        (if (sceneFails > 0) " scene_fail=$sceneFails" else "") +
        " plan_ms_mean=%.1f plan_ms_max=%.1f".format(mean, maxM))
    println("(planner budget: 30 ms/cycle on the phone — mean %.1f ms, max %.1f ms)".format(mean, maxM))
    exitProcess(0)
}

private fun fmt(r: JSONObject, key: String): String =
    if (r.has(key) && !r.isNull(key)) "%.2f".format(r.getDouble(key)) else "-"

/** One-char cell state for the compact diag line. */
private fun cellCh(s: CellState): Char = when (s) {
    CellState.OCCUPIED -> 'O'
    CellState.FREE -> 'F'
    CellState.UNKNOWN -> 'U'
}

private fun runSeed(
    seed: Int, scene: SceneDef,
    send: (Char, String) -> Boolean, sink: SimSink,
    latestDepth: AtomicReference<Pair<com.ryan.dronerelay.pilot.map.DepthFrame, Long>?>,
    latestPose: AtomicReference<PoseTrue?>,
    sReplies: ConcurrentLinkedQueue<JSONObject>, readerLost: AtomicBoolean,
    outDir: File, maxMs: Long, dry: Boolean, planContactM: Float, groundElevDownM: Float,
    gridCfg: GridConfig, leadS: Float,
    igWeight: Float, captureRoot: File?,
    latestCapture: AtomicReference<Plan3dCapture.Reply?>,
): JSONObject {
    val row = JSONObject().put("seed", seed)
    // WEAVE-2R D-1: the per-seed row carries its weight (only when non-default, so the
    // no-flag results.json row shape stays byte-identical to base).
    if (igWeight != 0f) row.put("ig_weight", igWeight.toDouble())
    fun done(verdict: String, reason: String, extra: JSONObject.() -> Unit = {}): JSONObject {
        row.put("verdict", verdict).put("reason", reason); extra(row); return row
    }
    println("[seed $seed] scene_load")
    System.out.flush()   // per-seed one-liners, tail-able as the eval walks the seed list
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
    val boxes: List<Box> = rep.optJSONArray("obstacles")?.let { boxesFromJsonArray(it) } ?: scene.obstacles
    // FIX C (t_bd5a3add): the bridge now echoes the scene start it respawned the drone to.
    val startNED = rep.optJSONArray("start_ned")?.let {
        if (it.length() == 3) doubleArrayOf(it.getDouble(0), it.getDouble(1), it.getDouble(2)) else null
    }
    println("[seed $seed] scene loaded obstacles=${boxes.size} d_goal=${scene.dGoalM}" +
        " plan_margin_m=%.2f verdict_margin_m=%.2f ground_elev_down_m=%.2f".format(planContactM, CRASH_MARGIN_M, groundElevDownM) +
        (startNED?.let { " start=[%.1f,%.1f,%.1f]".format(it[0], it[1], it[2]) } ?: ""))
    if (dry) return done("dry", "dry")

    // FIX C: pose-freshness tracker. Every P parse allocates a NEW PoseTrue, so identity
    // change == the pose clock advanced. A frozen Unity / silent bridge stops the clock;
    // each phase below checks simStall() instead of burning its whole timeout budget
    // (the 2026-11-17 smoke sat 60 s in climb during a 212 s freeze). The socket read is
    // on the daemon reader thread, so the per-seed loop never blocks on the wire anyway.
    var lastPoseSeen: PoseTrue? = null
    var lastPoseChangeMs = System.currentTimeMillis()
    fun freshPose(): PoseTrue? {
        val p = latestPose.get()
        if (p !== lastPoseSeen) { lastPoseSeen = p; lastPoseChangeMs = System.currentTimeMillis() }
        return p
    }

    // ---- takeoff: wait flying && alt >= 2 (60 s cap) ----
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

    // ---- regulate to 4.7 m AGL both ways (VelCmd.down positive = DESCENDING, so climb is negative) ----
    val tClimb = System.currentTimeMillis()
    var lastSend = 0L
    while (true) {
        val p = freshPose() ?: break
        if (abs(p.alt - CRUISE_ALT_M) <= 0.15f) break
        val now = System.currentTimeMillis()
        if (now - lastSend >= SEND_INTERVAL_MS) {
            val downCmd = if (p.alt > CRUISE_ALT_M + 0.15f) 0.4f else -0.4f
            sink.sendVel(VelCmd(0f, 0f, downCmd, 0f)); lastSend = now
        }
        if (readerLost.get()) return done("lost", "link_lost")
        if (simStall(now, lastPoseChangeMs)) return done("lost", "sim_stall")
        if (now - tClimb > 60_000) return done("lost", "climb_timeout")
        Thread.sleep(40)
    }

    // ---- settle: |v| <= 0.15 for 1.5 s -> P0 ----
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

    // ---- FIX C tripwire: spawn_invalid (NEVER counted as crashed — rig fault, not policy) ----
    // FIX 7a: twin-sphere semantics via the shared twinContactDistanceM (see the loop below) —
    // a spawn diagonally in a pole corner at Euclidean > 0.65 is a VALID spawn, matching the
    // crash verdict exactly (the two tripwires can no longer disagree about the contact sphere).
    val spawnClr = twinContactDistanceM(p0.north, p0.east, p0.down, boxes, CRASH_MARGIN_M)
    val spawnBad = spawnInvalidReason(p0.north, p0.east, p0.alt, startNED, spawnClr)
    if (spawnBad != null) {
        println("[seed $seed] SPAWN_INVALID: $spawnBad")
        System.out.flush()
        return done("lost", "spawn_invalid")
    }

    // ---- FIX H self-contact guard: extends spawn_invalid to the MEMORY GRID itself ----
    // The tripwire above judges the TRUE boxes; the planner trips on the MAP. Build the seed grid
    // here (before the loop — it is the same grid instance the closed loop uses) and, once one
    // depth frame has been ingested, probe the drone's own cell at radii {0.3,0.5,0.7,0.9} m: the
    // first radius whose ball contains an OCCUPIED cell CENTRE is printed ONCE as `selfcontact` and
    // the seed ends spawn_invalid — a rig/grid artifact (smoke8: ground returns mapped inside the
    // drone's own z-band at hover), the planner never got a fair field. UNKNOWN never counts; no
    // depth within 5 s skips the probe honestly (the loop's own watchdogs cover a silent bridge).
    val grid = RollingGrid(gridCfg)   // --rays (--rays default 192 => 192x108, ray-per-pixel)
    run {
        val tGuard = System.currentTimeMillis()
        var dep = latestDepth.get()
        while (dep == null && !readerLost.get() && System.currentTimeMillis() - tGuard < 5_000) {
            Thread.sleep(50); dep = latestDepth.get()
        }
        if (dep == null) {
            println("[seed $seed] selfcontact: skipped (no depth frame within 5 s)")
        } else {
            val gNow = System.currentTimeMillis()
            val gYaw = Math.toRadians(p0.yawDeg.toDouble())
            grid.update(GridPose(gNow, p0.north + CAM_OFF_M * cos(gYaw).toFloat(),
                p0.east + CAM_OFF_M * sin(gYaw).toFloat(), p0.down, p0.yawDeg, dep.first.camPitchDeg), dep.first)
            // FIX I: ground-plane band -> FREE BEFORE the probe and before the planner ever sees
            // the grid (mapped ground returns are not in-flight obstacles; see clearGroundPlane).
            val gCleared = clearGroundPlane(grid, groundElevDownM, gNow)
            if (gCleared > 0) println("[seed $seed] ground_clear cells=$gCleared at_down=%.2f".format(groundElevDownM))
            // same own-cell FREE mark the loop applies (the robot provably flies in its own cell)
            grid.updateCell(VoxelKeys.keyOf(grid.cfg, p0.north, p0.east, p0.down), grid.cfg.lFree, gNow)
            val occ = grid.occupancySnapshot(gNow).map {
                val c = VoxelKeys.centerOf(grid.cfg, it.first)
                doubleArrayOf(c[0].toDouble(), c[1].toDouble(), c[2].toDouble())
            }
            val failM = selfContactRadiusM(p0.north, p0.east, p0.down, occ)
            if (failM != null) {
                val cells = occupiedCentersWithin(p0.north, p0.east, p0.down, occ, failM + 0.3f)
                    .joinToString(",") { "[%.2f,%.2f,%.2f]".format(it[0], it[1], it[2]) }
                println("[seed $seed] selfcontact m=%.1f cells=[%s]".format(failM, cells))
                System.out.flush()
                return done("lost", "spawn_invalid")
            }
        }
    }

    val goalN = p0.north + scene.dGoalM; val goalE = p0.east; val goalD = -CRUISE_ALT_M
    println("[seed $seed] settled P0=(%.2f,%.2f,%.2f) goal=(%.2f,%.2f,%.2f)".format(p0.north, p0.east, p0.alt, goalN, goalE, CRUISE_ALT_M))

    // ---- WEAVE-2R D-2: capture bundle init (opt-in; null unless --capture) ----
    var capDir: File? = null
    var capIdx = 0
    var lastCapReqMs = 0L
    var lastCapFrame: Plan3dCapture.Reply? = null
    if (captureRoot != null) {
        capDir = File(captureRoot, "plan3d_seed$seed").apply { mkdirs() }
        File(capDir, "frames").mkdirs(); File(capDir, "depths").mkdirs()
        File(capDir, "poses.tsv").writeText(Plan3dCapture.poseTsvLine(-1L, System.currentTimeMillis() / 1000.0, p0))
    }

    // ---- closed loop ----
    val flightStart = System.currentTimeMillis()
    val writer = FpvlogWriter(File(outDir, "seed$seed.fpvlog.jsonl").path, "plan3d seed $seed", flightStart / 1000.0)
    // grid: created at the FIX H self-contact guard above (same instance, now with one ingest)
    val predictor = LatencyPredictor(leadS)   // --lead seconds (default 0.3, PILOT_DESIGN §1)
    // Full-sweep LOOK config (cold-start deadlock experiment): 360 deg / 25 deg/s = 14.4 s sweep
    // fits the 16 s LOOK window (= stuckTimeoutS, so STUCK never interrupts a scan); the initial
    // CRUISE stall before LOOK is lookTimeoutS = 4 s. Defaults stay frozen in PlanConfig; only
    // this eval runner overrides them. SafetyLayer maxYaw = 30 deg/s, so 25 passes unclipped.
    // crashContactM = PLAN envelope (--plan-contact-m, default 0.65 since FIX 5, matching the
    // eval crash envelope; see FIX H/FIX I/FIX 5 history in main()): committed motion
    // AND backup polylines must keep this from OCC cell volumes. The 0.95 FIX D2 experiment was
    // reverted — ground returns in the drone's own z-band made every primitive self-collide at
    // worldPoints[0] (honest stall forever; see FIX H note in main()). The envelope GUARANTEE is
    // asserted OFFLINE by the GT monitor below (GT_VIOLATION + gt_viol_ticks vs the TRUE boxes at
    // CRASH_MARGIN_M 0.65, verdict margin unchanged): pass bar = arrive with 0 violations.
    // FIX I: the config is built by the single tested factory plan3dPlanConfig (BUG 1: the gate
    // in PilotPlanner is exactly `crashContactM > 0f` — one construction site makes a silent
    // later override to 0f impossible), and the ground-plane veto (BUG 2) is cleared on every
    // ingest via clearGroundPlane (--ground-elevation-m), so own-column ground cells cannot
    // veto every move at worldPoints[0].
    require(planContactM > 0f) { "plan envelope disabled: crashContactM must be > 0 to keep the collision+backup gates ON (got $planContactM)" }
    val planCfg = plan3dPlanConfig(planContactM, igWeight)
    val planner = plan3dPilotPlanner(grid, planCfg) { System.currentTimeMillis() }
    // ---- DIAG gatestamp (t_bd5a3add): pin whether the crash-contact gates are REALLY ON in the
    // live path. cfg_crashContactM is read back from planCfg — the ACTUAL PlanConfig instance
    // handed to PilotPlanner on the line above (PilotPlanner caches its cfg privately at
    // PilotPlanner.kt:29; this is the same object reference, so the read-back IS the live value
    // the gate at PilotPlanner.kt:184 tests). pointClear runs the SAME helper the commit gate at
    // PilotPlanner.kt:187/197 uses (CrashEnvelope.pointClear / polylineClear share the per-point
    // test), at the live settle pose p0, with that exact margin and cfg.cell, on the planner's
    // OWN cached grid reference. grid_runner vs grid_planner identity hashes prove the runner's
    // per-ingest updates hit the same RollingGrid the planner commit-checks (PilotPlanner caches
    // grid at construction, PilotPlanner.kt:28 — the runner builds it once per seed at the FIX H
    // guard and only mutates it, never rebuilds it, so these MUST match; a mismatch would mean the
    // planner is planning against a stale map). nearest_occ_m is the true distance from the pose
    // to the nearest OCCUPIED cell VOLUME (0.0 = inside). Diagnostics only: no behavior change.
    run {
        val tGate = System.currentTimeMillis()
        val gateClear = CrashEnvelope.pointClear(
            planner.grid, p0.north, p0.east, p0.down, planCfg.crashContactM, tGate, planCfg.cell)
        val nearestOccM = nearestOccVolumeDistanceM(grid, p0.north, p0.east, p0.down, tGate)
        println("[seed $seed] gatestamp cfg_crashContactM=${planCfg.crashContactM} plan_ms_gate_check=" +
            "pointClear=$gateClear nearest_occ_m=" + (if (nearestOccM.isInfinite()) "inf" else "%.3f".format(nearestOccM)) +
            " grid_runner=${System.identityHashCode(grid)} grid_planner=${System.identityHashCode(planner.grid)}" +
            " cfg_hash=${System.identityHashCode(planCfg)}" +
            // t_bd5a3add: pin the live grid ray budget + prediction lead per seed (append-only).
            " rays=${gridCfg.raysX}x${gridCfg.raysY} lead_s=$leadS")
        System.out.flush()
    }
    val gateOn = planCfg.crashContactM > 0f    // exactly PilotPlanner.kt:184's live gate condition
    // ---- diag instrumentation: own A* instance (scratch state independent of the planner's).
    // FIX 13: constructed with planCfg exactly like the planner's route planner (one wiring
    // factory for both), so the astar=NN diag columns reflect the REAL inflated search. ----
    val diagAstar = RyanAstar(planCfg)
    var planTicks = 0
    // WEAVE-2R D-1 per-seed counters (only counted while the term is live):
    //   weaveTicks = plan ticks whose COMMITTED primitive had |spec.right| > 0.05 m/s
    //   igTicks    = plan ticks whose committed IG was > 0
    var weaveTicks = 0
    var igTicks = 0
    var lastAstarMs = -10_000L
    val safety = SafetyLayer(SafetyConfig())
    // Eval knob: widen the no-progress window 25 s -> 40 s. The LOOK sweep completes ~18.4 s
    // (4 s stall + 14.4 s sweep); with the 25 s window the rule's first lookback fires at t=25 s,
    // i.e. <7 s after the sweep, before slow post-unlock progress (0.4-1 m/s) can show the
    // required 0.5 m. With 40 s the first full lookback lands at t=40 s; if nothing commits the
    // stuck_12s verdict (STUCK from 20 s -> fires at 32 s) still closes the run out honestly first.
    val monitor = VerdictMonitor(VerdictConfig(timeoutMs = maxMs, progressWindowMs = 40_000L)).apply { start(flightStart, p0.north, p0.east, goalN, goalE) }

    var lastPoseRef: PoseTrue? = null
    var lastDepthRef: Pair<com.ryan.dronerelay.pilot.map.DepthFrame, Long>? = null
    var lastSendMs = 0L
    var lastPlanMs = -1_000L
    var lastDepthRecvMs = flightStart
    var lastCmd = VelCmd.ZERO
    // FIX 9: runner altitude-floor state (engaged below 4.0 m AGL, released at 4.55 m; applied on
    // every plan tick — the 10 Hz stream re-sends the floored command between plan ticks).
    var altFloorActive = false
    // FIX 16b: runner altitude-CEILING state (engaged above 8.0 m AGL, released at 7.55 m —
    // the fence_alt climb-out class; applied on every plan tick right after the floor).
    var altCeilActive = false
    var pred: RobotState? = null
    var lastBehavior: Behavior? = null
    var lastTag: String?
    var planSamples = ArrayList<Long>()
    var minClr = Float.MAX_VALUE
    // ---- E: ground-truth measurement state (see gtPolylineMinClearanceM below) ----
    var gtMin = Double.POSITIVE_INFINITY
    var gtViol = 0
    var occSettlePrinted = false
    val gtMargin = CRASH_MARGIN_M.toDouble()
    var reachedErr = Double.NaN
    var verdict = "lost"; var reason = "link_lost"; var crashed = false

    while (true) {
        val now = System.currentTimeMillis()
        // FIX C sim_stall watchdog: pose clock not advancing for >10 s while airborne
        // (frozen Unity / silent bridge) — end the seed NOW, skip the land-wait that
        // made every 2026-11-17 failure look like t=20.1 s. Never counted as crashed.
        if (simStall(now, lastPoseChangeMs)) { verdict = "lost"; reason = "sim_stall"; break }
        val p = freshPose()
        if (p != null && p !== lastPoseRef) {
            lastPoseRef = p
            val robot = RobotState(p.tMs, p.north, p.east, p.down, p.velN, p.velE, p.velD, p.yawDeg)
            if (robot.valid) pred = predictor.predict(robot)
        }
        val depth = latestDepth.get()
        if (depth != null && depth !== lastDepthRef && p != null && pred != null) {
            lastDepthRef = depth
            lastDepthRecvMs = now
            val yawRad = Math.toRadians(p.yawDeg.toDouble())
            grid.update(GridPose(now, p.north + CAM_OFF_M * cos(yawRad).toFloat(), p.east + CAM_OFF_M * sin(yawRad).toFloat(),
                p.down, p.yawDeg, depth.first.camPitchDeg), depth.first)
            // INGEST FIX (deadlock at spawn): the depth viewpoint sits CAM_OFF_M=0.30 m AHEAD of
            // the pose (SIM-1 calibration) and MAP-1 DDA walks are monotone, so the rays start a
            // full cell in front of the drone and can NEVER mark the cell the drone occupies FREE.
            // PilotPlanner's known-free commit gate probes the commit slice from worldPoints[0] =
            // the pose cell, so with that cell permanently UNKNOWN nothing is ever committable,
            // the drone never moves, and the cell stays unseen — a self-sustaining stall (verified
            // live: rej=81/54/0/0 — 54 freeOk rejects, every one from the pose cell). The robot's
            // own cell is trivially free evidence (the robot is flying inside it): insert one FREE
            // mark per depth frame through the public store API.
            grid.updateCell(VoxelKeys.keyOf(grid.cfg, p.north, p.east, p.down), grid.cfg.lFree, now)
            // FIX I: keep the ground-plane band cleared on EVERY ingest (same rule as the settle
            // guard above) — the envelope must never see mapped ground as an in-flight obstacle.
            clearGroundPlane(grid, groundElevDownM, now)
            // ---- E: settle-moment occ print near the pole. The grid is created at settle and only
            // has a belief after the FIRST depth ingest, so the first ingest IS the settle snapshot.
            if (!occSettlePrinted) {
                occSettlePrinted = true
                println("[seed $seed] occ_near_pole cells=" + occNearPole(grid, now)); System.out.flush()
            }
            if (now - lastPlanMs >= 150) {     // >=5 Hz cap on planning
                lastPlanMs = now
                val t0 = System.nanoTime()
                val outp = planner.planDetailed(pred, goalN, goalE, goalD, now)
                planSamples.add((System.nanoTime() - t0) / 1_000_000)
                // WEAVE-2R D-1 per-tick weave/ig accounting (zero cost when the term is off).
                var weaveTick = false
                if (planCfg.wWeaveIg != 0f) {
                    weaveTick = (outp.chosenSpec?.right ?: 0f).let { it > 0.05f || it < -0.05f }
                    if (weaveTick) weaveTicks++
                    if (planner.lastCommittedIg > 0f) igTicks++
                }
                lastBehavior = outp.behavior; lastTag = outp.tag
                // ---- E: GT violation detector — TRUE clearances of the COMMITTED polylines
                // (chosen + backup, FULL extent, not just the commit slice) vs the TRUE boxes.
                // A violation tick = either polyline has a point with true clearance <= 0.65 m.
                if (outp.chosen != null) {
                    val cm = gtMinOf(outp.chosen, boxes)
                    val bm = gtMinOf(outp.backup, boxes)
                    val tickMin = min(cm, bm)
                    if (tickMin < gtMin) gtMin = tickMin
                    if (tickMin <= gtMargin) {
                        gtViol++
                        if (gtViol == 1) {
                            val wp = gtWorstPoint(listOf(outp.chosen, outp.backup), boxes)
                            println("[seed $seed] GT_VIOLATION t=%.1fs chosen_min=%s bk_min=%s worst_pt=(%.3f,%.3f,%.3f)".format(
                                (now - flightStart) / 1000.0, fmtM(cm), fmtM(bm), wp[0], wp[1], wp[2]))
                            System.out.flush()
                        }
                    }
                }
                // ---- diag line: grid visibility along vel (or north when ~hover) + lateral sides ----
                planTicks++
                if (outp.tag?.contains("no-committable") == true || planTicks % 10 == 1) {
                    val spd = hypot(hypot(p.velN.toDouble(), p.velE.toDouble()), p.velD.toDouble())
                    val un: Double; val ue: Double; val ud: Double
                    if (spd < 0.05) { un = 1.0; ue = 0.0; ud = 0.0 } else { un = p.velN / spd; ue = p.velE / spd; ud = p.velD / spd }
                    val ln = StringBuilder()
                    for (dm in doubleArrayOf(0.3, 0.6, 0.9, 1.2, 1.5)) {
                        if (ln.isNotEmpty()) ln.append(' ')
                        ln.append(cellCh(grid.query((p.north + dm * un).toFloat(), (p.east + dm * ue).toFloat(), p.down, now)))
                    }
                    // heading = (cos yaw, sin yaw) in (N,E); right = 90 deg clockwise = (-sin, cos); left = -right.
                    val yr = Math.toRadians(p.yawDeg.toDouble())
                    val rN = -sin(yr); val rE = cos(yr)
                    val sd = StringBuilder()
                    for ((dm, sgn) in listOf(1.0 to -1.0, 2.0 to -1.0, 1.0 to 1.0, 2.0 to 1.0)) {  // l1 l2 r1 r2
                        if (sd.isNotEmpty()) sd.append(' ')
                        sd.append(cellCh(grid.query((p.north + sgn * dm * rN).toFloat(), (p.east + sgn * dm * rE).toFloat(), p.down, now)))
                    }
                    var astarInfo = ""
                    if (now - lastAstarMs >= 1000) {
                        lastAstarMs = now
                        val rt = diagAstar.route(grid, pred, goalN, goalE, goalD, now)
                        astarInfo = " astar=" + rt.size +
                            if (rt.isNotEmpty()) " astar_last_d=%.2f".format(horizDist(rt.last().north, rt.last().east, goalN, goalE).toDouble()) else ""
                    }
                    // back probe (braking can need cells BEHIND the pose) + 3x3 disc at the first
                    // backup-rejected commit point (row-major along N then E, centred on pc).
                    val bk = StringBuilder()
                    for (dm in doubleArrayOf(0.3, 0.6)) {
                        if (bk.isNotEmpty()) bk.append(' ')
                        bk.append(cellCh(grid.query((p.north - dm).toFloat(), p.east, p.down, now)))
                    }
                    val failPC = planner.lastBackupFailPC
                    var diskInfo = ""
                    if (failPC != null) {
                        val sb = StringBuilder()
                        for (di in -1..1) for (dj in -1..1)
                            sb.append(cellCh(grid.query(failPC.north + di * 0.25f, failPC.east + dj * 0.25f, failPC.down, now)))
                        diskInfo = " failspec=${planner.lastBackupFailSpec} pc=(%.2f,%.2f) disk=%s".format(
                            failPC.north, failPC.east, sb)
                    }
                    println("[seed $seed] diag t=%.1f occ=%d pose=%s line=[%s] rej=%d/%d/%d/%d/%d/%d vel=(%.2f,%.2f,%.2f) speed=%.2f goal_d=%.2f b=%s side=[%s] back=[%s]%s%s g=%s".format(
                        (now - flightStart) / 1000.0, grid.occupiedCount(now),
                        cellCh(grid.query(p.north, p.east, p.down, now)), ln,
                        // collide/free/backup/speed/contact/fog — the 5th field (round 6) is the
                        // crash-envelope gate rejection count (planner.rejContact), the 6th (FIX 3)
                        // the hostile-fog veto count (planner.rejFog): commits rejected for passing
                        // within crashContactM of UNKNOWN cells adjacent to OCCUPIED ones.
                        planner.rejCollide, planner.rejFree, planner.rejBackup, planner.rejSpeed, planner.rejContact, planner.rejFog,
                        p.velN, p.velE, p.velD, spd,
                        horizDist(p.north, p.east, goalN, goalE).toDouble(), outp.behavior, sd, bk, diskInfo, astarInfo,
                        // DIAG: live crash-contact gate flag read from the planner's own config
                        // instance every tick (always-cheap) — ON iff PilotPlanner.kt:184 passes.
                        if (gateOn) "ON" else "OFF") +
                        // LAG INSTRUMENTATION (t_bd5a3add): the command actually streamed at the
                        // bridge between planner ticks (lastCmd from the PREVIOUS plan tick —
                        // this tick's res.cmd is appended to the fpvlog tag below). Paired with
                        // the achieved vel=(...) ahead of it, it prices the command->response lag.
                        " cmd=(%.2f,%.2f,%.2f)".format(lastCmd.fwd, lastCmd.right, lastCmd.down))
                }
                val res = safety.filter(outp.cmd, SafetyInput(now, now, p.tMs, p.alt, p.north, p.east, p.yawDeg, 100, null, true))
                if (res.action != SafetyAction.NONE) println("[seed $seed] safety ${res.action}: ${res.reasons}")
                // FIX 9: RUNNER ALTITUDE FLOOR (see applyAltFloor docs) — the runner owns the floor
                // during the mission; the planner keeps full vertical freedom above 4.0 m AGL.
                val floored = applyAltFloor(res.cmd, p.alt, altFloorActive)
                if (floored.second && !altFloorActive)
                    println("[seed $seed] ALT_FLOOR engaged alt=%.2f".format(p.alt.toDouble()))
                if (!floored.second && altFloorActive)
                    println("[seed $seed] ALT_FLOOR released alt=%.2f".format(p.alt.toDouble()))
                altFloorActive = floored.second
                // FIX 16b: RUNNER ALTITUDE CEILING (see applyAltCeiling docs) — applied
                // immediately after the floor so the ceiling governs the same command stream
                // the floor does (thin-seed fence_alt climb-out class, eval_full5 6000-6002).
                val ceiled = applyAltCeiling(floored.first, p.alt, altCeilActive)
                if (ceiled.second && !altCeilActive)
                    println("[seed $seed] ALT_CEIL engaged alt=%.2f".format(p.alt.toDouble()))
                if (!ceiled.second && altCeilActive)
                    println("[seed $seed] ALT_CEIL released alt=%.2f".format(p.alt.toDouble()))
                altCeilActive = ceiled.second
                lastCmd = ceiled.first
                if (outp.behavior == Behavior.ARRIVE && reachedErr.isNaN())
                    reachedErr = horizDist(p.north, p.east, goalN, goalE).toDouble()
                val yawRad2 = Math.toRadians(p.yawDeg.toDouble())
                val q = doubleArrayOf(cos(yawRad2 / 2), 0.0, 0.0, sin(yawRad2 / 2))
                try {
                    writer.frame(
                        (now - flightStart) / 1000.0,
                        doubleArrayOf(p.north.toDouble(), p.east.toDouble(), p.down.toDouble()), q,
                        doubleArrayOf(goalN.toDouble(), goalE.toDouble(), goalD.toDouble()),
                        // LAG INSTRUMENTATION (t_bd5a3add): this tick's COMMITTED command appended
                        // to the tag — every planner tick (the 10 Hz sink re-sends exactly this
                        // until the next plan), so fpvlog pairs cmd -> achieved vel for lag fits.
                        lastTag + " b=" + lastBehavior +
                        " cmd=(%.2f,%.2f,%.2f)".format(lastCmd.fwd, lastCmd.right, lastCmd.down) +
                        (if (altFloorActive) " alt_floor" else "") +
                        (if (altCeilActive) " alt_ceil" else "") +
                        // WEAVE-2R D-1: fpvlog weave/ig columns only while the term is live.
                        (if (planCfg.wWeaveIg != 0f) " weave=" + (if (weaveTick) 1 else 0) +
                            " ig=%.3f".format(planner.lastCommittedIg) else ""),
                        outp.chosen?.let { fitPts(it) }, outp.backup?.let { fitPts(it) },
                        outp.candidates.take(8).map { fitPts(it) },
                    )
                } catch (e: IllegalArgumentException) {
                    try {   // fpvlog spec tripped (path caps) — degrade to a plain frame, never kill the eval
                        writer.frame((now - flightStart) / 1000.0,
                            doubleArrayOf(p.north.toDouble(), p.east.toDouble(), p.down.toDouble()), q, null,
                            "log_degraded: ${e.message}")
                    } catch (_: Exception) { }
                }
            }
        }
        // ---- WEAVE-2R D-2 --capture: request the bridge-cached SCENE jpeg at <= 5 Hz and
        // persist each NEW reply as one bundle tick (jpg + the matching latest 'D' depth +
        // freshest pose). Requests ride the EXISTING 'C' command channel; no capture reply
        // ever arrives unless we ask. ----
        if (capDir != null) {
            if (now - lastCapReqMs >= 200) {
                lastCapReqMs = now
                send('C', SimCodec.captureRequestJson.decodeToString())
            }
            val cap = latestCapture.get()
            if (cap != null && cap !== lastCapFrame) {
                lastCapFrame = cap
                val dep = latestDepth.get()
                val posNow = latestPose.get() ?: p
                if (dep != null && posNow != null) {
                    Plan3dCapture.writeFrame(capDir, capIdx, cap, dep.first, posNow)
                    capIdx++
                }
            }
        }
        if (p == null) { Thread.sleep(50); continue }
        val clr0 = minBoxClearance(p.north, p.east, p.down, boxes, 0f)
        if (clr0 < minClr) minClr = clr0
        // FIX 7a (t_bd5a3add, smoke21 seed 5000): the crash verdict is the twin's physical
        // DRONE_CONTACT_M sphere — EUCLIDEAN point->true-AABB-surface distance <= CRASH_MARGIN_M —
        // measured through the ONE shared function twinContactDistanceM (margin-0 surface distance
        // minus the contact margin), identical semantics to the GT monitor above (gtMinOf feeds the
        // same margin-0 minBoxClearance, violation threshold gtMargin = CRASH_MARGIN_M): verdict and
        // gt_min/gt_viol can no longer disagree — smoke21's verdict=crashed with gt_viol=0 /
        // min_clr=0.81 was the runner's per-face inflated AABB counting a diagonal corner 0.60/0.55
        // off two faces as contact while the true surface distance was 0.81 > 0.65.
        val hit = monitor.tick(now, lastBehavior, p.alt, p.north, p.east,
            twinContactDistanceM(p.north, p.east, p.down, boxes, CRASH_MARGIN_M))
        if (hit != null) {
            verdict = when (hit.verdict) {
                EvalVerdict.ARRIVED -> "arrived"; EvalVerdict.CRASHED -> "crashed"
                EvalVerdict.STUCK -> "stuck"; EvalVerdict.LOST -> "lost"
            }
            reason = hit.reason; crashed = hit.verdict == EvalVerdict.CRASHED
            if (verdict == "stuck" && reason == "timeout") reason = "timeout"
            break
        }
        if (readerLost.get()) break
        // FIX 16a: STALE-DEPTH-FEED HOVER GUARD (see staleFeedCmd docs). >=1 s without D the
        // 10 Hz re-send stream HOVER instead of replaying the last command — crashes 5000/5031
        // glided into geometry at 0.65-0.69 m during a ~20 s D outage, outside planner activity.
        val resendCmd = staleFeedCmd(now, lastDepthRecvMs, lastCmd)
        if (now - lastSendMs >= SEND_INTERVAL_MS) { sink.sendVel(resendCmd); lastSendMs = now }
        Thread.sleep(40)
    }
    writer.close()

    // ---- E: end-of-seed grid belief vs truth: pole-neighbourhood printout + full OCC dump file.
    // Uses the CURRENT clock so the decayed state is exactly what the planner would see right now.
    val tOccEnd = System.currentTimeMillis()
    println("[seed $seed] occ_near_pole cells=" + occNearPole(grid, tOccEnd)); System.out.flush()
    writeOccDump(outDir, seed, grid, tOccEnd)

    // ---- verdict wrap-up: zero (crash), land, wait down ----
    if (crashed) repeat(3) { sink.sendVel(VelCmd.ZERO); Thread.sleep(20) }
    sink.land { _, _ -> }
    // sim_stall: the bridge/sim is frozen — a land cannot complete anyway and the 20 s
    // land-wait only inflates the t_s column (FIX C: skip the wait, keep the command).
    if (reason != "sim_stall") {
        // Land wait capped at 20 s: the Blocks land often stalls with the drone clamped at low alt,
        // and the next seed's scene_load + takeoff re-handles the drone anyway — waiting longer
        // only idles the eval (60 s x 32 seeds of dead time).
        val tLand = System.currentTimeMillis()
        while (true) {
            val p = latestPose.get()
            if ((p != null && p.alt <= 0.3f) || readerLost.get() || System.currentTimeMillis() - tLand > 20_000) break
            Thread.sleep(100)
        }
    }
    val fin = latestPose.get()
    val tS = (System.currentTimeMillis() - flightStart) / 1000.0
    println("[seed $seed] verdict=$verdict reason=$reason t=%.1fs".format(tS) +
        (if (!reachedErr.isNaN()) " reached_err=%.2fm".format(reachedErr) else "") +
        (if (minClr != Float.MAX_VALUE) " min_clr=%.2fm".format(minClr) else "") +
        " gt_min=%s gt_viol=%d".format(fmtM(gtMin), gtViol))
    System.out.flush()   // one flushed one-liner per seed so progress tails live

    val mean = if (planSamples.isEmpty()) 0.0 else planSamples.sum().toDouble() / planSamples.size
    val mx = if (planSamples.isEmpty()) 0.0 else planSamples.max().toDouble()
    row.put("verdict", verdict).put("reason", reason)
        .put("t_s", round2(tS))
        .put("planner_mean_ms", round2(mean)).put("planner_max_ms", round2(mx))
        .put("min_clearance_m", num(if (minClr == Float.MAX_VALUE) Double.NaN else minClr.toDouble()))
        .put("gt_min_clearance_m", num3(if (gtMin.isInfinite()) Double.NaN else gtMin))
        .put("gt_viol_ticks", gtViol)
        .put("reached_err_m", num(reachedErr))
        .put("final_n", num(fin?.north?.toDouble() ?: Double.NaN))
        .put("final_e", num(fin?.east?.toDouble() ?: Double.NaN))
        .put("final_alt", num(fin?.alt?.toDouble() ?: Double.NaN))
        .put("plan_ms_samples", JSONArray(planSamples))
    // ---- WEAVE-2R result row extras (gated so the no-flag row shape is byte-identical) ----
    if (igWeight != 0f) {
        val weavePct = if (planTicks > 0) weaveTicks * 100.0 / planTicks else 0.0
        row.put("weave_active_s", round2(weavePct * tS / 100.0))
            .put("weave_active_pct", round2(weavePct))
            .put("ig_ticks", igTicks)
    }
    if (capDir != null) {
        // leg_end_frame = last captured frame when the route leg ended in arrival (design D-2);
        // -1 when the verdict is not arrived (band leg not defined).
        val legEnd = if (verdict == "arrived") capIdx - 1 else -1
        Plan3dCapture.writeMeta(capDir, seed, igWeight, capIdx, legEnd, verdict, scene.obstacles)
        row.put("capture_frames", capIdx)
    }
    return row
}

private fun round2(x: Double): Double = Math.round(x * 100) / 100.0

private fun round3(x: Double): Double = Math.round(x * 1000) / 1000.0

/** JSONObject rejects non-finite doubles — non-finite numbers serialize as null. */
private fun num(x: Double): Any = if (x.isFinite()) round2(x) else JSONObject.NULL

/** Like [num] but 3 decimals: the smoke's culprit clearance is 0.017 m — round2 would erase it. */
private fun num3(x: Double): Any = if (x.isFinite()) round3(x) else JSONObject.NULL

/** Downsample planner polylines to <= 32 points (fpvlog cap) keeping the final point. */
private fun fitPts(pts: List<RoutePoint>): List<DoubleArray> {
    var step = 1
    while ((pts.size + step - 1) / step > 32) step++
    val out = ArrayList<DoubleArray>(33)
    var i = 0
    while (i < pts.size) { out.add(pt(pts[i])); i += step }
    val last = pt(pts.last())
    if (out.isNotEmpty() && out.last().toList() == last.toList()) out[out.size - 1] = last else out.add(last)
    return out
}

private fun pt(p: RoutePoint) = doubleArrayOf(p.north.toDouble(), p.east.toDouble(), p.down.toDouble())

// ============================ E: ground-truth measurement ============================
// Measurement only (t_bd5a3add smoke5): prove whether the depth-built grid misrepresents the
// thin pole (grid-vs-truth geometry error) or the commit gate leaves deep polyline points
// unchecked. Nothing here changes planner logic, gates or margins.

/**
 * Smallest TRUE clearance (point -> box surface, margin 0) over every point of a committed
 * polyline, clamped at 0.0: inside an obstacle -> 0.0, clear -> > 0. +inf for an empty polyline.
 */
fun gtPolylineMinClearanceM(points: List<DoubleArray>, boxes: List<Box>): Double {
    val raw = gtPolylineMinClearanceSignedM(points, boxes)
    return if (raw < 0.0) 0.0 else raw
}

/** Signed variant (penetration visible as negatives) — used by the in-loop detector. */
private fun gtPolylineMinClearanceSignedM(points: List<DoubleArray>, boxes: List<Box>): Double {
    var best = Double.POSITIVE_INFINITY
    for (p in points) for (b in boxes) {
        val d = pointBoxDistance(p[0].toFloat(), p[1].toFloat(), p[2].toFloat(), b, 0f).toDouble()
        if (d < best) best = d
    }
    return best
}

private fun gtMinOf(pts: List<RoutePoint>?, boxes: List<Box>): Double =
    if (pts.isNullOrEmpty()) Double.POSITIVE_INFINITY
    else gtPolylineMinClearanceSignedM(pts.map { pt(it) }, boxes)

/** Worst (minimum-clearance) point over both committed polylines — for the violation print. */
private fun gtWorstPoint(polylines: List<List<RoutePoint>?>, boxes: List<Box>): DoubleArray {
    var best = Double.POSITIVE_INFINITY
    var worst = doubleArrayOf(Double.NaN, Double.NaN, Double.NaN)
    for (poly in polylines) { if (poly == null) continue
        for (q in poly) for (b in boxes) {
            val d = pointBoxDistance(q.north, q.east, q.down, b, 0f).toDouble()
            if (d < best) { best = d; worst = doubleArrayOf(q.north.toDouble(), q.east.toDouble(), q.down.toDouble()) }
        } }
    return worst
}

/** Occupied grid cell CENTRES inside the seed-5000 pole neighbourhood, as [[n,e,d],...] text. */
private fun occNearPole(grid: RollingGrid, nowMs: Long): String {
    val sb = StringBuilder()
    for ((key, _) in grid.occupancySnapshot(nowMs)) {
        val c = VoxelKeys.centerOf(grid.cfg, key)
        if (c[0] >= 0.5f && c[0] <= 3.0f && c[1] >= -0.5f && c[1] <= 2.5f) {
            if (sb.isNotEmpty()) sb.append(",")
            sb.append("[%.2f,%.2f,%.2f]".format(c[0].toDouble(), c[1].toDouble(), c[2].toDouble()))
        }
    }
    return "[" + sb + "]"
}

/** End-of-seed OCC dump: every occupied cell the grid reports, quantized by cell centre, |n|/|e| <= 60 m. */
private fun writeOccDump(outDir: File, seed: Int, grid: RollingGrid, nowMs: Long) {
    val cells = JSONArray()
    for ((key, _) in grid.occupancySnapshot(nowMs)) {
        val c = VoxelKeys.centerOf(grid.cfg, key)
        if (abs(c[0]) > 60f || abs(c[1]) > 60f) continue
        cells.put(JSONArray().put(round3(c[0].toDouble())).put(round3(c[1].toDouble())).put(round3(c[2].toDouble())).put(1))
    }
    val dump = JSONObject().put("seed", seed).put("cell", grid.cfg.cell.toDouble())
        .put("t_end", nowMs).put("cells", cells)
    // PLAN-3Db step2b: the fine near-field grid rides along — SAME per-cell [n,e,d,1] format under
    // the new "cells_fine" key with its own "fine_cell" size (0.10 when enabled). The legacy
    // "cells"/"cell" keys are untouched, so every existing eval script parses the dump unchanged;
    // when multi-res is disabled the new keys are simply absent.
    grid.fine?.let { f ->
        val fineCells = JSONArray()
        for ((key, _) in f.occupancySnapshot(nowMs)) {
            val c = VoxelKeys.centerOf(f.cfg, key)
            if (abs(c[0]) > 60f || abs(c[1]) > 60f) continue
            fineCells.put(JSONArray().put(round3(c[0].toDouble())).put(round3(c[1].toDouble())).put(round3(c[2].toDouble())).put(1))
        }
        dump.put("fine_cell", f.cfg.cell.toDouble()).put("cells_fine", fineCells)
    }
    dump.let { File(outDir, "seed$seed.occ.json").writeText(it.toString(1) + "\n") }
}

private fun fmtM(x: Double): String = if (x.isFinite()) "%.3f".format(x) else "inf"

/**
 * DIAG (t_bd5a3add gatestamp): distance in metres from the pose to the nearest OCCUPIED cell
 * VOLUME the grid reports at [nowMs] (gap to the cell's box, 0.0 when inside; +inf when nothing
 * is occupied). Pure read-only over occupancySnapshot — no store mutation, no behavior change.
 */
private fun nearestOccVolumeDistanceM(grid: RollingGrid, n: Float, e: Float, d: Float, nowMs: Long): Double {
    val half = grid.cfg.cell / 2f
    var best = Double.POSITIVE_INFINITY
    for ((key, _) in grid.occupancySnapshot(nowMs)) {
        val c = VoxelKeys.centerOf(grid.cfg, key)
        val gn = max(abs(c[0] - n) - half, 0f).toDouble()
        val ge = max(abs(c[1] - e) - half, 0f).toDouble()
        val gd = max(abs(c[2] - d) - half, 0f).toDouble()
        val dist = sqrt(gn * gn + ge * ge + gd * gd)
        if (dist < best) best = dist
    }
    return best
}
