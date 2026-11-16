package com.ryan.dronerelay.pilot.runner

import com.ryan.dronerelay.pilot.core.RouteObservation
import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.log.FpvlogWriter
import com.ryan.dronerelay.pilot.ports.CommandSink
import com.ryan.dronerelay.pilot.predict.LatencyPredictor
import com.ryan.dronerelay.pilot.route.RouteBehavior
import com.ryan.dronerelay.pilot.safety.SafetyAction
import com.ryan.dronerelay.pilot.safety.SafetyConfig
import com.ryan.dronerelay.pilot.safety.SafetyInput
import com.ryan.dronerelay.pilot.safety.SafetyLayer
import com.ryan.dronerelay.pilot.sim.SimCodec
import org.json.JSONObject
import java.io.BufferedOutputStream
import java.io.DataInputStream
import java.io.DataOutputStream
import java.net.Socket
import kotlin.math.cos
import kotlin.math.sin
import kotlin.system.exitProcess

/**
 * HEADLESS RUNNER (PILOT-CORE step 3): flies the waypoint pilot against a nav1_simlink
 * bridge exactly like the phone does — same wire framing ('T'/'V'/'C'), same enable ->
 * takeoff -> 20 Hz pilot loop -> land choreography — minus Android. Proven end-to-end
 * against the bridge's `--no-sim` synthetic drone.
 *
 * Usage: pilot-runner [--sim-host <host[:port]>] [--port 9930] [--lead 0.3] [--out runner.fpvlog.jsonl]
 *                    [--max-min 10] [--leg-speed 1.0] [--route "n,e[,up[,spd[,TYPE]]];..."]
 * Sim endpoint precedence: --sim-host > SIM_HOST env > ${SimpleArgs.DEFAULT_SIM_HOST}:${SimpleArgs.DEFAULT_SIM_PORT}
 * (the simvm bridge). --host is accepted as a deprecated alias for --sim-host.
 * Exit codes: 0 finished+landed · 1 takeoff/land/safety failure · 2 telemetry gap · 3 max-min cap.
 */

/** CommandSink over the SimLink socket — body-frame 'V' JSON, 'C' verbs (identical to the phone SimLink.kt). */
class SimSink(private val send: (Char, String) -> Boolean) : CommandSink {
    override fun sendVel(cmd: VelCmd): Boolean =
        send('V', """{"fwd":${cmd.fwd},"right":${cmd.right},"down":${cmd.down},"yaw":${cmd.yawRate}}""")
    override fun takeoff(done: (Boolean, String) -> Unit) {
        val ok = send('C', """{"cmd":"takeoff"}"""); done(ok, if (ok) "sent" else "send failed")
    }
    override fun land(done: (Boolean, String) -> Unit) {
        val ok = send('C', """{"cmd":"land"}"""); done(ok, if (ok) "sent" else "send failed")
    }
}

fun main(args: Array<String>) {
    val parsed = try { SimpleArgs.parse(args) } catch (e: IllegalArgumentException) {
        System.err.println("[runner] ${e.message}")
        usageAndExit()
    }
    if (parsed.containsKey("host") && !parsed.containsKey("sim-host"))
        System.err.println("[runner] WARN: --host is deprecated; use --sim-host <host[:port]> (or SIM_HOST env)")
    val sim = try { SimpleArgs.resolveSimEndpoint(parsed) } catch (e: IllegalArgumentException) {
        System.err.println("[runner] ${e.message}")
        usageAndExit()
    }
    val host = sim.host
    val port = sim.port
    val lead = SimpleArgs.float(parsed, "lead", 0.3f).coerceIn(0f, LatencyPredictor.MAX_LEAD_S)
    val outPath = SimpleArgs.str(parsed, "out", "runner.fpvlog.jsonl")
    val maxMin = SimpleArgs.float(parsed, "max-min", 10f)
    val legSpeed = SimpleArgs.float(parsed, "leg-speed", 1.0f)
    val legs = parsed["route"]?.let { parseRoute(it, legSpeed) } ?: defaultRoute(legSpeed)
    println("[runner] host=$host:$port lead=$lead out=$outPath max-min=$maxMin legs=${legs.size}")

    // ---- connect (tcpNoDelay, 5 attempts / 2 s apart, like the phone) ----
    var sock: Socket? = null
    for (i in 0 until 5) {
        try { sock = Socket(host, port).apply { tcpNoDelay = true }; break } catch (e: Exception) {
            println("[runner] connect ${i + 1}/5 failed: ${e.message}")
            if (i < 4) Thread.sleep(2_000)
        }
    }
    val s = sock ?: run { println("[runner] CONNECT_FAIL $host:$port"); printSummary(outPath, legs.size, 1); exitProcess(1) }
    val out = DataOutputStream(BufferedOutputStream(s.getOutputStream()))
    val inp = DataInputStream(s.getInputStream())
    val sendLock = Any()
    val send: (Char, String) -> Boolean = { type, json ->
        synchronized(sendLock) {
            try { out.write(SimCodec.frame(type, json.toByteArray())); out.flush(); true } catch (e: Exception) { false }
        }
    }
    val sink = SimSink(send)

    // ---- reader thread: 'T' -> Telemetry stamped with LOCAL receive time ----
    val latestRef = java.util.concurrent.atomic.AtomicReference<com.ryan.dronerelay.pilot.core.Telemetry?>(null)
    val readerLost = java.util.concurrent.atomic.AtomicBoolean(false)
    Thread {
        try {
            while (true) {
                val (type, payload) = SimCodec.readFrame(inp) ?: break
                if (type == 'T') latestRef.set(parseTelemetryJson(String(payload), System.currentTimeMillis()))
            }
        } catch (_: Exception) { }
        readerLost.set(true)
    }.apply { isDaemon = true; name = "sim-read" }.start()

    val t0wall = System.currentTimeMillis()
    fun fail(rc: Int, why: String, zeroFirst: Boolean = false) {
        println("[runner] FAIL: $why")
        if (zeroFirst) repeat(3) { sink.sendVel(VelCmd.ZERO); Thread.sleep(20) }
        sink.land { _, _ -> }
        printSummary(outPath, legs.size, rc)
        exitProcess(rc)
    }

    // enable (the bridge also auto-takes-off a beat after connect in dry mode; enable is the handshake either way)
    send('C', """{"cmd":"enable"}""")
    println("[runner] enable sent")

    // ---- wait for valid telemetry (bridge sends at ~5 Hz) ----
    while (latestRef.get()?.let { !robotOf(it, it.homeLat, it.homeLon).valid } ?: true) {
        if (System.currentTimeMillis() - t0wall > 15_000) fail(1, "no valid telemetry within 15 s")
        if (readerLost.get()) fail(1, "bridge socket closed before first telemetry")
        Thread.sleep(20)
    }
    val first = latestRef.get()!!
    val homeLat = if (first.homeSet) first.homeLat else first.lat
    val homeLon = if (first.homeSet) first.homeLon else first.lon
    println("[runner] telemetry ok (home ${"%.6f".format(homeLat)},${"%.6f".format(homeLon)} sats=${first.sats} batt=${first.batteryPct}%)")

    // ---- takeoff, wait flying && above 2 m (40 s cap) ----
    val sm = RunnerStateMachine(maxRunMs = (maxMin * 60_000).toLong())
    var writer: FpvlogWriter? = null   // t0 = first telemetry LOCAL time
    sink.takeoff { ok, m -> println("[runner] takeoff: ${if (ok) "sent" else "FAILED"} ($m)") }
    sm.beginTakeoff(System.currentTimeMillis())
    val t0ms = first.tMs

    // ---- 20 Hz pilot loop ----
    val arrivals = ArrayList<Pair<Int, Double>>()
    val route = RouteBehavior(legs) { line ->
        println("[pilot] $line")
        arrivalFromLog(line)?.let { arrivals.add(it) }
    }
    val safety = SafetyLayer(SafetyConfig())
    val predictor = LatencyPredictor(lead)
    var lastFrameMs = -1L
    var lastSendMs = 0L
    var lastCmd: VelCmd = VelCmd.ZERO   // last SAFETY-FILTERED command; re-sent if a tick runs long
    var lastRobotMs = -1L
    var pred = robotOf(first, homeLat, homeLon)
    val homeKnown = true   // bridge telemetry always carries homeSet/homeLat/homeLon

    while (true) {
        val tickStart = System.currentTimeMillis()
        val now = tickStart
        when (sm.tick(now)) {
            RunEvent.TELEM_GAP -> fail(2, "telemetry gap > ${sm.telemGapLimitMs} ms", zeroFirst = true)
            RunEvent.FLY_TIMEOUT -> fail(1, "not flying >2 m within ${sm.flyTimeoutMs / 1000} s")
            RunEvent.LAND_TIMEOUT -> fail(1, "still airborne ${sm.landTimeoutMs / 1000} s after land")
            RunEvent.MAX_TIME -> fail(3, "max-min cap ${maxMin} min reached")
            RunEvent.NONE -> Unit
        }
        val t = latestRef.get()
        if (t != null && t.tMs != lastFrameMs) {
            lastFrameMs = t.tMs
            val robot = robotOf(t, homeLat, homeLon)
            if (robot.valid) {
                val w = writer ?: FpvlogWriter(outPath, "headless step0 route", t0ms / 1000.0).also { writer = it }
                // NED pose; q = body heading rotation about the +down (z) axis: heading is
                // clockwise-positive and +z points DOWN in NED, so yaw_cw == +rotation about z:
                // q = [cos(yaw/2), 0, 0, sin(yaw/2)] — AirSim/DJI [w,x,y,z]; the bridge's own
                // quat_to_rpy reproduces exactly this heading (checked against its yaw output).
                val yawRad = Math.toRadians(t.yaw)
                val q = doubleArrayOf(cos(yawRad / 2.0), 0.0, 0.0, sin(yawRad / 2.0))
                val leg = if (!route.finished && route.waypointIndex < legs.size) legs[route.waypointIndex] else null
                val tgt = leg?.let { doubleArrayOf(it.n.toDouble(), it.e.toDouble(), -it.up.toDouble()) }
                val tag = "headless step0 route (no grid, no depth)" + if (lead > 0f) " (predicted ${lead}s lead)" else ""
                w.frame((t.tMs - t0ms) / 1000.0, doubleArrayOf(robot.north.toDouble(), robot.east.toDouble(), robot.down.toDouble()), q, tgt, tag)
            }
            sm.onTelemetry(t, now)
        }
        when (sm.state) {
            RunState.DONE -> {
                // landed: release control, close the log, report
                send('C', """{"cmd":"disable"}""")
                writer?.close()
                arrivals.forEach { (n, err) -> println("ARRIVED wp $n reached_err_m=%.2f".format(err)) }
                printSummary(outPath, legs.size, 0)
                exitProcess(0)
            }
            RunState.FLY -> {
                if (t == null) break   // reader lost; tick's gap watchdog will fire
                val robot = robotOf(t, homeLat, homeLon)
                if (robot.tMs != lastRobotMs) { pred = predictor.predict(robot); lastRobotMs = robot.tMs }
                val obs = RouteObservation(t.copy(altM = (-pred.down).toDouble()), now, pred.north, pred.east, pred.yawDeg)
                val cmd = route.step(obs)
                val res = safety.filter(cmd, SafetyInput(
                    now, now, t.tMs, (-robot.down), robot.north, robot.east, robot.yawDeg,
                    t.batteryPct, null, homeKnown))
                if (res.action != SafetyAction.NONE) {
                    println("[safety] ${res.action}: ${res.reasons}")
                    writer?.close()
                    fail(1, "safety action ${res.action}")
                }
                lastCmd = res.cmd
                // 10 Hz wire cadence (>=95 ms between sends; at a 50 ms tick the worst gap is
                // ~145 ms — never >200 ms, NS research 2026-11-16). A slow tick (>150 ms) simply
                // re-sends the latest cmd on the next pass: same gate, floor preserved.
                if (now - lastSendMs >= 95) { sink.sendVel(lastCmd); lastSendMs = now }
                if (route.finished && route.finishedLand) {
                    println("[runner] route finished (landing)")
                    sm.beginLand(now)
                    sink.land { _, m -> println("[runner] land: $m") }
                }
            }
            else -> Unit   // WAIT_TELEM (guard above) / WAIT_FLY / LANDING: just keep ticking
        }
        if (readerLost.get() && sm.state != RunState.LANDING) fail(2, "bridge socket closed")
        val work = System.currentTimeMillis() - tickStart
        Thread.sleep((50L - work).coerceAtLeast(1L))
    }
    fail(2, "link lost mid-flight")
}

private fun usageAndExit(): Nothing {
    System.err.println("usage: pilot-runner [--sim-host <host[:port]>] [--port 9930] [--lead 0.3] [--out f.jsonl] [--max-min 10] [--leg-speed 1.0] [--route ...]")
    System.err.println("       sim endpoint: --sim-host > SIM_HOST env > ${SimpleArgs.DEFAULT_SIM_HOST}:${SimpleArgs.DEFAULT_SIM_PORT} (--host is a deprecated alias)")
    exitProcess(64)
}

private fun printSummary(out: String, legs: Int, rc: Int) {
    println("STEP0_HEADLESS out=$out legs=$legs rc=$rc")
}
