package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.Telemetry

import org.json.JSONObject
import java.io.OutputStream
import java.net.ServerSocket
import java.net.Socket

/**
 * The PC control link: a WebSocket server on [PcContract.PC_PORT] (bound 0.0.0.0, e.g. the phone's Tailscale address)
 * that lets a PC fly the aircraft through the virtual stick. Exactly ONE active client — a second connection replaces the first.
 *
 * Commands are NED world velocities (AirSim convention), clamped by [PcContract], re-sent to the flight controller at
 * [PcContract.RESEND_HZ] Hz while engaged. If the PC goes quiet for [PcContract.WATCHDOG_MS] ms the stick is released;
 * still quiet [PcContract.LAND_AFTER_MS] after that and the aircraft auto-lands. Low battery while engaged -> release + land.
 *
 * Android-free except sockets + org.json (provided by Android, and by the org.json test artifact on the JVM).
 * Diag/recorder logging goes through the [onLog] callback so the app can route it where it likes.
 */
class PcLink(
    private val linkProvider: () -> FlightLink?,
    private val onLog: (String) -> Unit,
    /** Phone-side pilot (pilot.engaged): PC engage is refused while the Pilot has control. */
    private val isPilotEngaged: () -> Boolean = { false },
    private val port: Int = PcContract.PC_PORT
) {
    @Volatile var engaged = false; private set
    /** Is a WS client currently connected? (drives the "connected" field of every state message) */
    @Volatile var connected = false; private set
    @Volatile private var running = false
    private var serverSocket: ServerSocket? = null
    @Volatile private var client: Socket? = null
    @Volatile private var clientOut: OutputStream? = null
    private val sendLock = Any()
    @Volatile private var lastVel = NedVel(0f, 0f, 0f, 0f)
    private var lastLoggedVel: NedVel? = null
    @Volatile private var lastTele: Telemetry? = null
    private val wd = PcWatchdog { System.currentTimeMillis() }
    @Volatile private var pendingAutoLand = false
    @Volatile private var resendAlive = false

    // ---------------------------------------------------------------- lifecycle

    fun start() {
        if (running) return
        running = true
        Thread {
            try {
                serverSocket = ServerSocket(port)
                onLog("pc link listening on :$port")
                while (running) {
                    val s = try { serverSocket!!.accept() } catch (e: Exception) { break }
                    s.tcpNoDelay = true
                    admit(s)
                }
            } catch (e: Exception) { if (running) onLog("pc link server error: ${e.message}") }
        }.apply { isDaemon = true; name = "pc-accept" }.start()
        Thread {
            while (running) {
                try { watchdogStep() } catch (e: Throwable) { onLog("pc watchdog error: ${e.message}") }
                try { Thread.sleep(200) } catch (_: InterruptedException) { }
            }
        }.apply { isDaemon = true; name = "pc-watchdog" }.start()
    }

    fun stop() {
        running = false
        engaged = false; pendingAutoLand = false
        try { serverSocket?.close() } catch (_: Exception) { }
        try { client?.close() } catch (_: Exception) { }
        client = null; clientOut = null; connected = false
    }

    /** The FlightLink went away (disconnected / swapped): drop PC control without auto-landing. */
    fun notifyLinkGone() {
        if (engaged) { engaged = false; sendState("link gone: PC control released") }
        pendingAutoLand = false
        wd.setEngaged(false)
    }

    /** Phone-side STOP: release PC control immediately (no auto-land — the remote's sticks get the aircraft). */
    fun stopAll(reason: String) {
        val was = engaged
        engaged = false; pendingAutoLand = false
        wd.setEngaged(false)
        try { linkProvider()?.disableControl() } catch (_: Throwable) { }
        if (was) sendState(reason)
        onLog("pc stopAll: $reason")
    }

    // ---------------------------------------------------------------- client admission + handshake

    private fun admit(s: Socket) {
        Thread {
            try {
                if (!handshake(s)) { try { s.close() } catch (_: Exception) { }; onLog("pc connection closed: bad handshake"); return@Thread }
                // replace the previous client: tell it first, then hang up on it
                val old = client; val oldOut = clientOut
                client = s; clientOut = s.getOutputStream(); connected = true
                if (old != null && oldOut != null && old !== s) {
                    try { synchronized(sendLock) { oldOut.write(stateBytes("replaced", false)); oldOut.flush() } } catch (_: Exception) { }
                    try { old.close() } catch (_: Exception) { }
                }
                onLog("pc client connected from ${s.remoteSocketAddress}")
                sendState("connected")
                readLoop(s)
            } catch (e: Throwable) {
                try { s.close() } catch (_: Exception) { }
                if (client === s) clientGone(s)
            }
        }.apply { isDaemon = true; name = "pc-client" }.start()
    }

    /** Read the HTTP upgrade request byte-by-byte (no BufferedReader: it would swallow the first frame bytes), reply 101. */
    private fun handshake(s: Socket): Boolean {
        val inp = s.getInputStream()
        var key: String? = null
        while (true) {
            val sb = StringBuilder()
            var c = inp.read()
            if (c < 0) return false
            while (c != '\n'.code) {
                if (c != '\r'.code) sb.append(c.toChar())
                if (sb.length > 8192) return false
                c = inp.read(); if (c < 0) return false
            }
            val line = sb.toString()
            if (line.isEmpty()) break
            val i = line.indexOf(':')
            if (i > 0 && line.substring(0, i).trim().equals("Sec-WebSocket-Key", ignoreCase = true)) key = line.substring(i + 1).trim()
        }
        val k = key ?: return false
        val resp = "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n" +
            "Sec-WebSocket-Accept: ${WsCodec.acceptKey(k)}\r\n\r\n"
        s.getOutputStream().write(resp.toByteArray(Charsets.US_ASCII)); s.getOutputStream().flush()
        return true
    }

    private fun readLoop(s: Socket) {
        try {
            while (running && client === s) {
                val f = WsCodec.readFrame(s.getInputStream()) ?: break
                when (f) {
                    is WsCodec.WsFrame.Text -> handleMessage(f.text)
                    is WsCodec.WsFrame.Ping -> try { synchronized(sendLock) { s.getOutputStream().write(WsCodec.encodePong(f.payload)); s.getOutputStream().flush() } } catch (_: Exception) { }
                    is WsCodec.WsFrame.Pong -> { }
                    else -> break // Close or unsupported opcode
                }
            }
        } catch (_: Exception) { }
        if (client === s) clientGone(s)
    }

    // ---------------------------------------------------------------- inbound messages

    private fun handleMessage(raw: String) {
        wd.onMessage(System.currentTimeMillis())   // ANY message (even garbage) counts as "PC alive"
        val j = try { JSONObject(raw) } catch (e: Exception) { sendState("parse error ${e.message}"); return }
        when (j.optString("type")) {
            "vel" -> onVel(j)
            "engage" -> engage()
            "release" -> {
                engaged = false; pendingAutoLand = false; wd.setEngaged(false)
                linkProvider()?.disableControl()
                sendState("pc release")
            }
            "takeoff" -> { val l = linkProvider() ?: return sendState("takeoff refused: no link")
                l.takeoff { ok, m -> sendState(if (ok) "takeoff started" else "takeoff failed: $m") } }
            "land" -> { val l = linkProvider() ?: return sendState("land refused: no link")
                engaged = false; pendingAutoLand = false; wd.setEngaged(false)
                try { l.disableControl() } catch (_: Throwable) { }
                sendState("landing")
                l.land { ok, m -> sendState(if (ok) "land started" else "land failed: $m") } }
            "rth" -> { val l = linkProvider() ?: return sendState("rth refused: no link")
                engaged = false; pendingAutoLand = false; wd.setEngaged(false)
                try { l.disableControl() } catch (_: Throwable) { }
                sendState("return to home")
                l.goHome { ok, m -> sendState(if (ok) "return-to-home started" else "rth failed: $m") } }
            "cancel_rth" -> { val l = linkProvider() ?: return sendState("cancel_rth refused: no link")
                l.cancelGoHome { ok, m -> sendState(if (ok) "return-to-home cancelled" else "cancel_rth failed: $m") } }
            else -> sendState("unknown type: ${j.optString("type")}")
        }
    }

    private fun onVel(j: JSONObject) {
        val v = PcContract.clamp(NedVel(
            j.optDouble("vn", 0.0).toFloat(), j.optDouble("ve", 0.0).toFloat(),
            j.optDouble("vd", 0.0).toFloat(), j.optDouble("yaw_rate", 0.0).toFloat()))
        lastVel = v
        if (!engaged) { sendState("vel ignored: not engaged"); return }
        if (v != lastLoggedVel) {  // bench evidence of the axis mapping: log each DISTINCT command
            lastLoggedVel = v
            val f = PcContract.toDjiFields(v)
            onLog("vel vn=%.2f ve=%.2f vd=%.2f yaw=%.1f -> roll=%.2f pitch=%.2f yaw=%.1f throttle=%.2f"
                .format(v.vn, v.ve, v.vd, v.yawRate, f[0], f[1], f[2], f[3]))
        }
    }

    private fun engage() {
        val l = linkProvider() ?: return sendState("engage refused: no link")
        if (lastTele == null) return sendState("engage refused: no telemetry")
        if (isPilotEngaged()) return sendState("engage refused: phone pilot has control")
        l.enableControlGround { ok, m ->
            if (ok) {
                engaged = true; wd.setEngaged(true); pendingAutoLand = false
                onLog("pc link ENGAGED (ground-frame velocity virtual stick)")
                sendState("engaged"); startResend()
            } else sendState("engage failed: $m")
        }
    }

    // ---------------------------------------------------------------- outbound

    private fun stateBytes(reason: String, conn: Boolean): ByteArray =
        JSONObject().put("type", "state").put("connected", conn).put("reason", reason).toString().toByteArray(Charsets.UTF_8)

    private fun sendState(reason: String) {
        onLog("state: $reason (connected=$connected)")
        val out = clientOut ?: return
        try { synchronized(sendLock) { out.write(stateBytes(reason, connected)); out.flush() } } catch (_: Exception) { }
    }

    /** The ONLY other phone->PC message type: the contract telemetry frame. */
    private fun telemetryJson(t: Telemetry): String = JSONObject()
        .put("type", "telemetry").put("ts", t.tMs).put("mode", t.flightMode).put("vs_enabled", engaged)
        .put("lat", t.lat).put("lon", t.lon).put("alt", t.altM)
        .put("vx", t.velN).put("vy", t.velE).put("vz", t.velD)
        .put("roll", t.roll).put("pitch", t.pitch).put("yaw", t.yaw)
        .put("batt", t.batteryPct).put("gps_level", PcContract.gpsLevel(t.sats)).put("vision_pos", t.visionPos)
        .toString()

    private fun pushTelemetry() {
        if (!connected) return
        val t = lastTele ?: return
        val json = telemetryJson(t)
        val out = clientOut ?: return
        try { synchronized(sendLock) { out.write(WsCodec.encodeText(json)); out.flush() } } catch (_: Exception) { }
    }

    // ---------------------------------------------------------------- loops

    /** 20 Hz: re-send the last velocity (DJI needs a continuous virtual-stick stream) and re-push the freshest telemetry. */
    private fun startResend() {
        if (resendAlive) return
        resendAlive = true
        Thread {
            try {
                while (running && engaged) {
                    val l = linkProvider()
                    val v = lastVel
                    val ok = l != null && try { l.sendGroundVel(v.vn, v.ve, v.vd, v.yawRate) } catch (e: Exception) { false }
                    pushTelemetry()
                    if (!ok) { stopAll("link refused ground velocity"); break }
                    try { Thread.sleep(1000L / PcContract.RESEND_HZ) } catch (_: InterruptedException) { }
                }
            } finally { resendAlive = false }
        }.apply { isDaemon = true; name = "pc-resend" }.start()
    }

    /** Called from every telemetry callback AND a 200 ms watchdog thread. */
    fun onTelemetry(t: Telemetry) {
        lastTele = t
        if (connected) pushTelemetry()
        watchdogStep()
        if (engaged && t.batteryPct in 0..PcContract.LOW_BATT_PCT) {
            onLog("pc link: battery ${t.batteryPct}% <= ${PcContract.LOW_BATT_PCT}% -> release + land")
            stopAll("battery <${PcContract.LOW_BATT_PCT}% land")
            linkProvider()?.land { ok, m -> onLog("low-battery land: ${if (ok) "ok" else m}") }
        }
    }

    @Synchronized private fun watchdogStep() {
        when (wd.step(System.currentTimeMillis())) {
            PcEvent.RELEASE -> if (engaged) {
                engaged = false
                linkProvider()?.disableControl()
                pendingAutoLand = true
                sendState("watchdog: no PC message for ${PcContract.WATCHDOG_MS} ms -> released")
                sendState("auto-land in ${PcContract.LAND_AFTER_MS / 1000} s unless PC returns")
                onLog("pc watchdog RELEASE: control released, auto-land armed")
            }
            PcEvent.LAND -> if (pendingAutoLand) {
                pendingAutoLand = false
                wd.setEngaged(false)
                onLog("pc watchdog LAND: auto-landing after ${PcContract.LAND_AFTER_MS / 1000} s without PC")
                linkProvider()?.land { ok, m -> onLog("auto-land: ${if (ok) "ok" else m}") }
                sendState("auto-land after ${PcContract.LAND_AFTER_MS / 1000} s without PC")
            }
            PcEvent.NONE -> { }
        }
    }

    /** The client's socket closed or errored. If we were engaged: release now + arm the 10 s auto-land countdown. */
    private fun clientGone(s: Socket) {
        if (client !== s) return
        client = null; clientOut = null; connected = false
        onLog("pc client disconnected")
        if (wd.onClientGone(System.currentTimeMillis())) {
            engaged = false
            linkProvider()?.disableControl()
            pendingAutoLand = true
            sendState("pc disconnected")
            sendState("auto-land in ${PcContract.LAND_AFTER_MS / 1000} s unless PC returns")
            onLog("pc disconnect while engaged: released, auto-land armed")
        }
    }
}
