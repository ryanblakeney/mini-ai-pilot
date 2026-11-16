package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.Telemetry

import java.io.OutputStream
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.CopyOnWriteArrayList

/** READ-ONLY JSON-lines telemetry server (default port 9920) so the laptop can log what the phone sees. Never accepts commands. */
class TelemetryServer(private val port: Int = 9920) {
    private val clients = CopyOnWriteArrayList<OutputStream>()
    @Volatile private var running = false
    private var server: ServerSocket? = null

    fun start() {
        if (running) return
        running = true
        Thread {
            try {
                server = ServerSocket(port)
                while (running) {
                    val s: Socket = server!!.accept()
                    s.tcpNoDelay = true
                    clients.add(s.getOutputStream())
                }
            } catch (_: Exception) { }
        }.apply { isDaemon = true; name = "telemetry-accept" }.start()
    }

    fun publish(t: Telemetry) {
        if (clients.isEmpty()) return
        val line = ("{\"t\":${t.tMs},\"src\":\"${t.source}\",\"pitch\":${t.pitch},\"roll\":${t.roll},\"yaw\":${t.yaw}," +
            "\"lat\":${t.lat},\"lon\":${t.lon},\"alt\":${t.altM},\"vn\":${t.velN},\"ve\":${t.velE},\"vd\":${t.velD}," +
            "\"batt\":${t.batteryPct},\"gimbal\":${t.gimbalPitch},\"flying\":${t.flying},\"sats\":${t.sats}}\n").toByteArray()
        for (c in clients) {
            try { c.write(line); c.flush() } catch (_: Exception) { clients.remove(c) }
        }
    }

    fun stop() { running = false; try { server?.close() } catch (_: Exception) { } ; clients.clear() }
}
