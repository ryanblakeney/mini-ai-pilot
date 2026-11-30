package com.ryan.dronerelay

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import org.json.JSONObject
import java.io.DataInputStream
import java.io.DataOutputStream
import java.net.Socket

/**
 * The SIMULATOR (Unreal / Project AirSim on the laptop) behind the same [FlightLink] interface, so the phone runs the exact same
 * flight program in sim as on the real aircraft. Wire protocol, one TCP connection to the laptop bridge (default port 9930):
 *   bridge -> phone: [type:1 byte]['T' telemetry JSON | 'F' JPEG frame][length:4 bytes big-endian][payload]
 *   phone  -> bridge: same framing, type 'V' = body-frame velocity JSON {"fwd":m/s,"right":m/s,"down":m/s,"yaw":deg/s} (same numbers the real link sends),
 *                     type 'C' = control JSON {"cmd":"enable|disable|takeoff|land|home|cancel_home"}
 * Commands here only ever reach the simulator.
 */
class SimLink(private val host: String, private val port: Int = 9930) : FlightLink {
    override val name = "Simulator"
    override var status = "not started"
    override var onTelemetry: ((Telemetry) -> Unit)? = null
    override var onFrame: ((Bitmap) -> Unit)? = null
    override var onLog: ((String) -> Unit)? = null
    override var onSticks: ((Float, Float, Float, Float) -> Unit)? = null
    @Volatile private var controlOn = false
    @Volatile private var flyingFlag = false   // set by takeoff()/land(): the sim payload may omit 'flying', and the default must not be forever-true
    @Volatile private var lastYaw = 0f   // latest telemetry heading, for NED->body conversion of PC commands
    @Volatile private var sock: Socket? = null
    @Volatile private var out: DataOutputStream? = null
    @Volatile private var run = false

    override fun connect() {
        if (run) return
        run = true
        Thread {
            while (run) {
                try {
                    status = "connecting to $host:$port"
                    val s = Socket(host, port); s.tcpNoDelay = true
                    // cancelled while the connect was still in flight (double-tap / link switch): close, never hold the
                    // bridge's single client slot with a dead link (2026-11-15: the live link queued behind it -> "not connected")
                    if (!run) { try { s.close() } catch (_: Exception) { }; break }
                    sock = s; out = DataOutputStream(s.getOutputStream())
                    status = "simulator connected"; onLog?.invoke("sim connected")
                    val inp = DataInputStream(s.getInputStream())
                    while (run) {
                        val type = inp.readUnsignedByte().toChar()
                        val len = inp.readInt()
                        if (len < 0 || len > 8_000_000) throw java.io.IOException("bad frame length $len")
                        val buf = ByteArray(len); inp.readFully(buf)
                        when (type) {
                            'T' -> parseTelemetry(String(buf))
                            'F' -> BitmapFactory.decodeByteArray(buf, 0, len)?.let { onFrame?.invoke(it) }
                        }
                    }
                } catch (e: Exception) {
                    status = "sim link lost: ${e.message}"
                    out = null
                    try { sock?.close() } catch (_: Exception) { }
                    if (run) Thread.sleep(2000)
                }
            }
            out = null; try { sock?.close() } catch (_: Exception) { }   // left the loop: always release the socket
        }.apply { isDaemon = true; name = "sim-link" }.start()
    }

    private fun parseTelemetry(js: String) {
        val j = JSONObject(js)
        lastYaw = j.optDouble("yaw", 0.0).toFloat()
        // The sim has no FC home; the bridge supplies homeSet/homeLat/homeLon in the telemetry JSON.
        onTelemetry?.invoke(Telemetry(
            System.currentTimeMillis(), "sim",   // RECEIVE time on the phone (like DjiLink): the bridge "t" is the laptop clock -> skew tripped "telemetry lost" (2026-11-15)
            j.optDouble("pitch"), j.optDouble("roll"), j.optDouble("yaw"),
            j.optDouble("lat"), j.optDouble("lon"), j.optDouble("alt"),
            j.optDouble("vn"), j.optDouble("ve"), j.optDouble("vd"),
            j.optInt("batt", 100), j.optDouble("gimbal"), j.optBoolean("flying", flyingFlag), j.optInt("sats", 12),
            homeLat = j.optDouble("homeLat", 0.0), homeLon = j.optDouble("homeLon", 0.0),
            homeSet = j.optBoolean("homeSet", false)))
    }

    /** Socket writes never run on the UI thread: Android throws NetworkOnMainThreadException there, and control()
     *  (enable/takeoff/land) is called from UI callbacks - it was silently reported as "not connected" (2026-11-15). */
    private val io = java.util.concurrent.Executors.newSingleThreadExecutor { r -> Thread(r, "sim-send").apply { isDaemon = true } }
    @Volatile private var sendErrLogged = false

    private fun send(type: Char, json: String): Boolean {
        val o = out ?: return false
        val write = {
            try { val b = json.toByteArray(); synchronized(o) { o.writeByte(type.code); o.writeInt(b.size); o.write(b); o.flush() }; true }
            catch (e: Exception) { if (!sendErrLogged) { sendErrLogged = true; onLog?.invoke("sim send failed: ${e.javaClass.simpleName} ${e.message ?: ""}") }; false }
        }
        if (android.os.Looper.myLooper() != android.os.Looper.getMainLooper()) return write()
        return try { io.submit(java.util.concurrent.Callable { write() }).get(1500, java.util.concurrent.TimeUnit.MILLISECONDS) }
               catch (e: Exception) { onLog?.invoke("sim send timed out/failed: ${e.javaClass.simpleName}"); false }
    }
    private fun control(cmd: String, done: (Boolean, String) -> Unit) { val ok = send('C', "{\"cmd\":\"$cmd\"}"); onLog?.invoke("sim $cmd: ${if (ok) "sent" else if (out == null) "not connected" else "send failed"}"); done(ok, if (ok) "ok" else "sim not connected") }
    override fun enableControl(done: (Boolean, String) -> Unit) { control("enable") { ok, m -> controlOn = ok; done(ok, m) } }
    override fun disableControl() { controlOn = false; send('V', "{\"fwd\":0,\"right\":0,\"down\":0,\"yaw\":0}"); control("disable") { _, _ -> } }
    override fun sendVel(cmd: VelCmd): Boolean = controlOn && send('V', "{\"fwd\":${cmd.fwd},\"right\":${cmd.right},\"down\":${cmd.down},\"yaw\":${cmd.yawRate}}")
    /** PC link path: the sim world is NED, the bridge message is body-frame, so rotate by the current heading. */
    override fun sendGroundVel(vn: Float, ve: Float, vd: Float, yawRate: Float): Boolean {
        val (f, r, d) = Geo.nedToBody(vn, ve, vd, lastYaw)
        return sendVel(VelCmd(f, r, d, yawRate))
    }
    /** K-18: the sim has no gimbal actuator — echo the requested pitch into the link log (no-op for the bridge). */
    override fun setGimbalPitch(deg: Float): Boolean {
        val d = deg.coerceIn(-90f, 0f)
        if (d != lastGimbalEchoDeg) { lastGimbalEchoDeg = d; onLog?.invoke("sim gimbal echo: %.0f deg".format(d)) }
        return true
    }
    @Volatile private var lastGimbalEchoDeg = Float.NaN

    override fun takeoff(done: (Boolean, String) -> Unit) = control("takeoff") { ok, m -> if (ok) flyingFlag = true; done(ok, m) }
    override fun land(done: (Boolean, String) -> Unit) = control("land") { ok, m -> if (ok) flyingFlag = false; done(ok, m) }
    override fun goHome(done: (Boolean, String) -> Unit) = control("home", done)
    override fun cancelGoHome(done: (Boolean, String) -> Unit) = control("cancel_home", done)

    override fun disconnect() { run = false; out = null; try { sock?.close() } catch (_: Exception) { } }
    /** True while this link is trying to connect or is connected to [h] (MainActivity ignores a repeat tap). */
    fun isActiveFor(h: String): Boolean = run && h == host
}
