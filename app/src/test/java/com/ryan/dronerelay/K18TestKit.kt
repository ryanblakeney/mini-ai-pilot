package com.ryan.dronerelay

import java.io.File
import java.nio.FloatBuffer
import java.util.Optional

/**
 * K-18 test-local desktop-ONNX scorer (desktop onnxruntime 1.20.0 testImplementation dep). Reflection on
 * purpose — same reason as DesktopReidGate (ReplayHarness.kt): onnxruntime-android and desktop desktop
 * onnxruntime duplicate ai.onnxruntime classes on the test classpath, so a compile-time import is ambiguous.
 */
class DesktopOrt(bytes: ByteArray) {
    private val envObj: Any
    private val sessionObj: Any
    private val createTensorM: java.lang.reflect.Method
    private val runM: java.lang.reflect.Method
    private val getValueM: java.lang.reflect.Method
    val version: String

    init {
        val envCls = Class.forName("ai.onnxruntime.OrtEnvironment")
        envObj = envCls.getMethod("getEnvironment").invoke(null)
        sessionObj = envCls.getMethod("createSession", ByteArray::class.java).invoke(envObj, bytes)
        createTensorM = Class.forName("ai.onnxruntime.OnnxTensor")
            .getMethod("createTensor", envCls, FloatBuffer::class.java, LongArray::class.java)
        runM = sessionObj.javaClass.getMethod("run", Map::class.java)
        getValueM = Class.forName("ai.onnxruntime.OnnxValue").getMethod("getValue")
        version = try { envCls.getMethod("getVersion").invoke(null) as? String ?: "?" } catch (_: Throwable) { "?" }
    }

    /** x93 -> [1,3] physical action (input name "obs", output "action" — export_v2_onnx contract). */
    fun run(x93: FloatArray): FloatArray {
        val tensor = createTensorM.invoke(null, envObj, FloatBuffer.wrap(x93), longArrayOf(1, 93))
        val result = runM.invoke(sessionObj, mapOf("obs" to tensor))
        try {
            val opt = result.javaClass.getMethod("get", String::class.java).invoke(result, "action") as Optional<*>
            val ov = opt.orElse(null) ?: error("no 'action' output")
            val raw = getValueM.invoke(ov) as Array<FloatArray>
            return raw[0].copyOf()
        } finally {
            try { (result as AutoCloseable).close() } catch (_: Throwable) {}
            try { (tensor as AutoCloseable).close() } catch (_: Throwable) {}
        }
    }

    companion object {
        fun fromTestResource(name: String): DesktopOrt {
            val stream = DesktopOrt::class.java.classLoader!!.getResourceAsStream(name)
                ?: throw IllegalStateException("test resource missing: $name (gitignored?)")
            return DesktopOrt(stream.readBytes())
        }

        fun testResourceText(name: String): String {
            val stream = DesktopOrt::class.java.classLoader!!.getResourceAsStream(name)
                ?: throw IllegalStateException("test resource missing: $name (gitignored?)")
            return stream.bufferedReader().use { it.readText() }
        }

        fun sha256(b: ByteArray): String =
            java.security.MessageDigest.getInstance("SHA-256").digest(b).joinToString("") { "%02x".format(it) }
    }
}

/** A FlightLink that only records — the K-18 pilot integration test rig (no thread, no socket, no aircraft). */
class RecordingLink : FlightLink {
    override val name = "rec"
    override var status = "ok"
    override var onTelemetry: ((Telemetry) -> Unit)? = null
    override var onFrame: ((android.graphics.Bitmap) -> Unit)? = null
    override var onLog: ((String) -> Unit)? = null
    override var onSticks: ((Float, Float, Float, Float) -> Unit)? = null
    @Volatile var lastVel: VelCmd = VelCmd.ZERO
    val sent = java.util.concurrent.CopyOnWriteArrayList<VelCmd>()
    @Volatile var controlEnabled = false
    var gimbalWrites = 0; var lastGimbal = Float.NaN
    @Volatile var goHomeCalls = 0
    @Volatile var cancelGoHomeCalls = 0
    @Volatile var cancelOk = true
    @Volatile var cancelMsg = "ok"
    override fun connect() {}
    override fun disconnect() {}
    override fun enableControl(done: (Boolean, String) -> Unit) { controlEnabled = true; done(true, "ok") }
    override fun disableControl() { controlEnabled = false }
    override fun sendVel(cmd: VelCmd): Boolean { lastVel = cmd; sent.add(cmd); return true }
    override fun setGimbalPitch(deg: Float): Boolean { gimbalWrites++; lastGimbal = deg; return true }
    override fun takeoff(done: (Boolean, String) -> Unit) = done(true, "ok")
    override fun land(done: (Boolean, String) -> Unit) = done(true, "ok")
    override fun goHome(done: (Boolean, String) -> Unit) { goHomeCalls++; done(true, "ok") }
    override fun cancelGoHome(done: (Boolean, String) -> Unit) { cancelGoHomeCalls++; done(cancelOk, cancelMsg) }
}
