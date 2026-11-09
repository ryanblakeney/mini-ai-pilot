package com.ryan.dronerelay

import android.Manifest
import android.graphics.SurfaceTexture
import android.os.Bundle
import android.view.TextureView
import android.view.View
import android.widget.*
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import java.text.SimpleDateFormat
import java.util.*

/** Milestone 1: register the SDK, show connection, telemetry, video activity; read-only. Also runs against the simulator. */
class MainActivity : AppCompatActivity() {
    private lateinit var statusTv: TextView
    private lateinit var telemTv: TextView
    private lateinit var logTv: TextView
    private lateinit var tex: TextureView
    private lateinit var simHost: EditText
    private lateinit var simImg: ImageView
    private var link: FlightLink? = null
    private var dji: DjiLink? = null
    private val server = TelemetryServer()
    private val logLines = ArrayDeque<String>()
    private var lastUi = 0L

    override fun onCreate(b: Bundle?) {
        super.onCreate(b)
        ActivityCompat.requestPermissions(this, arrayOf(
            Manifest.permission.ACCESS_FINE_LOCATION, Manifest.permission.ACCESS_COARSE_LOCATION), 1)
        val root = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(24, 48, 24, 24) }
        statusTv = TextView(this).apply { textSize = 18f; text = "Drone Relay 0.1 (read-only)" }
        root.addView(statusTv)
        val row = LinearLayout(this)
        simHost = EditText(this).apply { hint = "laptop IP for sim mode"; layoutParams = LinearLayout.LayoutParams(0, -2, 1f) }
        row.addView(simHost)
        row.addView(Button(this).apply { text = "Aircraft"; setOnClickListener { start(false) } })
        row.addView(Button(this).apply { text = "Simulator"; setOnClickListener { start(true) } })
        root.addView(row)
        telemTv = TextView(this).apply { textSize = 14f; typeface = android.graphics.Typeface.MONOSPACE }
        root.addView(telemTv)
        tex = TextureView(this)
        root.addView(tex, LinearLayout.LayoutParams(-1, 0, 1f))
        simImg = ImageView(this).apply { visibility = View.GONE }
        root.addView(simImg, LinearLayout.LayoutParams(-1, 0, 1f))
        logTv = TextView(this).apply { textSize = 11f }
        root.addView(ScrollView(this).apply { addView(logTv) }, LinearLayout.LayoutParams(-1, 260))
        setContentView(root)
        server.start()
        Diag.d("ui", "MainActivity created")
    }

    private fun start(sim: Boolean) {
        Diag.d("ui", "tapped " + (if (sim) "Simulator" else "Aircraft"))
        try { startInner(sim) } catch (e: Throwable) { Diag.d("ui", "start FAILED: " + android.util.Log.getStackTraceString(e)); log("start failed: " + e) }
    }

    private fun startInner(sim: Boolean) {
        link?.disconnect()
        val l: FlightLink = if (sim) {
            tex.visibility = View.GONE; simImg.visibility = View.VISIBLE
            SimLink(simHost.text.toString().trim().ifEmpty { "192.168.0.2" })
        } else {
            tex.visibility = View.VISIBLE; simImg.visibility = View.GONE
            DjiLink(applicationContext).also { d ->
                dji = d
                if (tex.isAvailable) d.setPreviewSurface(tex.surfaceTexture!!, tex.width, tex.height)
                tex.surfaceTextureListener = object : TextureView.SurfaceTextureListener {
                    override fun onSurfaceTextureAvailable(st: SurfaceTexture, w: Int, h: Int) { d.setPreviewSurface(st, w, h) }
                    override fun onSurfaceTextureSizeChanged(st: SurfaceTexture, w: Int, h: Int) {}
                    override fun onSurfaceTextureDestroyed(st: SurfaceTexture) = true
                    override fun onSurfaceTextureUpdated(st: SurfaceTexture) {}
                }
            }
        }
        l.onLog = { s -> Diag.d("link", s); runOnUiThread { log(s) } }
        l.onTelemetry = { t ->
            server.publish(t)
            val now = System.currentTimeMillis()
            if (now - lastUi > 200) {
                lastUi = now
                runOnUiThread {
                    statusTv.text = "${l.name}: ${l.status}"
                    telemTv.text = String.format(Locale.US,
                        "pitch %.1f roll %.1f yaw %.1f\nalt %.1f m  vN %.1f vE %.1f vD %.1f\nbatt %d%%  gimbal %.1f  sats %d  flying %s%s",
                        t.pitch, t.roll, t.yaw, t.altM, t.velN, t.velE, t.velD, t.batteryPct, t.gimbalPitch, t.sats, t.flying,
                        dji?.let { "\nvideo packets ${it.videoPackets}  ${it.videoBytes / 1024} KB" } ?: "")
                }
            }
        }
        l.onFrame = { bmp -> runOnUiThread { simImg.setImageBitmap(bmp) } }
        link = l
        statusTv.text = "${l.name}: starting"
        l.connect()
        // status text also refreshes on a timer so a missing aircraft is visible
        statusTv.postDelayed(object : Runnable { override fun run() {
            if (link === l) { statusTv.text = "${l.name}: ${l.status}"; statusTv.postDelayed(this, 1000) } } }, 1000)
    }

    private fun log(s: String) {
        logLines.addFirst("${SimpleDateFormat("HH:mm:ss", Locale.US).format(Date())} $s")
        while (logLines.size > 40) logLines.removeLast()
        logTv.text = logLines.joinToString("\n")
    }

    override fun onDestroy() { super.onDestroy(); link?.disconnect(); server.stop() }
}
