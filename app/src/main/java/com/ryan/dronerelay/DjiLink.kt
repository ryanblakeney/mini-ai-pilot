package com.ryan.dronerelay

import android.content.Context
import android.graphics.Bitmap
import android.graphics.SurfaceTexture
import android.os.Handler
import android.os.Looper
import dji.common.error.DJIError
import dji.common.error.DJISDKError
import dji.common.flightcontroller.FlightControllerState
import dji.sdk.base.BaseComponent
import dji.sdk.base.BaseProduct
import dji.sdk.codec.DJICodecManager
import dji.sdk.products.Aircraft
import dji.sdk.sdkmanager.DJISDKInitEvent
import dji.sdk.sdkmanager.DJISDKManager
import dji.sdk.camera.VideoFeeder

/**
 * The REAL aircraft through the official DJI Mobile SDK v4.
 * This build is READ-ONLY: [sendStick] always refuses. Virtual stick is added later, only with the owner's explicit OK, props off.
 */
class DjiLink(private val ctx: Context) : FlightLink {
    override val name = "DJI aircraft"
    override var status = "not started"
    override var onTelemetry: ((Telemetry) -> Unit)? = null
    override var onFrame: ((Bitmap) -> Unit)? = null
    override var onLog: ((String) -> Unit)? = null

    private val main = Handler(Looper.getMainLooper())
    private var codec: DJICodecManager? = null
    @Volatile private var pitch = 0.0; @Volatile private var roll = 0.0; @Volatile private var yaw = 0.0
    @Volatile private var lat = 0.0; @Volatile private var lon = 0.0; @Volatile private var alt = 0.0
    @Volatile private var vn = 0.0; @Volatile private var ve = 0.0; @Volatile private var vd = 0.0
    @Volatile private var batt = -1; @Volatile private var gimbal = 0.0
    @Volatile private var flying = false; @Volatile private var sats = 0
    /** Raw video packets counted per second, for the on-screen "video alive" readout. */
    @Volatile var videoBytes = 0L
    @Volatile var videoPackets = 0L
    private var started = false

    private fun log(s: String) { onLog?.invoke(s) }

    override fun connect() {
        if (started) return
        started = true
        status = "registering SDK"
        log("registerApp starting")
        Thread {
          try {
            DJISDKManager.getInstance().registerApp(ctx, object : DJISDKManager.SDKManagerCallback {
                override fun onRegister(e: DJIError?) {
                    if (e == DJISDKError.REGISTRATION_SUCCESS) {
                        status = "SDK registered, waiting for the aircraft"
                        log("registration OK")
                        DJISDKManager.getInstance().startConnectionToProduct()
                    } else {
                        status = "registration FAILED: ${e?.description}"
                        log("registration failed: ${e?.description}")
                    }
                }
                override fun onProductDisconnect() { status = "aircraft disconnected"; log("product disconnected") }
                override fun onProductConnect(p: BaseProduct?) { log("product connected: ${p?.model}"); attach(p) }
                override fun onProductChanged(p: BaseProduct?) { log("product changed: ${p?.model}"); attach(p) }
                override fun onComponentChange(k: BaseProduct.ComponentKey?, o: BaseComponent?, n: BaseComponent?) {
                    log("component ${k}: ${if (n != null) "connected" else "gone"}")
                    attach(DJISDKManager.getInstance().product)
                }
                override fun onInitProcess(e: DJISDKInitEvent?, total: Int) { log("init ${e} $total") }
                override fun onDatabaseDownloadProgress(cur: Long, total: Long) { }
            })
          } catch (e: Throwable) { status = "SDK error: ${e.javaClass.simpleName}"; log("registerApp threw: " + android.util.Log.getStackTraceString(e)) }
        }.start()
    }

    private fun attach(p: BaseProduct?) {
        if (p == null) return
        status = "aircraft connected: ${p.model}"
        try {
            (p as? Aircraft)?.flightController?.setStateCallback { s: FlightControllerState ->
                pitch = s.attitude.pitch; roll = s.attitude.roll; yaw = s.attitude.yaw
                val l = s.aircraftLocation
                lat = l.latitude; lon = l.longitude; alt = l.altitude.toDouble()
                vn = s.velocityX.toDouble(); ve = s.velocityY.toDouble(); vd = s.velocityZ.toDouble()
                flying = s.isFlying; sats = s.satelliteCount
                emit()
            }
            p.battery?.setStateCallback { b -> batt = b.chargeRemainingInPercent }
            p.gimbal?.setStateCallback { g -> gimbal = g.attitudeInDegrees.pitch.toDouble() }
            VideoFeeder.getInstance()?.primaryVideoFeed?.addVideoDataListener { buf, size ->
                videoPackets++; videoBytes += size
                codec?.sendDataToDecoder(buf, size)
            }
        } catch (e: Exception) { log("attach error: ${e.javaClass.simpleName}: ${e.message}") }
    }

    /** Give the SDK decoder a surface to draw the live video on (preview only; frame extraction for the AI is a later card). */
    fun setPreviewSurface(st: SurfaceTexture, w: Int, h: Int) {
        codec = DJICodecManager(ctx, st, w, h)
    }

    private fun emit() {
        onTelemetry?.invoke(Telemetry(System.currentTimeMillis(), "dji", pitch, roll, yaw, lat, lon, alt, vn, ve, vd, batt, gimbal, flying, sats))
    }

    override fun disconnect() { codec?.cleanSurface(); codec = null; started = false }

    /** Refused on purpose in this build. */
    override fun sendStick(cmd: StickCmd): Boolean = false
}
