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
import dji.common.flightcontroller.virtualstick.FlightControlData
import dji.common.flightcontroller.virtualstick.FlightCoordinateSystem
import dji.common.flightcontroller.virtualstick.RollPitchControlMode
import dji.common.flightcontroller.virtualstick.VerticalControlMode
import dji.common.flightcontroller.virtualstick.YawControlMode
import dji.common.util.CommonCallbacks
import dji.common.flightcontroller.simulator.InitializationData
import dji.common.model.LocationCoordinate2D
import dji.common.gimbal.Rotation
import dji.common.gimbal.RotationMode
import dji.sdk.flightcontroller.FlightController
import android.media.MediaFormat
import java.nio.ByteBuffer

/**
 * The REAL aircraft through the official DJI Mobile SDK v4.
 * Flight commands only go out after the pilot supervisor calls [enableControl] (explicit ARM by the owner) and always pass the safety layer first.
 * [disableControl] returns the aircraft to the remote's sticks.
 */
class DjiLink(private val ctx: Context) : FlightLink {
    override val name = "DJI aircraft"
    override var status = "not started"
    override var onTelemetry: ((Telemetry) -> Unit)? = null
    override var onFrame: ((Bitmap) -> Unit)? = null
    override var onLog: ((String) -> Unit)? = null
    override var onSticks: ((Float, Float, Float, Float) -> Unit)? = null
    /** Raw decoder frames (YUV) for the vision models. */
    var onYuv: ((MediaFormat?, ByteBuffer, Int, Int) -> Unit)? = null
    @Volatile private var homeLat = 0.0; @Volatile private var homeLon = 0.0; @Volatile private var homeSet = false
    @Volatile private var goingHome = false; @Volatile private var fmode = ""; @Volatile private var motors = false
    private var controlOn = false
    @Volatile private var groundMode = false   // which roll/pitch coordinate system the virtual stick is currently set to
    /** Props-off bench gate: virtual-stick sends are refused unless the FC-internal simulator is confirmed running (dev-only, fail closed). */
    val simGate = SimGate()
    /** NS-N0 field build: REAL-flight gate. DISARMED at every start. Opens only the PILOT's virtual-stick path (not the PC link, not take-off). */
    val realGate = RealFlightGate()
    /** Fired (any thread) when the real gate closes on its own: reason text for the HUD / log; the app also releases the stick. */
    var onRealDisarm: ((String) -> Unit)? = null
    @Volatile private var lastTelemMs = 0L
    @Volatile private var lastDisarmNotified = ""
    /** Dev bench observability: start / start-fail / stop of the FC simulator, with SDK latency. */
    var onSimEvent: ((kind: String, latencyMs: Long, detail: String) -> Unit)? = null
    @Volatile private var stickRefusalLogged = false   // edge-trigger the refusal log so a 20 Hz loop cannot spam it

    private val main = Handler(Looper.getMainLooper())
    private var codec: DJICodecManager? = null
    @Volatile private var pitch = 0.0; @Volatile private var roll = 0.0; @Volatile private var yaw = 0.0
    @Volatile private var lat = 0.0; @Volatile private var lon = 0.0; @Volatile private var alt = 0.0
    @Volatile private var vn = 0.0; @Volatile private var ve = 0.0; @Volatile private var vd = 0.0
    @Volatile private var batt = -1; @Volatile private var gimbal = 0.0
    @Volatile private var flying = false; @Volatile private var sats = 0
    @Volatile private var usM = Double.NaN; @Volatile private var usUsed = false      // INT-1: ultrasonic height + 'being used' flag
    // 0.15.2 PRE-FLIGHT: everything DJI Fly checks that MSDK 4.18 exposes (display + blockers only)
    @Volatile private var gpsLevel = -1; @Volatile private var battTempC = Float.NaN; @Volatile private var gimbalSeen = false
    @Volatile private var compassErr: Boolean? = null; @Volatile private var compassCal = false; @Volatile var compassCalState = ""
    @Volatile private var imuPre: Boolean? = null
    @Volatile private var diags: List<Preflight.Diag> = emptyList(); @Volatile private var diagsSeen = false
    /** Fired on every compass calibration state change (HORIZONTAL / VERTICAL / SUCCESSFUL / FAILED / NOT_CALIBRATING). */
    var onCompassCal: ((String) -> Unit)? = null
    /** Fired when DJI's health list changes (the recorder logs it). */
    var onDiagnostics: ((List<Preflight.Diag>) -> Unit)? = null
    @Volatile private var vp = false                                                   // 0.15.0-scale: vision-positioning in use (FC state)
    /** Raw video packets counted per second, for the on-screen "video alive" readout. */
    @Volatile var videoBytes = 0L
    private val videoListener = VideoFeeder.VideoDataListener { buf, size ->
        videoPackets++; videoBytes += size
        codec?.sendDataToDecoder(buf, size)
    }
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
                lastState = s
                pitch = s.attitude.pitch; roll = s.attitude.roll; yaw = s.attitude.yaw
                val l = s.aircraftLocation
                lat = l.latitude; lon = l.longitude; alt = l.altitude.toDouble()
                vn = s.velocityX.toDouble(); ve = s.velocityY.toDouble(); vd = s.velocityZ.toDouble()
                flying = s.isFlying; sats = s.satelliteCount
                homeSet = s.isHomeLocationSet; s.homeLocation?.let { homeLat = it.latitude; homeLon = it.longitude }
                goingHome = s.isGoingHome; fmode = s.flightModeString ?: ""; motors = s.areMotorsOn()
                runCatching { usUsed = s.isUltrasonicBeingUsed; usM = if (usUsed) s.ultrasonicHeightInMeters.toDouble() else Double.NaN }.onFailure { usUsed = false; usM = Double.NaN }
                // 0.15.0-scale: vision-positioning flag for the SCALE frame lines (v2 field vp). MSDK 4.18 exposes exactly
                // this one getter on FlightControllerState (no vision-position source/quality details), same fail-closed pattern.
                runCatching { vp = s.isVisionPositioningSensorBeingUsed }.onFailure { vp = false }
                // 0.15.2 PRE-FLIGHT readings (each fail-closed to "unknown")
                runCatching { gpsLevel = s.gpsSignalLevel?.name?.removePrefix("LEVEL_")?.toIntOrNull() ?: -1 }.onFailure { gpsLevel = -1 }
                runCatching { imuPre = s.isIMUPreheating }.onFailure { imuPre = null }
                runCatching { fc()?.compass?.let { c -> compassErr = c.hasError(); compassCal = c.isCalibrating } }
                emit()
            }
            try { (p as? Aircraft)?.remoteController?.setHardwareStateCallback { hs ->
                val l = hs.leftStick; val r = hs.rightStick
                if (l != null && r != null) onSticks?.invoke(l.horizontalPosition / 660f, l.verticalPosition / 660f, r.horizontalPosition / 660f, r.verticalPosition / 660f)
            } } catch (e: Throwable) { log("remote stick callback unavailable: ${e.message}") }
            p.battery?.setStateCallback { b -> batt = b.chargeRemainingInPercent; runCatching { battTempC = b.temperature } }
            p.gimbal?.setStateCallback { g -> gimbal = g.attitudeInDegrees.pitch.toDouble(); gimbalSeen = true }
            // 0.15.2 PRE-FLIGHT: DJI's own health messages (what DJI Fly shows) + compass calibration progress
            runCatching { p.setDiagnosticsInformationCallback { list ->
                val d = (list ?: emptyList()).map { x -> Preflight.Diag(x.code, x.type?.name ?: "", x.reason ?: "", x.solution ?: "") }
                val changed = d != diags; diags = d; diagsSeen = true
                if (changed) onDiagnostics?.invoke(d)
            } }.onFailure { log("diagnostics callback unavailable: ${it.message}") }
            runCatching { (p as? Aircraft)?.flightController?.compass?.setCalibrationStateCallback { st ->
                val n = st?.name ?: ""
                if (n != compassCalState) { compassCalState = n; onCompassCal?.invoke(n) }   // 0.15.4: the SDK repeats the state ~10 Hz; forward changes only
            } }.onFailure { log("compass calibration callback unavailable: ${it.message}") }
            // attach() runs on EVERY component change (6-7 times per connect). The listener must be ONE object, removed before it
            // is added, or each video packet is counted and sent to the decoder once per copy (review 2026-11-13).
            VideoFeeder.getInstance()?.primaryVideoFeed?.let { feed ->
                runCatching { feed.removeVideoDataListener(videoListener) }
                feed.addVideoDataListener(videoListener)
            }
        } catch (e: Exception) { log("attach error: ${e.javaClass.simpleName}: ${e.message}") }
    }

    private var offscreen: SurfaceTexture? = null
    /** 0.13.19-field: decode into an offscreen SurfaceTexture (no view) so the YUV callback keeps feeding recording + vision with the
     *  app in the background. Replaced again by [setPreviewSurface] when the preview comes back. */
    fun useOffscreenSurface(w: Int = 1280, h: Int = 720) {
        runCatching {
            val st = SurfaceTexture(false).apply { setDefaultBufferSize(w, h) }
            setPreviewSurface(st, w, h)
            offscreen = st
            log("video decoder moved offscreen (app in background): recording + vision continue")
        }.onFailure { log("offscreen decoder failed: ${it.javaClass.simpleName}: ${it.message}") }
    }

    /** Give the SDK decoder a surface to draw the live video on (preview only; frame extraction for the AI is a later card). */
    fun setPreviewSurface(st: SurfaceTexture, w: Int, h: Int) {
        codec?.let { old -> runCatching { old.cleanSurface() }; runCatching { old.destroyCodec() } }   // never leave a second decoder running
        offscreen?.let { o -> if (o !== st) { runCatching { o.release() }; offscreen = null } }
        codec = DJICodecManager(ctx, st, w, h).also { cm ->
            cm.enabledYuvData(true)
            cm.setYuvDataCallback { fmt, buf, size, fw, fh -> onYuv?.invoke(fmt, buf, fw, fh) }
        }
    }

    private fun emit() {
        lastTelemMs = System.currentTimeMillis()
        onTelemetry?.invoke(Telemetry(System.currentTimeMillis(), "dji", pitch, roll, yaw, lat, lon, alt, vn, ve, vd, batt, gimbal, flying, sats,
            homeLat, homeLon, homeSet, goingHome, fmode, motors, ultrasonicM = usM, ultrasonicUsed = usUsed, visionPos = vp))
    }

    override fun disconnect() { codec?.cleanSurface(); codec = null; started = false }

    @Volatile private var lastState: FlightControllerState? = null

    /** Freshest aircraft facts for the real-flight gate (fail closed: anything unknown reads as unsafe). */
    fun realInputs(now: Long = System.currentTimeMillis()): RealInputs = RealInputs(
        nowMs = now, telemMs = lastTelemMs, linkUp = fc() != null && lastState != null, sats = sats, homeSet = homeSet, batteryPct = batt,
        altM = alt, lat = lat, lon = lon, flying = flying, simConfirmed = simGate.simConfirmed, controlOn = controlOn,
        homeLat = homeLat, homeLon = homeLon)

    /** 0.15.6: aircraft linked but no video bytes: re-register the video listener and rebuild the decoder on the current surface. */
    fun reattachVideo(st: SurfaceTexture?, w: Int, h: Int) {
        runCatching {
            VideoFeeder.getInstance()?.primaryVideoFeed?.let { feed -> runCatching { feed.removeVideoDataListener(videoListener) }; feed.addVideoDataListener(videoListener) }
            if (st != null && w > 0 && h > 0) setPreviewSurface(st, w, h) else useOffscreenSurface()
            log("video re-attached")
        }.onFailure { log("video re-attach failed: ${it.javaClass.simpleName}: ${it.message}") }
    }

    /** 0.15.2: the PRE-FLIGHT snapshot (all readings at one instant). */
    fun preflightInputs(now: Long = System.currentTimeMillis()): Preflight.PfInputs {
        val up = fc() != null && lastState != null && lastTelemMs > 0 && now - lastTelemMs < 3000
        return Preflight.PfInputs(linkUp = up, sats = if (lastState != null) sats else -1, gpsLevel = gpsLevel, homeSet = homeSet,
            batteryPct = batt, batteryTempC = battTempC, compassError = compassErr, compassCalibrating = compassCal, calState = compassCalState,
            imuPreheating = imuPre, gimbalPitch = if (gimbalSeen) gimbal else Double.NaN, diags = diags, diagsSeen = diagsSeen)
    }
    fun isFlying() = flying
    fun motorsOn() = motors

    /** 0.15.2: start the compass calibration (GROUND ONLY, motors off - the caller checks [Preflight.calibrationBlockers] too).
     *  Not a flight command: the aircraft never moves; Ryan turns it by hand while the state callback walks him through it. */
    fun startCompassCalibration(done: (Boolean, String) -> Unit) {
        if (flying || motors) return done(false, "refused: aircraft flying or motors on")
        val c = fc()?.compass ?: return done(false, "not linked")
        try { c.startCalibration { e -> done(e == null, e?.description ?: "started") } } catch (t: Throwable) { done(false, "${t.javaClass.simpleName}: ${t.message}") }
    }
    fun stopCompassCalibration(done: (Boolean, String) -> Unit) {
        val c = fc()?.compass ?: return done(false, "not linked")
        try { c.stopCalibration { e -> done(e == null, e?.description ?: "stopped") } } catch (t: Throwable) { done(false, "${t.javaClass.simpleName}: ${t.message}") }
    }

    /** Run the gate's disarm checks now; on a violation the gate is already closed, the reason is logged once and handed to the app. */
    fun realGuard(): Boolean {
        val g = realGate
        if (!g.armed) return false
        val why = try { g.check(realInputs()) } catch (t: Throwable) { g.disarm("internal error ${t.javaClass.simpleName}"); "internal error" }
        if (why != null) notifyRealDisarm(why)
        return g.armed
    }

    private fun notifyRealDisarm(why: String) {
        if (why == lastDisarmNotified) return
        lastDisarmNotified = why
        log("REAL FLIGHT DISARMED: $why")
        onRealDisarm?.invoke(why)
    }

    /** One line of everything DJI says can block a take-off ("Undefined Error" = abnormal aircraft status per DJI). */
    fun stateSummary(): String = runCatching {
        val s = lastState ?: return "no flight-controller state yet"
        val c = fc()?.compass
        "motors=${s.areMotorsOn()} flying=${s.isFlying} mode=${s.flightModeString} gps=${s.gpsSignalLevel} sats=${s.satelliteCount} " +
            "home=${s.isHomeLocationSet} imuWarming=${s.isIMUPreheating} compassErr=${c?.hasError()} compassCal=${c?.isCalibrating} " +
            "lowBatt=${s.isLowerThanBatteryWarningThreshold} seriousLowBatt=${s.isLowerThanSeriousBatteryWarningThreshold} " +
            "visionPos=${s.isVisionPositioningSensorBeingUsed} ultrasonicErr=${s.doesUltrasonicHaveError()} wind=${s.flightWindWarning} sim=${simGate.simConfirmed}"
    }.getOrElse { "state summary failed: $it" }

    private fun fc(): FlightController? = (DJISDKManager.getInstance().product as? Aircraft)?.flightController
    private fun cb(what: String, done: (Boolean, String) -> Unit) = object : CommonCallbacks.CompletionCallback<DJIError> {
        override fun onResult(e: DJIError?) { val ok = e == null; log("$what: ${if (ok) "ok" else e?.description}"); done(ok, e?.description ?: "ok") }
    }

    /**
     * DEV ONLY (props-off bench): start DJI's flight-controller-internal simulator with (lat, lon) as home,
     * 10 Hz update, 10 satellites. The virtual-stick send path stays gated until this callback CONFIRMS success.
     * A throw and an error callback are both treated as a harmless logged failure — the gate never opens on them.
     */
    fun startSim(lat: Double, lon: Double, done: (Boolean, String) -> Unit) {
        val f = fc() ?: run {
            val m = "fc-sim start refused: no flight controller (connect the Aircraft link first)"
            log(m); onSimEvent?.invoke("start-fail", 0L, m); done(false, m); return
        }
        val t0 = System.currentTimeMillis()
        try {
            f.simulator.start(InitializationData.createInstance(LocationCoordinate2D(lat, lon), 10, 10), object : CommonCallbacks.CompletionCallback<DJIError> {
                override fun onResult(e: DJIError?) {
                    val now = System.currentTimeMillis(); val ms = now - t0
                    if (e == null) {
                        simGate.confirmStarted(now); stickRefusalLogged = false
                        val m = "fc-sim START ok in $ms ms (home $lat $lon) active=${simGate.simConfirmed}"
                        log(m); onSimEvent?.invoke("start", ms, m); done(true, m)
                    } else {
                        val m = "fc-sim START failed in $ms ms: ${e.description}"
                        log(m); onSimEvent?.invoke("start-fail", ms, m); done(false, m)   // gate stays closed
                    }
                }
            })
        } catch (t: Throwable) {
            val ms = System.currentTimeMillis() - t0
            val m = "fc-sim START threw in $ms ms: ${t.javaClass.simpleName}: ${t.message} (this aircraft may not support the FC sim)"
            log(m); onSimEvent?.invoke("start-fail", ms, m); done(false, m)               // gate stays closed
        }
    }

    /** DEV ONLY: stop the FC simulator. The gate closes on EVERY outcome — callback result or throw (fail closed). */
    fun stopSim(done: (Boolean, String) -> Unit) {
        val f = fc()
        if (f == null) {
            simGate.confirmStopped(); stickRefusalLogged = false
            val m = "fc-sim STOP: no flight controller (gate closed anyway)"
            log(m); onSimEvent?.invoke("stop", 0L, m); done(false, m); return
        }
        val t0 = System.currentTimeMillis()
        try {
            f.simulator.stop(object : CommonCallbacks.CompletionCallback<DJIError> {
                override fun onResult(e: DJIError?) {
                    simGate.confirmStopped(); stickRefusalLogged = false
                    val ms = System.currentTimeMillis() - t0
                    val m = if (e == null) "fc-sim STOP ok in $ms ms" else "fc-sim STOP reported ${e.description} in $ms ms (gate closed anyway)"
                    log(m); onSimEvent?.invoke("stop", ms, m); done(e == null, m)
                }
            })
        } catch (t: Throwable) {
            simGate.confirmStopped(); stickRefusalLogged = false
            val ms = System.currentTimeMillis() - t0
            val m = "fc-sim STOP threw ${t.javaClass.simpleName} in $ms ms (gate closed anyway)"
            log(m); onSimEvent?.invoke("stop", ms, m); done(false, m)
        }
    }

    /** Edge-triggered refusal log: at most once per sim/control state change, never at 20 Hz. controlOn=false stays silent as before. */
    private fun refuseStick() {
        if (!controlOn) return
        if (!stickRefusalLogged) { stickRefusalLogged = true; log("virtual stick refused: neither the FC simulator nor REAL FLIGHT is armed (field build)") }
    }

    /** Virtual stick ON with: velocity in the body frame (forward/right), vertical velocity, yaw as angular velocity. */
    override fun enableControl(done: (Boolean, String) -> Unit) {
        // field build: the pilot may take the stick only on the FC simulator or with REAL FLIGHT armed (and still passing every check)
        if (!simGate.simConfirmed && !realGate.allowsEnable(realInputs()) { notifyRealDisarm(it) }) { refuseStick(); return done(false, "locked - arm REAL FLIGHT (props on, at the sticks) or start the FC simulator first") }
        val f = fc() ?: return done(false, "no flight controller")
        f.setVirtualStickModeEnabled(true, object : CommonCallbacks.CompletionCallback<DJIError> {
            override fun onResult(e: DJIError?) {
                if (e != null) { log("virtual stick enable failed: ${e.description}"); done(false, e.description); return }
                try {
                    f.rollPitchControlMode = RollPitchControlMode.VELOCITY
                    f.yawControlMode = YawControlMode.ANGULAR_VELOCITY
                    f.verticalControlMode = VerticalControlMode.VELOCITY
                    f.rollPitchCoordinateSystem = FlightCoordinateSystem.BODY
                    controlOn = true; groundMode = false; stickRefusalLogged = false; log("virtual stick ON (velocity, body frame, yaw rate)"); done(true, "ok")
                } catch (t: Throwable) { log("virtual stick mode setup failed: ${t.message}"); done(false, t.message ?: "mode setup failed") }
            }
        })
    }

    /** Virtual stick ON in the GROUND frame: per DJI's Flight Controller guide (Ground | Velocity) positive Roll = NORTH, positive Pitch = EAST. Used by the PC link. */
    override fun enableControlGround(done: (Boolean, String) -> Unit) {
        // the PC link never flies the REAL aircraft in the field build: simulator only
        if (!simGate.simConfirmed) { log("PC-link control refused: FC simulator not running (real flight is pilot-only)"); return done(false, "locked - PC link needs the FC simulator") }
        val f = fc() ?: return done(false, "no flight controller")
        f.setVirtualStickModeEnabled(true, object : CommonCallbacks.CompletionCallback<DJIError> {
            override fun onResult(e: DJIError?) {
                if (e != null) { log("virtual stick enable failed: ${e.description}"); done(false, e.description); return }
                try {
                    f.rollPitchControlMode = RollPitchControlMode.VELOCITY
                    f.yawControlMode = YawControlMode.ANGULAR_VELOCITY
                    f.verticalControlMode = VerticalControlMode.VELOCITY
                    f.rollPitchCoordinateSystem = FlightCoordinateSystem.GROUND
                    controlOn = true; groundMode = true; stickRefusalLogged = false; log("virtual stick ON (velocity, GROUND frame: roll=north, pitch=east)"); done(true, "ok")
                } catch (t: Throwable) { log("virtual stick mode setup failed: ${t.message}"); done(false, t.message ?: "mode setup failed") }
            }
        })
    }

    override fun disableControl() {
        controlOn = false; groundMode = false; stickRefusalLogged = false
        val f = fc() ?: return
        // send a zero command first so the aircraft is not left holding a stale velocity, then release
        try { f.sendVirtualStickFlightControlData(FlightControlData(0f, 0f, 0f, 0f), null) } catch (_: Throwable) {}
        f.setVirtualStickModeEnabled(false, cb("virtual stick OFF", { _, _ -> }))
    }

    override fun sendVel(cmd: VelCmd): Boolean {
        var out = cmd
        if (!simGate.simConfirmed) {
            // REAL aircraft: only while the real gate is armed AND every check still passes; commands are clipped to the real caps
            if (!realGate.allowsSend(controlOn, realInputs()) { notifyRealDisarm(it) }) { refuseStick(); return false }
            out = realGate.cap(cmd)
        } else if (!simGate.permitStick(simGate.simConfirmed, controlOn)) { refuseStick(); return false }
        val f = fc() ?: return false
        if (groundMode) { try { f.rollPitchCoordinateSystem = FlightCoordinateSystem.BODY; groundMode = false } catch (_: Throwable) { return false } }
        // DJI BODY + VELOCITY: pitch (arg 1) = right (Y), roll (arg 2) = forward (X). Mapping lives in DjiAxes (unit-tested).
        val a = DjiAxes.body(out.fwd, out.right, out.down, out.yawRate)
        f.sendVirtualStickFlightControlData(FlightControlData(a[0], a[1], a[2], a[3]), null)
        return true
    }

    override fun sendGroundVel(vn: Float, ve: Float, vd: Float, yawRate: Float): Boolean {
        if (!simGate.permitStick(simGate.simConfirmed, controlOn)) { refuseStick(); return false }
        val f = fc() ?: return false
        if (!groundMode) { try { f.rollPitchCoordinateSystem = FlightCoordinateSystem.GROUND; groundMode = true } catch (_: Throwable) { return false } }
        // GROUND + VELOCITY: pitch (arg 1) = east, roll (arg 2) = north. Mapping lives in DjiAxes (unit-tested).
        val a = DjiAxes.ground(vn, ve, vd, yawRate)
        f.sendVirtualStickFlightControlData(FlightControlData(a[0], a[1], a[2], a[3]), null)
        return true
    }

    /** FIELD BUILD: take-off stays locked to the FC simulator ALWAYS. The REAL aircraft is taken off by the REMOTE, never by the app.
     *  Bench build: take-off is locked exactly like the sticks - only while the FC simulator is CONFIRMED running (fail closed).
     *  (0.13.5 and earlier sent startTakeoff to the real aircraft unconditionally.) */
    override fun takeoff(done: (Boolean, String) -> Unit) {
        if (!simGate.simConfirmed) { log("take-off refused: FC simulator not running (bench build)"); return done(false, "locked - turn the FC simulator ON first (props off)") }
        val f = fc() ?: return done(false, "no flight controller")
        log("takeoff requested | " + stateSummary())
        f.startTakeoff(object : CommonCallbacks.CompletionCallback<DJIError> {
            override fun onResult(e: DJIError?) {
                if (e == null) { log("takeoff: ok"); done(true, "ok"); return }
                log("takeoff: REFUSED code=${e.errorCode} '${e.description}' | " + stateSummary())
                done(false, "${e.description} (code ${e.errorCode})")
            }
        })
    }
    override fun land(done: (Boolean, String) -> Unit) { val f = fc() ?: return done(false, "no flight controller"); f.startLanding(cb("land", done)) }
    override fun goHome(done: (Boolean, String) -> Unit) { val f = fc() ?: return done(false, "no flight controller"); f.startGoHome(cb("return to home", done)) }
    override fun cancelGoHome(done: (Boolean, String) -> Unit) { val f = fc() ?: return done(false, "no flight controller"); f.cancelGoHome(cb("cancel return to home", done)) }

    /**
     * 0.15.0-scale: pitch the gimbal to an absolute preset (0 / FLIGHT_DEG -15 deg). HARD SAFETY RULE: this is the ONLY gimbal
     * call in the app, fired only by the two preset buttons and by autopilot start (0.15.1, FLIGHT_DEG) — no virtual stick / speed / altitude / flight-control
     * API anywhere near it. MSDK 4.18 has NO GimbalManager (that is MSDK 5.x): the component is
     * dji.sdk.gimbal.Gimbal.rotate() with an ABSOLUTE_ANGLE Rotation (verified against the 4.18 jar).
     * No aircraft link -> nothing is sent (done(false, "not linked")).
     */
    fun setGimbalPitch(deg: Int, done: (Boolean, String) -> Unit) {
        val g = (DJISDKManager.getInstance().product as? Aircraft)?.gimbal ?: return done(false, "not linked")
        try {
            g.rotate(Rotation.Builder().mode(RotationMode.ABSOLUTE_ANGLE).pitch(deg.toFloat()).build(), cb("gimbal pitch $deg", done))
        } catch (t: Throwable) { log("gimbal pitch $deg threw: ${t.javaClass.simpleName}: ${t.message}"); done(false, t.message ?: "gimbal rotate threw") }
    }
}
