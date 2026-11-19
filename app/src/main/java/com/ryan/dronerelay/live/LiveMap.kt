package com.ryan.dronerelay.live

import android.content.Context
import com.ryan.dronerelay.Diag
import com.ryan.dronerelay.Recorder
import com.ryan.dronerelay.Telemetry
import java.nio.ByteBuffer

/**
 * INT-1 live 3-D map, process-wide (like Uploads): owned by FlightService, NOT by the Activity, so it keeps mapping while the app is off-screen.
 * Feeds: telemetry (DJI callback), grey frames (offscreen decoder YUV callback), relative depth (the existing depth thread, <= 4 Hz).
 * Outputs: the World view snapshot (2 Hz pull) and REC-1 lines. SHADOW ONLY: nothing here can send a command to the aircraft.
 */
object LiveMap {
    @Volatile var mapper = LiveMapper()
    /** Settings "Live 3-D map": the whole pipeline (default ON while the real aircraft flies). */
    @Volatile var enabled = true
    /** Settings "World view": drawing only (default OFF). */
    @Volatile var worldView = false
    /** Settings "Student pilot (shadow)": IMIT-2b student shadow pilot (DEFAULT OFF). Shadow-only — infer output only ever reaches the gate + log. */
    @Volatile var studentEnabled = false
        set(v) { field = v; mapper.studentEnabled = v }
    @Volatile var recorder: Recorder? = null
    @Volatile var thermal = 0
    @Volatile var linked = false
    @Volatile var flying = false
    @Volatile private var running = false
    @Volatile private var dispSlot: Triple<FloatArray, Int, Long>? = null
    private var lastDispT = 0L
    private var lastGrayMs = 0L
    private val grayBuf = ByteArray(320 * 180)
    private var worker: Thread? = null; private var par: Thread? = null
    private var lastStageLog = 0L

    /** The depth thread should run for the live map whenever it can contribute (real aircraft, airborne, not overheating). */
    fun wantsDepth(): Boolean = enabled && linked && flying && thermal < 3

    fun reset() { mapper = LiveMapper(studentInfer = mapper.studentInfer).also { it.studentEnabled = studentEnabled }; dispSlot = null; Diag.d("live", "map reset (new link)") }

    /** Toggle from Settings: loads the gitignored student.onnx asset on first enable (tools/fetch_models.sh copies it). Missing model -> mapper logs "model-unavailable" once and disables itself quietly. */
    fun setStudent(ctx: Context, on: Boolean) {
        if (on && mapper.studentInfer == null) {
            val net = StudentNet.tryCreate(ctx)
            mapper = LiveMapper(studentInfer = net).also { it.studentEnabled = true }
            Diag.d("live", "student pilot (shadow): " + if (net != null) "model loaded" else "model-unavailable (assets/models/student.onnx — run tools/fetch_models.sh)")
        } else studentEnabled = on
    }

    fun onTelemetry(t: Telemetry) { linked = true; flying = t.flying; mapper.onTelemetry(t) }

    /** Decoder YUV callback (any thread): grey frame at <= ~10 fps for parallax. Y plane only; cheap. */
    fun onYuv(buf: ByteBuffer, srcW: Int, srcH: Int) {
        if (!(enabled && linked && flying) || thermal >= 3) return
        val now = System.currentTimeMillis()
        if (now - lastGrayMs < 95) return
        lastGrayMs = now
        if (GrayConverter.toGray(buf, srcW, srcH, 320, 180, grayBuf)) mapper.onGray(now, grayBuf.copyOf())
    }

    /** Depth thread result: a PRIVATE copy of the 448x252 model output + the frame's arrival time. Newest wins. */
    fun onDepth(disp: FloatArray, w: Int, h: Int, tMs: Long, depthMs: Long) {
        if (!enabled || w != 448 || h != 252) return
        mapper.lastDepthMs = depthMs
        dispSlot = Triple(disp, w, tMs)
    }

    @Synchronized fun start() {
        if (running) return
        running = true
        worker = Thread({
            while (running) {
                val s = dispSlot
                if (s == null || s.third == lastDispT || !enabled) { try { Thread.sleep(40) } catch (_: InterruptedException) {}; continue }
                lastDispT = s.third; dispSlot = null
                try {
                    val r = mapper.onDisparity(s.first, s.third)
                    if (r != null) {
                        val rec = recorder
                        if (rec != null && rec.recording) r.second.forEach { rec.live(it) }
                        val now = System.currentTimeMillis()
                        if (now - lastStageLog >= 5000) { lastStageLog = now; val u = r.first
                            Diag.d("live", "stages ms: depth ${u.stage.depth} scale ${u.stage.scale} grid ${u.stage.grid} plan ${u.stage.plan} total ${u.stage.total} | occ ${u.occupied} gf ${u.groundFiltered} pend ${u.pending} | " +
                                "fit ${u.fit?.let { "a=%.3f b=%.4f n=%d r=%.2f".format(it.a, it.b, it.n, it.relResid) } ?: "NONE (unscaled)"} gp ${u.groundPairs} pp ${u.parallaxPairs} ground=${u.groundSource} | " +
                                "pitch %.1f roll %.1f gimbal %.1f".format(u.pose?.pitchDeg ?: Float.NaN, u.pose?.rollDeg ?: Float.NaN, u.pose?.gimbalPitchDeg ?: Float.NaN)) }
                    }
                } catch (e: Throwable) { Diag.d("live", "mapper error: ${e.javaClass.simpleName}: ${e.message}"); try { Thread.sleep(500) } catch (_: InterruptedException) {} }
            }
        }, "livemap").also { it.isDaemon = true; it.start() }
        par = Thread({
            while (running) {
                try { Thread.sleep(1000) } catch (_: InterruptedException) { break }
                if (!(enabled && linked && flying) || thermal >= 3) continue
                try {
                    val run = mapper.parallaxStep(System.currentTimeMillis())
                    if (run != null) { Diag.d("live", "parallax: ${run.points} points -> ${run.pairs} scale pairs in ${run.ms} ms"); recorder?.let { r -> if (r.recording) r.live("""{"k":"pr","t":${run.tMs},"pts":${run.points},"pairs":${run.pairs},"ms":${run.ms}}""") } }
                } catch (e: Throwable) { Diag.d("live", "parallax error: ${e.javaClass.simpleName}: ${e.message}") }
            }
        }, "livemap-parallax").also { it.isDaemon = true; it.start() }
        Diag.d("live", "live map running (shadow planner only; no commands)")
    }

    @Synchronized fun stop() { running = false; worker?.interrupt(); par?.interrupt(); worker = null; par = null; linked = false; flying = false }
}
