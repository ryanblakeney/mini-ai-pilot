package com.ryan.dronerelay

import android.content.Context
import android.graphics.Bitmap
import android.media.MediaFormat
import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import java.nio.ByteBuffer
import java.nio.FloatBuffer
import kotlin.math.min

/** A downscaled RGB frame (ARGB ints) handed to the vision models. */
class RgbFrame(val w: Int, val h: Int, val argb: IntArray, val tMs: Long)

object YuvConverter {
    private var loggedFormat = false
    private var src = ByteArray(0)
    @Volatile var lastMs = 0L; private set
    private var colX = IntArray(0); private var colSrcW = 0
    /** Convert a decoder YUV frame (planar I420 or semi-planar NV12) to a small ARGB frame by nearest-neighbour sampling. */
    fun toRgb(fmt: MediaFormat?, buf: ByteBuffer, srcW: Int, srcH: Int, dstW: Int, dstH: Int, onLog: (String) -> Unit): RgbFrame? {
        val color = try { fmt?.getInteger(MediaFormat.KEY_COLOR_FORMAT) ?: 21 } catch (e: Exception) { 21 }
        if (!loggedFormat) { loggedFormat = true; onLog("yuv frame ${srcW}x$srcH colorFormat=$color bytes=${buf.remaining()}") }
        val n = srcW * srcH
        if (buf.remaining() < n * 3 / 2) return null
        // One reusable source buffer + column table (the decoder calls this from a single thread): the old code allocated a
        // fresh 1.4 MB array per frame and did two integer divisions per pixel.
        val t0n = System.nanoTime()
        val len = buf.remaining()
        var b = src
        if (b.size < len) { b = ByteArray(len); src = b }
        buf.duplicate().get(b, 0, len)
        if (colX.size != dstW || colSrcW != srcW) { colX = IntArray(dstW) { it * srcW / dstW }; colSrcW = srcW }
        val cx = colX
        val planar = color == 19 // COLOR_FormatYUV420Planar; 21 = semi-planar (NV12); other values treated as semi-planar
        val out = IntArray(dstW * dstH)
        for (y in 0 until dstH) {
            val sy = y * srcH / dstH
            for (x in 0 until dstW) {
                val sx = cx[x]
                val yy = (b[sy * srcW + sx].toInt() and 0xFF)
                val u: Int; val v: Int
                if (planar) {
                    val ui = n + (sy / 2) * (srcW / 2) + sx / 2
                    u = b[ui].toInt() and 0xFF; v = b[ui + n / 4].toInt() and 0xFF
                } else {
                    val ui = n + (sy / 2) * srcW + (sx / 2) * 2
                    u = b[ui].toInt() and 0xFF; v = b[ui + 1].toInt() and 0xFF
                }
                val c = yy - 16; val d = u - 128; val e = v - 128
                val r = ((298 * c + 409 * e + 128) shr 8).coerceIn(0, 255)
                val g = ((298 * c - 100 * d - 208 * e + 128) shr 8).coerceIn(0, 255)
                val bl = ((298 * c + 516 * d + 128) shr 8).coerceIn(0, 255)
                out[y * dstW + x] = (0xFF shl 24) or (r shl 16) or (g shl 8) or bl
            }
        }
        lastMs = (System.nanoTime() - t0n) / 1_000_000
        return RgbFrame(dstW, dstH, out, System.currentTimeMillis())
    }

    fun fromBitmap(bmp: Bitmap, dstW: Int, dstH: Int): RgbFrame {
        val s = Bitmap.createScaledBitmap(bmp, dstW, dstH, false)
        val px = IntArray(dstW * dstH); s.getPixels(px, 0, dstW, 0, 0, dstW, dstH)
        return RgbFrame(dstW, dstH, px, System.currentTimeMillis())
    }
}

/** YOLOX-Nano (Apache-2.0) via ONNX Runtime on the phone's CPU. Model file: assets/models/yolox_nano.onnx (tools/fetch_models.sh). */
class Detector(ctx: Context) {
    private val env = OrtEnvironment.getEnvironment()
    private val session: OrtSession
    var lastMs = 0L; private set
    val backend: String
    private val data = FloatArray(3 * Yolox.SIZE * Yolox.SIZE)     // reused every frame (was a fresh 2 MB array per frame)
    init {
        val bytes = ctx.assets.open("models/yolox_nano.onnx").readBytes()
        val p = OrtPick.create(env, bytes, "images", longArrayOf(1, 3, Yolox.SIZE.toLong(), Yolox.SIZE.toLong()), lo = 0f, hi = 255f)
        session = p.session; backend = "${p.backend} (cpu ${p.cpuMs.toInt()} ms, xnnpack ${p.xnnMs.toInt()} ms)"
    }

    fun detect(f: RgbFrame, conf: Float = 0.35f): List<Det> {
        val t0 = System.nanoTime()
        val S = Yolox.SIZE
        val scale = min(S.toFloat() / f.w, S.toFloat() / f.h)
        val nw = (f.w * scale).toInt(); val nh = (f.h * scale).toInt()
        data.fill(114f)                                        // letterbox grey, BGR order, 0..255 (YOLOX does no normalisation)
        val plane = S * S
        for (y in 0 until nh) {
            val sy = min(f.h - 1, (y / scale).toInt())
            for (x in 0 until nw) {
                val p = f.argb[sy * f.w + min(f.w - 1, (x / scale).toInt())]
                val i = y * S + x
                data[i] = (p and 0xFF).toFloat()                   // B
                data[plane + i] = ((p shr 8) and 0xFF).toFloat()   // G
                data[2 * plane + i] = ((p shr 16) and 0xFF).toFloat() // R
            }
        }
        OnnxTensor.createTensor(env, FloatBuffer.wrap(data), longArrayOf(1, 3, S.toLong(), S.toLong())).use { t ->
            session.run(mapOf("images" to t)).use { r ->
                val out = (r[0].value as Array<Array<FloatArray>>)[0]
                val flat = FloatArray(out.size * 85); for (i in out.indices) System.arraycopy(out[i], 0, flat, i * 85, 85)
                lastMs = (System.nanoTime() - t0) / 1_000_000
                return Yolox.decode(flat, 80, conf, 0.45f, scale, f.w, f.h, Classes.names.keys)
            }
        }
    }
    fun close() { try { session.close() } catch (_: Throwable) {} }
}

/**
 * Person re-identification network: OSNet x1.0 (Torchreid, MIT; weights trained on MSMT17 + DukeMTMC + CUHK03 - research
 * datasets, personal/non-commercial use) exported to ONNX by tools/reid_onnx. One person crop -> 512-d L2-normalised look.
 * Model file: assets/models/osnet_x1_0_msdc.onnx (tools/fetch_models.sh builds it). Optional: when absent the app falls back
 * to the colour fingerprint ([ReID.embed]), which the 2026-11-13 bench test showed cannot tell people apart.
 */
class ReIdNet(ctx: Context) {
    private val env = OrtEnvironment.getEnvironment()
    private val session: OrtSession
    var lastMs = 0L; private set
    val backend: String
    private val buf = FloatArray(3 * ReIdPre.W * ReIdPre.H)       // reused for every crop
    init {
        val bytes = ctx.assets.open("models/osnet_x1_0_msdc.onnx").readBytes()
        val p = OrtPick.create(env, bytes, "images", longArrayOf(1, 3, ReIdPre.H.toLong(), ReIdPre.W.toLong()), lo = -2f, hi = 2f)
        session = p.session; backend = "${p.backend} (cpu ${p.cpuMs.toInt()} ms, xnnpack ${p.xnnMs.toInt()} ms)"
    }
    fun embed(f: RgbFrame, d: Det): FloatArray? {
        val t0 = System.nanoTime()
        val data = ReIdPre.cropChw(f, d, buf) ?: return null
        OnnxTensor.createTensor(env, FloatBuffer.wrap(data), longArrayOf(1, 3, ReIdPre.H.toLong(), ReIdPre.W.toLong())).use { t ->
            session.run(mapOf("images" to t)).use { r ->
                val e = (r[0].value as Array<FloatArray>)[0]
                var n = 0f; for (x in e) n += x * x
                n = kotlin.math.sqrt(n); if (n > 1e-9f) for (i in e.indices) e[i] /= n
                lastMs = (System.nanoTime() - t0) / 1_000_000
                return e
            }
        }
    }
    fun close() { try { session.close() } catch (_: Throwable) {} }
}

/** Depth Anything V2 Small (Apache-2.0) -> relative depth -> 3x5 obstacle grid. Optional: skipped if the model file is absent.
 *  0.17.0: runs the fp32 model on the NPU (QNN HTP fp16, see [NpuDepth]) when it starts AND agrees with the CPU model; otherwise, and on any
 *  NPU error later, the 8-bit model on the CPU exactly as before. */
class DepthEstimator(ctx: Context) {
    private val env = OrtEnvironment.getEnvironment()
    private var session: OrtSession
    private val cpuSession: OrtSession
    @Volatile private var onNpu = false
    private val norm = ObstacleGrid.Norm()
    var lastMs = 0L; private set
    var lastGrid: FloatArray? = null; private set
    /** INT-1: private copy of the last raw model output (448x252, larger = closer) for the live 3-D map; set when [keepRaw]. */
    @Volatile var lastDisparity: FloatArray? = null; private set
    @Volatile var keepRaw = false
    private val W = 448; private val H = 252   // multiples of 14, 16:9
    val backend: String
    /** True when the bundled model is the fine-tuned metric one (output metres); logged by the engine. */
    val metric: Boolean
    private val data = FloatArray(3 * W * H); private val flat = FloatArray(W * H)   // reused every run
    private val mean = floatArrayOf(0.485f, 0.456f, 0.406f); private val std = floatArrayOf(0.229f, 0.224f, 0.225f)
    init {
        // 0.16.1 (D2-7 prep): an OPTIONAL fine-tuned METRIC model (outputs planar depth in metres, max 20) wins when bundled; absent = the
        // shipped relative model, exactly as before. Metric output is converted to disparity (1/z) so every consumer is unchanged.
        val metricBytes = runCatching { ctx.assets.open(DepthOutput.METRIC_ASSET).readBytes() }.getOrNull()
        metric = metricBytes != null
        val bytes = metricBytes ?: ctx.assets.open("models/depth_anything_v2_small_q.onnx").readBytes()
        // CPU session: plain CPU on purpose (8-bit model; the XNNPACK trial in OrtPick is not used for it). Always created: it is the fallback.
        cpuSession = env.createSession(bytes, OrtSession.SessionOptions().apply { setIntraOpNumThreads(4) })
        // NPU (0.17.0): only for the relative model; the fp32 448x252 export must be bundled.
        var npu: OrtSession? = null; var note = ""; var createMs = 0L; var cached = false; var sanityR = Double.NaN
        val fp32 = if (metric) null else runCatching { ctx.assets.open(NpuDepth.FP32_ASSET).readBytes() }.getOrNull()
        if (fp32 != null) {
            try {
                android.system.Os.setenv("ADSP_LIBRARY_PATH", NpuDepth.adspLibraryPath(ctx.applicationInfo.nativeLibraryDir), true)
                val cache = NpuDepth.cacheFile(ctx.filesDir, fp32, env.version)
                val t0 = System.nanoTime()
                if (cache.exists()) npu = try { env.createSession(cache.absolutePath, npuOptions(null)) } catch (e: Throwable) { cache.delete(); null }
                cached = npu != null
                if (npu == null) npu = env.createSession(fp32, npuOptions(cache))           // compiles (5-8 s once) and writes the cache
                createMs = (System.nanoTime() - t0) / 1_000_000
                val x = NpuDepth.sanityInput(3 * W * H)
                sanityR = NpuDepth.pearson(runRaw(cpuSession, x), runRaw(npu!!, x))
            } catch (e: Throwable) { note = "npu failed: ${e.javaClass.simpleName}: ${e.message?.take(160)}"; runCatching { npu?.close() }; npu = null }
        } else note = if (metric) "metric model: cpu" else "no fp32 model bundled"
        val choice = NpuDepth.choose(fp32 != null, metric, npu != null, sanityR)
        if (choice == NpuDepth.Choice.NPU) { session = npu!!; onNpu = true; backend = "npu-qnn-fp16 (create ${createMs} ms, ${if (cached) "cached graph" else "compiled+cached"}, sanity r=${"%.4f".format(sanityR)})" }
        else { runCatching { npu?.close() }; session = cpuSession; backend = "cpu" + (if (npu != null) " (npu sanity r=${"%.4f".format(sanityR)} < ${NpuDepth.MIN_SANITY_R})" else if (note.isNotEmpty()) " ($note)" else "") }
    }

    private fun npuOptions(cacheWrite: java.io.File?) = OrtSession.SessionOptions().apply {
        NpuDepth.sessionConfig(cacheWrite).forEach { (k, v) -> addConfigEntry(k, v) }
        addQnn(NpuDepth.qnnOptions)
    }
    private fun runRaw(s: OrtSession, x: FloatArray): FloatArray =
        OnnxTensor.createTensor(env, FloatBuffer.wrap(x), longArrayOf(1, 3, H.toLong(), W.toLong())).use { t -> s.run(mapOf("pixel_values" to t)).use { r ->
            val fb = (r[0] as OnnxTensor).floatBuffer; val o = FloatArray(fb.remaining()); fb.get(o); o } }

    fun run(f: RgbFrame): ObstacleInfo {
        val t0 = System.nanoTime()
        val plane = W * H
        for (y in 0 until H) { val sy = y * f.h / H
            for (x in 0 until W) {
                val p = f.argb[sy * f.w + x * f.w / W]
                val i = y * W + x
                data[i] = (((p shr 16) and 0xFF) / 255f - mean[0]) / std[0]
                data[plane + i] = (((p shr 8) and 0xFF) / 255f - mean[1]) / std[1]
                data[2 * plane + i] = ((p and 0xFF) / 255f - mean[2]) / std[2]
            } }
        OnnxTensor.createTensor(env, FloatBuffer.wrap(data), longArrayOf(1, 3, H.toLong(), W.toLong())).use { t ->
            val res = try { session.run(mapOf("pixel_values" to t)) } catch (e: Throwable) {
                if (!onNpu) throw e
                // NPU error in flight: switch to the CPU model for good, log it, and run this frame there
                Diag.d("perf", "depth NPU error, falling back to CPU for the rest of the session: ${e.javaClass.simpleName}: ${e.message?.take(160)}")
                onNpu = false; val old = session; session = cpuSession; runCatching { old.close() }
                session.run(mapOf("pixel_values" to t))
            }
            res.use { r ->
                val d = (r[0].value as Array<Array<FloatArray>>)[0]
                for (y in 0 until H) System.arraycopy(d[y], 0, flat, y * W, W)
                if (metric) DepthOutput.metresToDisparity(flat)   // 0.16.1: larger = closer, like the relative model
                if (keepRaw) lastDisparity = flat.copyOf()
                val (info, grid) = ObstacleGrid.reduce(flat, W, H, norm, System.currentTimeMillis())
                lastGrid = grid; lastMs = (System.nanoTime() - t0) / 1_000_000
                return info
            }
        }
    }
    fun close() { try { session.close() } catch (_: Throwable) {}; if (session !== cpuSession) try { cpuSession.close() } catch (_: Throwable) {} }
}

/**
 * Tracker long-gap re-acquisition gate for [Tracker.update] (TRK-1): embeds the candidate crop with the deep
 * ReIdNet when present, else the colour fingerprint ([ReID.embed]), and compares to the lost track's embedding
 * with the same thresholds as everywhere else ([ReID.matchMinFor]). Where no embedding can be produced (no frame,
 * no track embedding, crop too small/clipped, severe-thermal throttle) it returns FALSE without blocking the
 * frame: the long-gap id simply stays lost and the detection gets a fresh id — a wrong re-lock is worse than one
 * extra re-lock cycle ([FollowBehavior]/[TargetIdentity] then work the proper re-lock).
 */
class ReIdAppearanceGate(reid: ReIdNet?) : AppearanceGate {
    @Volatile var reid: ReIdNet? = reid
    /** Frame the current detections belong to (same thread as Tracker.update — the perception thread sets it each frame). */
    @Volatile var frame: RgbFrame? = null
    @Volatile var thermal: Int = 0
    override fun sameAsLost(trackEmb: FloatArray?, det: Det): Boolean {
        val f = frame ?: return false
        if (trackEmb == null) return false
        val net = reid
        if (net != null && thermal >= 3) return false                 // phone hot: no deep match this frame, id stays lost
        val e = (if (net != null) net.embed(f, det) else null) ?: ReID.embed(f, det) ?: return false
        if (e.size != trackEmb.size) return false                     // embedding model changed: never accept blind
        return ReID.similarity(trackEmb, e) >= ReID.matchMinFor(trackEmb)
    }
}

/** Runs the models off the video thread: newest frame wins, older frames are dropped, so latency never builds up. */
class PerceptionEngine(private val ctx: Context, private val onLog: (String) -> Unit,
                       private val onResult: (List<Track>, List<Det>, ObstacleInfo?, String) -> Unit) {
    @Volatile private var latest: RgbFrame? = null
    @Volatile private var running = false
    private val tracker = Tracker()
    @Volatile private var detector: Detector? = null
    @Volatile private var depth: DepthEstimator? = null
    @Volatile private var reid: ReIdNet? = null
    private val camGate = ReIdAppearanceGate(null)
    private var prevGray: Pair<CameraMotion.Gray, Long>? = null       // camera motion between processed frames (gray + frame tMs)
    /** Telemetry angular rates (deg/s, EMA-smoothed in MainActivity ~500 ms): the no-texture fallback prior for CameraMotion. */
    @Volatile var yawRateDegS = 0.0
    @Volatile var gimbalPitchRateDegS = 0.0
    /** Track id the pilot/selection cares about: its look is refreshed first (set from the UI/pilot thread). */
    @Volatile var focusId = -1
    @Volatile var lastReidMs = 0L; private set
    /** PowerManager thermal status from the activity: at severe (3+) re-ID drops to one crop per frame. */
    @Volatile var thermalLevel = 0
    val deepReid: Boolean get() = reid != null
    @Volatile var depthEnabled = true
    /** INT-1 live 3-D map: called on the depth thread with a PRIVATE copy of the raw 448x252 model output, the frame's arrival time and the model's ms. */
    @Volatile var onDepthRaw: ((FloatArray, Int, Int, Long, Long) -> Unit)? = null
    @Volatile var obstacle: ObstacleInfo? = null; private set
    @Volatile var lastDetMs = 0L; private set
    @Volatile var lastDepthMs = 0L; private set
    private var frames = 0; private var fpsT0 = 0L; private var fps = 0f

    fun submit(f: RgbFrame) { latest = f }
    fun resetTracks() { tracker.reset(); prevGray = null }

    fun start() {
        if (running) return
        running = true
        Thread({
            var myDet: Detector? = null; var myDepth: DepthEstimator? = null; var myReid: ReIdNet? = null
            try { myDet = Detector(ctx); detector = myDet; onLog("detector loaded") } catch (e: Throwable) { detector = null; onLog("detector FAILED: ${e.message}") }
            try { myDepth = DepthEstimator(ctx); depth = myDepth; onLog(if (myDepth.metric) "depth model loaded (METRIC fine-tune, metres->1/z)" else "depth model loaded") } catch (e: Throwable) { depth = null; onLog("depth model unavailable: ${e.message}") }
            try { myReid = ReIdNet(ctx); reid = myReid; onLog("re-id model loaded (OSNet x1.0)") } catch (e: Throwable) { reid = null; onLog("re-id model unavailable, colour fallback: ${e.message}") }
            Diag.d("perf", "backends: detector ${detector?.backend ?: "-"} | depth ${depth?.backend ?: "-"} | re-id ${reid?.backend ?: "-"}")
            myDepth?.let { startDepthThread(it) }
            var perfT0 = System.currentTimeMillis(); var perfFrames = 0; var perfDet = 0L; var perfReid = 0L; var perfReidN = 0
            var lastDone: RgbFrame? = null; var n = 0
            try {
            while (running) {
                val f = latest
                if (f == null || f === lastDone) { Thread.sleep(8); continue }
                lastDone = f; n++
                val det = detector ?: continue
                try {
                    val dets = det.detect(f)
                    val nowMs = System.currentTimeMillis(); val now0 = nowMs
                    // Global camera motion from the previous processed frame (flow; telemetry rates are the no-texture
                    // fallback). Same frames the detector sees, so the shift applies to detection coords directly.
                    val grayNow = CameraMotion.gray(f)
                    val prev = prevGray
                    val cam = if (prev != null) CameraMotion.estimateGray(prev.first, grayNow, f.tMs - prev.second, yawRateDegS, gimbalPitchRateDegS) else CamMotion.NONE
                    prevGray = Pair(grayNow, f.tMs)
                    camGate.frame = f; camGate.reid = reid; camGate.thermal = thermalLevel
                    val tracks = tracker.update(dets, nowMs, cam, camGate)
                    // keep the fingerprint of every matched person fresh (32x64 crop) so FollowBehavior can re-lock by looks;
                    // only non-null results overwrite, so a frame-edge clip never wipes the last good fingerprint. PERF NOTE: this
                    // recomputes every matched person every frame - throttling (every Nth frame) is possible if detection fps matters.
                    val net = reid
                    if (net == null) {
                        for (t in tracker.tracks) if (t.cls == 0 && t.lastSeenMs == nowMs) { val e = ReID.embed(f, t.box); if (e != null) { t.embedding = e; t.embMs = nowMs } }
                    } else {
                        // Deep re-ID costs real time per crop, so spend a budget (~45 ms/frame, 1-3 crops): the focused track first
                        // (at most every 250 ms), then whoever has waited longest. Only non-null results overwrite.
                        val budget = if (thermalLevel >= 3) 1 else (45L / net.lastMs.coerceAtLeast(8L)).toInt().coerceIn(1, 3)
                        val fresh = tracker.tracks.filter { it.cls == 0 && it.lastSeenMs == nowMs && ReID.bigEnough(f, it.box) }
                        val order = fresh.sortedWith(compareBy<Track>({ if (it.id == focusId && nowMs - it.embMs >= 250) 0 else 1 }, { it.embMs }))
                        var used = 0
                        for (t in order) {
                            if (used >= budget) break
                            if (t.id == focusId && nowMs - t.embMs < 250) continue
                            val e = net.embed(f, t.box); used++
                            if (e != null) { t.embedding = e; t.embMs = nowMs }
                        }
                        lastReidMs = net.lastMs
                    }
                    lastDetMs = det.lastMs
                    if (depthEnabled && depth != null) depthFrame = f      // the depth thread takes the newest frame; detection never waits for it
                    perfFrames++; perfDet += det.lastMs
                    if (now0 - perfT0 >= 15000) {                          // one measured line every 15 s for the lab log
                        val rt = Runtime.getRuntime()
                        Diag.d("perf", "vision %.1f fps | detect %d ms | re-id %s | depth %s | frame convert %d ms | %d person tracks | java heap %d MB".format(
                            perfFrames * 1000f / (now0 - perfT0), perfDet / perfFrames.coerceAtLeast(1),
                            if (reid != null) "$lastReidMs ms" else "colour", if (depthEnabled) "$lastDepthMs ms" else "off",
                            YuvConverter.lastMs, tracker.tracks.count { it.cls == 0 && it.lostMs == 0L }, (rt.totalMemory() - rt.freeMemory()) / 1_048_576))
                        perfT0 = now0; perfFrames = 0; perfDet = 0
                    }
                    frames++
                    val now = System.currentTimeMillis()
                    if (fpsT0 == 0L) fpsT0 = now
                    if (now - fpsT0 >= 2000) { fps = frames * 1000f / (now - fpsT0); frames = 0; fpsT0 = now }
                    onResult(tracks, dets, obstacle, "vision %.1f fps  det %d ms  depth %d ms  re-id %s".format(fps, lastDetMs, lastDepthMs, if (reid != null) "$lastReidMs ms" else "colour"))
                } catch (e: Throwable) { onLog("perception error: ${e.javaClass.simpleName}: ${e.message}"); Thread.sleep(500) }
            }
            } finally { try { myDet?.close() } catch (_: Throwable) {}; try { myReid?.close() } catch (_: Throwable) {} }
        }, "perception").also { it.isDaemon = true }.start()
    }
    fun stop() { running = false }

    @Volatile private var depthFrame: RgbFrame? = null
    /** Depth is the slowest model: it runs on its own thread at <= 4 Hz on the newest frame, so the detector/tracker keep their pace. */
    private fun startDepthThread(d: DepthEstimator) {
        Thread({
            var last: RgbFrame? = null
            try {
            while (running) {
                val f = depthFrame
                if (!depthEnabled || f == null || f === last) { try { Thread.sleep(25) } catch (_: InterruptedException) {}; continue }
                last = f
                val t0 = System.currentTimeMillis()
                d.keepRaw = onDepthRaw != null
                try { obstacle = d.run(f); lastDepthMs = d.lastMs; d.lastDisparity?.let { raw -> onDepthRaw?.invoke(raw, 448, 252, f.tMs, d.lastMs) } } catch (e: Throwable) { onLog("depth error: ${e.javaClass.simpleName}: ${e.message}"); Thread.sleep(500) }
                val spent = System.currentTimeMillis() - t0
                val period = DepthPacing.periodMs(thermalLevel)   // 0.15.4: depth is the main heat source -> slow it as Android reports heat
                if (spent < period) try { Thread.sleep(period - spent) } catch (_: InterruptedException) {}
            }
            } finally { try { d.close() } catch (_: Throwable) {} }
        }, "depth").also { it.isDaemon = true; it.start() }
    }
}


/**
 * 0.15.4: how often the depth model may run, by Android's thermal status (PowerManager: 0 none, 1 light, 2 moderate,
 * 3 severe, 4+ critical). Depth (~450 ms of 4 CPU threads on the Fold 7) is the app's biggest heat source; at "severe"
 * it used to switch the 3-D map off entirely. Now it slows down step by step and only stops at critical.
 * Frame RECORDING is never slowed by this (it runs before any thermal skip).
 */
object DepthPacing {
    fun periodMs(thermal: Int): Long = when {
        thermal <= 0 -> 250L; thermal == 1 -> 500L; thermal == 2 -> 1000L; thermal == 3 -> 2500L; else -> Long.MAX_VALUE / 4 }
}


/** 0.16.1 (D2-7 prep): the fine-tuned depth model outputs PLANAR METRIC DEPTH (metres, <= 20); the app's consumers (ObstacleGrid, LiveMapper's
 *  AffineDepth fit) expect disparity-like output (larger = closer). 1/z makes the affine fit come out a~1, b~0 and its residual a live accuracy check. */
object DepthOutput {
    const val METRIC_ASSET = "models/depth_metric.onnx"
    const val MIN_Z = 0.05f
    /** In place: metres -> 1/metres (non-finite or <= MIN_Z clamps to 1/MIN_Z). */
    fun metresToDisparity(a: FloatArray) { for (i in a.indices) { val z = a[i]; a[i] = 1f / (if (z.isFinite() && z > MIN_Z) z else MIN_Z) } }
}
