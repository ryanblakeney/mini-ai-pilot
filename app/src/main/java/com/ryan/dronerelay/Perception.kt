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
    /** Convert a decoder YUV frame (planar I420 or semi-planar NV12) to a small ARGB frame by nearest-neighbour sampling. */
    fun toRgb(fmt: MediaFormat?, buf: ByteBuffer, srcW: Int, srcH: Int, dstW: Int, dstH: Int, onLog: (String) -> Unit): RgbFrame? {
        val color = try { fmt?.getInteger(MediaFormat.KEY_COLOR_FORMAT) ?: 21 } catch (e: Exception) { 21 }
        if (!loggedFormat) { loggedFormat = true; onLog("yuv frame ${srcW}x$srcH colorFormat=$color bytes=${buf.remaining()}") }
        val n = srcW * srcH
        if (buf.remaining() < n * 3 / 2) return null
        val b = ByteArray(buf.remaining()).also { buf.duplicate().get(it) }
        val planar = color == 19 // COLOR_FormatYUV420Planar; 21 = semi-planar (NV12); other values treated as semi-planar
        val out = IntArray(dstW * dstH)
        for (y in 0 until dstH) {
            val sy = y * srcH / dstH
            for (x in 0 until dstW) {
                val sx = x * srcW / dstW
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
    init {
        val bytes = ctx.assets.open("models/yolox_nano.onnx").readBytes()
        val o = OrtSession.SessionOptions(); o.setIntraOpNumThreads(4)
        session = env.createSession(bytes, o)
    }

    fun detect(f: RgbFrame, conf: Float = 0.35f): List<Det> {
        val t0 = System.nanoTime()
        val S = Yolox.SIZE
        val scale = min(S.toFloat() / f.w, S.toFloat() / f.h)
        val nw = (f.w * scale).toInt(); val nh = (f.h * scale).toInt()
        val data = FloatArray(3 * S * S) { 114f }              // letterbox grey, BGR order, 0..255 (YOLOX does no normalisation)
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
    init {
        val bytes = ctx.assets.open("models/osnet_x1_0_msdc.onnx").readBytes()
        val o = OrtSession.SessionOptions(); o.setIntraOpNumThreads(4)
        session = env.createSession(bytes, o)
    }
    fun embed(f: RgbFrame, d: Det): FloatArray? {
        val t0 = System.nanoTime()
        val data = ReIdPre.cropChw(f, d) ?: return null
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
}

/** Depth Anything V2 Small (Apache-2.0, 8-bit quantised) -> relative depth -> 3x5 obstacle grid. Optional: skipped if the model file is absent. */
class DepthEstimator(ctx: Context) {
    private val env = OrtEnvironment.getEnvironment()
    private val session: OrtSession
    private val norm = ObstacleGrid.Norm()
    var lastMs = 0L; private set
    var lastGrid: FloatArray? = null; private set
    private val W = 448; private val H = 252   // multiples of 14, 16:9
    init {
        val bytes = ctx.assets.open("models/depth_anything_v2_small_q.onnx").readBytes()
        val o = OrtSession.SessionOptions(); o.setIntraOpNumThreads(4)
        session = env.createSession(bytes, o)
    }

    fun run(f: RgbFrame): ObstacleInfo {
        val t0 = System.nanoTime()
        val data = FloatArray(3 * W * H); val plane = W * H
        val mean = floatArrayOf(0.485f, 0.456f, 0.406f); val std = floatArrayOf(0.229f, 0.224f, 0.225f)
        for (y in 0 until H) { val sy = y * f.h / H
            for (x in 0 until W) {
                val p = f.argb[sy * f.w + x * f.w / W]
                val i = y * W + x
                data[i] = (((p shr 16) and 0xFF) / 255f - mean[0]) / std[0]
                data[plane + i] = (((p shr 8) and 0xFF) / 255f - mean[1]) / std[1]
                data[2 * plane + i] = ((p and 0xFF) / 255f - mean[2]) / std[2]
            } }
        OnnxTensor.createTensor(env, FloatBuffer.wrap(data), longArrayOf(1, 3, H.toLong(), W.toLong())).use { t ->
            session.run(mapOf("pixel_values" to t)).use { r ->
                val d = (r[0].value as Array<Array<FloatArray>>)[0]
                val flat = FloatArray(W * H); for (y in 0 until H) System.arraycopy(d[y], 0, flat, y * W, W)
                val (info, grid) = ObstacleGrid.reduce(flat, W, H, norm, System.currentTimeMillis())
                lastGrid = grid; lastMs = (System.nanoTime() - t0) / 1_000_000
                return info
            }
        }
    }
}

/** Runs the models off the video thread: newest frame wins, older frames are dropped, so latency never builds up. */
class PerceptionEngine(private val ctx: Context, private val onLog: (String) -> Unit,
                       private val onResult: (List<Track>, List<Det>, ObstacleInfo?, String) -> Unit) {
    @Volatile private var latest: RgbFrame? = null
    @Volatile private var running = false
    private val tracker = Tracker()
    private var detector: Detector? = null
    private var depth: DepthEstimator? = null
    private var reid: ReIdNet? = null
    /** Track id the pilot/selection cares about: its look is refreshed first (set from the UI/pilot thread). */
    @Volatile var focusId = -1
    @Volatile var lastReidMs = 0L; private set
    val deepReid: Boolean get() = reid != null
    @Volatile var depthEnabled = true
    @Volatile var obstacle: ObstacleInfo? = null; private set
    @Volatile var lastDetMs = 0L; private set
    @Volatile var lastDepthMs = 0L; private set
    private var frames = 0; private var fpsT0 = 0L; private var fps = 0f

    fun submit(f: RgbFrame) { latest = f }
    fun resetTracks() { tracker.reset() }

    fun start() {
        if (running) return
        running = true
        Thread({
            try { detector = Detector(ctx); onLog("detector loaded") } catch (e: Throwable) { onLog("detector FAILED: ${e.message}") }
            try { depth = DepthEstimator(ctx); onLog("depth model loaded") } catch (e: Throwable) { onLog("depth model unavailable: ${e.message}") }
            try { reid = ReIdNet(ctx); onLog("re-id model loaded (OSNet x1.0)") } catch (e: Throwable) { onLog("re-id model unavailable, colour fallback: ${e.message}") }
            var lastDone: RgbFrame? = null; var n = 0
            while (running) {
                val f = latest
                if (f == null || f === lastDone) { Thread.sleep(8); continue }
                lastDone = f; n++
                val det = detector ?: continue
                try {
                    val dets = det.detect(f)
                    val nowMs = System.currentTimeMillis()
                    val tracks = tracker.update(dets, nowMs)
                    // keep the fingerprint of every matched person fresh (32x64 crop) so FollowBehavior can re-lock by looks;
                    // only non-null results overwrite, so a frame-edge clip never wipes the last good fingerprint. PERF NOTE: this
                    // recomputes every matched person every frame - throttling (every Nth frame) is possible if detection fps matters.
                    val net = reid
                    if (net == null) {
                        for (t in tracker.tracks) if (t.cls == 0 && t.lastSeenMs == nowMs) { val e = ReID.embed(f, t.box); if (e != null) { t.embedding = e; t.embMs = nowMs } }
                    } else {
                        // Deep re-ID costs real time per crop, so spend a budget (~45 ms/frame, 1-3 crops): the focused track first
                        // (at most every 250 ms), then whoever has waited longest. Only non-null results overwrite.
                        val budget = (45L / net.lastMs.coerceAtLeast(8L)).toInt().coerceIn(1, 3)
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
                    if (depthEnabled && depth != null && n % 3 == 0) { obstacle = depth!!.run(f); lastDepthMs = depth!!.lastMs }
                    frames++
                    val now = System.currentTimeMillis()
                    if (fpsT0 == 0L) fpsT0 = now
                    if (now - fpsT0 >= 2000) { fps = frames * 1000f / (now - fpsT0); frames = 0; fpsT0 = now }
                    onResult(tracks, dets, obstacle, "vision %.1f fps  det %d ms  depth %d ms  re-id %s".format(fps, lastDetMs, lastDepthMs, if (reid != null) "$lastReidMs ms" else "colour"))
                } catch (e: Throwable) { onLog("perception error: ${e.javaClass.simpleName}: ${e.message}"); Thread.sleep(500) }
            }
        }, "perception").also { it.isDaemon = true }.start()
    }
    fun stop() { running = false }
}
