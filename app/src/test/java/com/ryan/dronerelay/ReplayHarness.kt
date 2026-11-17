package com.ryan.dronerelay

import org.json.JSONObject
import java.io.File
import java.nio.FloatBuffer

/**
 * TRK-1 replay harness (test sources ONLY, never shipped). Replays a clip dir through the real pipeline
 * (CameraMotion flow + Tracker with cam/gate) and scores id-consistency against optional ground truth:
 *
 *  clip dir layout: frames/%06d.jpg (one per dets.jsonl line, same index), dets.jsonl lines
 *  {t_ms, dets:[{cls,score,x1,y1,x2,y2}]}, telemetry.jsonl lines {t_ms, yaw_deg, gimbal_pitch_deg},
 *  optional gt.jsonl lines {t_ms} plus either "box":[x1,y1,x2,y2] or "target_xy":[x,y] (target ground truth).
 *
 *  metrics: distinctTargetIds = number of distinct track ids that ever overlapped the GT target box (want 1);
 *  wrongLockFrames = frames where the GT target position was claimed by a track whose FIRST sighting never
 *  overlapped the target (an id that wandered in from elsewhere).
 *
 * javax.imageio / java.awt are NOT on the Android unit-test COMPILE classpath (mockable android.jar hides them),
 * so all jpg IO goes through reflection (same pattern as ReidEvalTest). The optional desktop-ONNX re-id gate is
 * ALSO reflection: the app already bundles onnxruntime-android and a compile-time ai.onnxruntime import would be
 * an ambiguous duplicate class between the two jars.
 */
object ReplayHarness {
    data class Gt(val tMs: Long, val box: Det)
    data class Metrics(val frames: Int, val distinctTargetIds: Int, val wrongLockFrames: Int,
                       val meanCamMs: Double, val flowFrames: Int, val gate: String) {
        fun json(): String = JSONObject().put("frames", frames).put("distinctTargetIds", distinctTargetIds)
            .put("wrongLockFrames", wrongLockFrames).put("meanCamMs", String.format(java.util.Locale.US, "%.2f", meanCamMs))
            .put("flowFrames", flowFrames).put("gate", gate).toString()
    }

    class Clip(val times: List<Long>, val dets: List<List<Det>>, val frameFiles: List<File?>,
               val telemetry: List<Triple<Long, Double, Double>>, val gt: List<Gt>)

    fun load(dir: File): Clip? {
        val dj = File(dir, "dets.jsonl")
        if (!dj.exists()) return null
        val times = ArrayList<Long>(); val dets = ArrayList<List<Det>>(); val frames = ArrayList<File?>()
        dj.readLines().forEachIndexed { i, line ->
            if (line.isBlank()) return@forEachIndexed
            val o = JSONObject(line)
            times += o.getLong("t_ms")
            dets += (0 until o.getJSONArray("dets").length()).map {
                val d = o.getJSONArray("dets").getJSONObject(it)
                Det(d.optInt("cls", 0), d.getDouble("score").toFloat(), d.getDouble("x1").toFloat(),
                    d.getDouble("y1").toFloat(), d.getDouble("x2").toFloat(), d.getDouble("y2").toFloat())
            }
            val f = File(dir, "frames/%06d.jpg".format(i))
            frames += if (f.exists()) f else null
        }
        val tele = ArrayList<Triple<Long, Double, Double>>()
        File(dir, "telemetry.jsonl").takeIf { it.exists() }?.readLines()?.forEach { line ->
            if (line.isBlank()) return@forEach
            val o = JSONObject(line)
            tele += Triple(o.getLong("t_ms"), o.getDouble("yaw_deg"), o.getDouble("gimbal_pitch_deg"))
        }
        val gt = ArrayList<Gt>()
        File(dir, "gt.jsonl").takeIf { it.exists() }?.readLines()?.forEach { line ->
            if (line.isBlank()) return@forEach
            val o = JSONObject(line)
            val box = if (o.has("box")) {
                val b = o.getJSONArray("box")
                Det(0, 1f, b.getDouble(0).toFloat(), b.getDouble(1).toFloat(), b.getDouble(2).toFloat(), b.getDouble(3).toFloat())
            } else {
                val xy = o.getJSONArray("target_xy")
                val x = xy.getDouble(0).toFloat(); val y = xy.getDouble(1).toFloat()
                Det(0, 1f, x - 0.1f, y - 0.175f, x + 0.1f, y + 0.175f)      // 0.2 x 0.35 nominal person
            }
            gt += Gt(o.getLong("t_ms"), box)
        }
        return Clip(times, dets, frames, tele.sortedBy { it.first }, gt.sortedBy { it.tMs })
    }

    /** Unwrapped angular rates around tMs from the telemetry log (nearest bracketing sample pair). */
    fun rateAt(tele: List<Triple<Long, Double, Double>>, tMs: Long): Pair<Double, Double> {
        if (tele.size < 2) return Pair(0.0, 0.0)
        var i = tele.indexOfLast { it.first <= tMs }
        if (i < 0) i = 0
        if (i >= tele.size - 1) i = tele.size - 2
        val a = tele[i]; val b = tele[i + 1]
        val dt = (b.first - a.first) / 1000.0
        if (dt <= 0.0 || dt > 2.0) return Pair(0.0, 0.0)
        var dyaw = b.second - a.second
        if (dyaw > 180) dyaw -= 360.0; if (dyaw < -180) dyaw += 360.0
        return Pair(dyaw / dt, (b.third - a.third) / dt)
    }

    fun gtAt(gt: List<Gt>, tMs: Long): Det? {
        var best: Gt? = null; var bd = Long.MAX_VALUE
        for (g in gt) { val d = Math.abs(g.tMs - tMs); if (d < bd) { bd = d; best = g } }
        return if (best != null && bd <= 500) best.box else null
    }

    private fun claims(box: Det, gtBox: Det): Boolean {
        if (Yolox.iou(box, gtBox) >= 0.25f) return true
        val cx = box.cx; val cy = box.cy
        return cx >= gtBox.x1 && cx <= gtBox.x2 && cy >= gtBox.y1 && cy <= gtBox.y2
    }

    /** Core replay loop shared by the env-gated clip test and the synthetic fixture test. */
    fun replay(times: List<Long>, dets: List<List<Det>>, frameAt: (Int) -> RgbFrame?,
               rates: (Long) -> Pair<Double, Double>, gt: List<Gt>,
               gateName: String = "none",
               gateFor: ((Int, RgbFrame?) -> AppearanceGate?)? = null,
               onStep: ((Int, RgbFrame?, List<Track>) -> Unit)? = null): Metrics {
        val tracker = Tracker()
        var prevGray: CameraMotion.Gray? = null
        var prevT = 0L
        var camTotal = 0L; var flowFrames = 0
        val overlapIds = HashSet<Int>()                       // ids whose box ever overlapped GT (= target ids)
        val firstSeenOverlap = HashMap<Int, Boolean>()        // id -> first sighting overlapped GT
        var wrongLock = 0
        for (i in times.indices) {
            val t = times[i]
            val f = frameAt(i)
            // frame tMs comes from the clip timeline (jpg mtime is second-granular and useless as a clock)
            val gray = f?.let { CameraMotion.gray(it) }
            val pg = prevGray
            val cam = if (pg != null && gray != null) {
                val r = rates(t)
                val t0 = System.nanoTime()
                CameraMotion.estimateGray(pg, gray, t - prevT, r.first, r.second).also { camTotal += System.nanoTime() - t0 }
            } else CamMotion.NONE
            if (cam.source == CamMotion.Source.Flow) flowFrames++
            if (gray != null) { prevGray = gray; prevT = t }
            val gate = gateFor?.invoke(i, f)
            val seen = tracker.update(dets[i], t, cam, gate)
            onStep?.invoke(i, f, seen)
            val g = gtAt(gt, t)
            if (g != null) for (tr in seen) {
                if (firstSeenOverlap[tr.id] == null) firstSeenOverlap[tr.id] = claims(tr.box, g)   // first sighting vs GT NOW
                if (claims(tr.box, g)) {
                    overlapIds += tr.id
                    if (firstSeenOverlap[tr.id] != true) wrongLock++
                }
            }
        }
        return Metrics(times.size, overlapIds.size, wrongLock,
            if (times.isEmpty()) 0.0 else camTotal.toDouble() / times.size / 1e6, flowFrames, gateName)
    }

    // ---- jpg IO through reflection (see kdoc) ----
    fun readFrame(f: File): RgbFrame? {
        return try {
            val imageIO = Class.forName("javax.imageio.ImageIO")
            val img = imageIO.getMethod("read", File::class.java).invoke(null, f) ?: return null
            val w = img.javaClass.getMethod("getWidth").invoke(img) as Int
            val h = img.javaClass.getMethod("getHeight").invoke(img) as Int
            val px = IntArray(w * h)
            img.javaClass.getMethod("getRGB", Int::class.java, Int::class.java, Int::class.java, Int::class.java, IntArray::class.java, Int::class.java, Int::class.java)
                .invoke(img, 0, 0, w, h, px, 0, w)
            RgbFrame(w, h, px, 0L)
        } catch (e: Throwable) { null }
    }

    fun writeFrameJpg(argb: IntArray, w: Int, h: Int, out: File): Boolean = try {
        val bClass = Class.forName("java.awt.image.BufferedImage")
        val img = bClass.getConstructor(Int::class.javaPrimitiveType, Int::class.javaPrimitiveType, Int::class.javaPrimitiveType)
            .newInstance(w, h, 1)                                 // TYPE_INT_RGB
        bClass.getMethod("setRGB", Int::class.java, Int::class.java, Int::class.java, Int::class.java, IntArray::class.java, Int::class.java, Int::class.java)
            .invoke(img, 0, 0, w, h, argb, 0, w)
        Class.forName("javax.imageio.ImageIO")
            .getMethod("write", Class.forName("java.awt.image.RenderedImage"), String::class.java, File::class.java)
            .invoke(null, img, "jpg", out) as Boolean
    } catch (e: Throwable) { false }
}

/**
 * TEST-ONLY desktop-ONNX re-id gate for the replay harness (env TRK_REID_ONNX). Mirrors ReIdNet + ReIdPre
 * normalisation but via reflection so it never collides at compile time with the app's onnxruntime-android jar.
 * Returns null if the runtime or model cannot be loaded (harness then runs without a gate).
 */
class DesktopReidGate(path: String) : AppearanceGate {
    @Volatile var frame: RgbFrame? = null
    private val envObj: Any
    private val sessionObj: Any
    private val createTensorM: java.lang.reflect.Method
    private val runM: java.lang.reflect.Method
    private val getValueM: java.lang.reflect.Method
    private val buf = FloatArray(3 * ReIdPre.W * ReIdPre.H)

    init {
        val envCls = Class.forName("ai.onnxruntime.OrtEnvironment")
        envObj = envCls.getMethod("getEnvironment").invoke(null)
        sessionObj = envCls.getMethod("createSession", ByteArray::class.java)
            .invoke(envObj, File(path).readBytes())
        createTensorM = Class.forName("ai.onnxruntime.OnnxTensor")
            .getMethod("createTensor", envCls, FloatBuffer::class.java, LongArray::class.java)
        runM = sessionObj.javaClass.getMethod("run", Map::class.java)
        getValueM = Class.forName("ai.onnxruntime.NamedOnnxValue").getMethod("getValue")
    }

    fun embed(f: RgbFrame, d: Det): FloatArray? {
        return try {
            val data = ReIdPre.cropChw(f, d, buf) ?: return null
            val tensor = createTensorM.invoke(null, envObj, FloatBuffer.wrap(data),
                longArrayOf(1L, 3L, ReIdPre.H.toLong(), ReIdPre.W.toLong()))
            val result = runM.invoke(sessionObj, mapOf("images" to tensor))
            val node = result.javaClass.getMethod("get", Int::class.javaPrimitiveType).invoke(result, 0)
            val raw = getValueM.invoke(node) as Array<FloatArray>
            val e = raw[0].copyOf()
            var n = 0f; for (x in e) n += x * x
            n = kotlin.math.sqrt(n); if (n > 1e-9f) for (i in e.indices) e[i] /= n
            try { (tensor as AutoCloseable).close() } catch (_: Throwable) {}
            try { (result as AutoCloseable).close() } catch (_: Throwable) {}
            e
        } catch (e: Throwable) { null }
    }

    override fun sameAsLost(trackEmb: FloatArray?, det: Det): Boolean {
        val f = frame ?: return false
        if (trackEmb == null) return false
        val e = embed(f, det) ?: return false
        if (e.size != trackEmb.size) return false
        return ReID.similarity(trackEmb, e) >= ReID.matchMinFor(trackEmb)
    }
}
