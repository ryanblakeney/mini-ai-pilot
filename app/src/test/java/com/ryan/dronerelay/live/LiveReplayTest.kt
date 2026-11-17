package com.ryan.dronerelay.live

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import com.ryan.dronerelay.Telemetry
import com.ryan.dronerelay.pilot.map.VoxelKeys
import org.json.JSONObject
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.awt.image.BufferedImage
import java.io.File
import java.nio.FloatBuffer
import javax.imageio.ImageIO

/**
 * INT-1 offline replay of a REC-1 recording through the REAL live pipeline (phone ONNX depth model on the JVM, PARALLAX-2 on the gray frames,
 * scale fit, live grid, shadow planner). Env-gated (skipped in normal runs):
 *   LIVE_REPLAY_DIR=~/dji-relay-logs/flights/flight_20261117_143609   (the .jsonl next to the frames dir of the same name)
 *   LIVE_REPLAY_OUT=/path/summary.txt   LIVE_REPLAY_HZ=2   LIVE_REPLAY_MAX=400
 * The measured ms are JVM-on-sable numbers, NOT the Fold 7.
 */
class LiveReplayTest {
    private val W = 448; private val H = 252

    @Test fun replayRecording() {
        val dirEnv = System.getenv("LIVE_REPLAY_DIR"); assumeTrue("LIVE_REPLAY_DIR not set", dirEnv != null)
        val flightDir = File(dirEnv!!.replace("~", System.getProperty("user.home")))
        val jsonl = File(flightDir.parentFile, flightDir.name + ".jsonl"); assumeTrue("missing ${jsonl}", jsonl.exists())
        val model = File("src/main/assets/models/depth_anything_v2_small_q.onnx"); assumeTrue("model missing", model.exists())
        val hz = (System.getenv("LIVE_REPLAY_HZ") ?: "2").toDouble(); val maxDepth = (System.getenv("LIVE_REPLAY_MAX") ?: "400").toInt()
        val outFile = File(System.getenv("LIVE_REPLAY_OUT") ?: "build/live_replay_summary.txt")

        val env = OrtEnvironment.getEnvironment()
        val session = env.createSession(model.readBytes(), OrtSession.SessionOptions().apply { setIntraOpNumThreads(4) })
        val mean = floatArrayOf(0.485f, 0.456f, 0.406f); val std = floatArrayOf(0.229f, 0.224f, 0.225f)
        val data = FloatArray(3 * W * H)
        fun depth(img: BufferedImage): Pair<FloatArray, Long> {
            val t0 = System.nanoTime()
            // phone path: 960x540 jpg -> 640x360 RGB frame (area average) -> nearest to 448x252
            val small = BufferedImage(640, 360, BufferedImage.TYPE_INT_RGB).also { b -> val g = b.createGraphics(); g.setRenderingHint(java.awt.RenderingHints.KEY_INTERPOLATION, java.awt.RenderingHints.VALUE_INTERPOLATION_BILINEAR); g.drawImage(img, 0, 0, 640, 360, null); g.dispose() }
            val plane = W * H
            for (y in 0 until H) { val sy = y * 360 / H; for (x in 0 until W) { val p = small.getRGB(x * 640 / W, sy); val i = y * W + x
                data[i] = (((p shr 16) and 0xFF) / 255f - mean[0]) / std[0]; data[plane + i] = (((p shr 8) and 0xFF) / 255f - mean[1]) / std[1]; data[2 * plane + i] = ((p and 0xFF) / 255f - mean[2]) / std[2] } }
            OnnxTensor.createTensor(env, FloatBuffer.wrap(data), longArrayOf(1, 3, H.toLong(), W.toLong())).use { t ->
                session.run(mapOf("pixel_values" to t)).use { r ->
                    @Suppress("UNCHECKED_CAST") val d = (r[0].value as Array<Array<FloatArray>>)[0]
                    val flat = FloatArray(W * H); for (y in 0 until H) System.arraycopy(d[y], 0, flat, y * W, W)
                    return flat to (System.nanoTime() - t0) / 1_000_000 } }
        }
        fun gray(img: BufferedImage): ByteArray { val o = ByteArray(320 * 180); for (y in 0 until 180) for (x in 0 until 320) { val p = img.getRGB(x * img.width / 320, y * img.height / 180)
            o[y * 320 + x] = (0.299 * ((p shr 16) and 255) + 0.587 * ((p shr 8) and 255) + 0.114 * (p and 255)).toInt().toByte() }; return o }

        val mapper = LiveMapper(LiveConfig(minGrayFrames = 4, parallaxWindowMs = 900L))   // recording has frames at 5 Hz (the phone grabs ~10 Hz): wider window
        val depthMs = ArrayList<Long>(); val total = ArrayList<Long>(); val gridMs = ArrayList<Long>(); val scaleMs = ArrayList<Long>(); val planMs = ArrayList<Long>()
        var mapped = 0; var unscaled = 0; var brake = 0; var decisions = 0; var noBackup = 0
        val clear = ArrayList<Float>(); val fitsA = ArrayList<Float>(); val sources = HashMap<String, Int>(); val parRuns = ArrayList<ParallaxRun>()
        val path = ArrayList<FloatArray>(); val behaviours = HashMap<String, Int>(); val pitchGimbal = ArrayList<String>()
        var lastDepthT = 0L; var lastGrayT = 0L; var lastParT = 0L; var nDepth = 0; var lastNav: NavSample? = null; var firstAlt = Double.NaN
        jsonl.useLines { lines -> for (ln in lines) {
            if (nDepth >= maxDepth) break
            val j = runCatching { JSONObject(ln) }.getOrNull() ?: continue
            val t = j.optLong("t")
            when (j.optString("k")) {
                "t" -> mapper.onTelemetry(Telemetry(t, "rec", j.getDouble("pitch"), j.getDouble("roll"), j.getDouble("yaw"), j.getDouble("lat"), j.getDouble("lon"), j.getDouble("alt"),
                    j.getDouble("vn"), j.getDouble("ve"), j.getDouble("vd"), j.getInt("batt"), j.getDouble("gimbal"), j.getBoolean("flying"), j.getInt("sats"),
                    ultrasonicM = if (j.isNull("us") || !j.has("us")) Double.NaN else j.getDouble("us"), ultrasonicUsed = j.optBoolean("usu", false)))
                "f" -> {
                    val img = File(flightDir, File(j.getString("img")).name); if (!img.exists()) continue
                    if (t - lastGrayT >= 100) { lastGrayT = t; mapper.onGray(t, gray(ImageIO.read(img))) }
                    if (t - lastParT >= 1000) { lastParT = t; mapper.parallaxStep(t)?.let { parRuns += it } }
                    if (t - lastDepthT >= (1000 / hz).toLong() && j.optDouble("alt") > 0.5) {
                        lastDepthT = t; nDepth++
                        val (d, ms) = depth(ImageIO.read(img)); depthMs += ms; mapper.lastDepthMs = ms
                        val r = mapper.onDisparity(d, t)
                        if (System.getenv("LIVE_REPLAY_DIAG") != null && nDepth % 10 == 0) { val sd = d.sorted(); println("DIAG t=$t disp p2=%.2f p50=%.2f p98=%.2f".format(sd[sd.size / 50], sd[sd.size / 2], sd[sd.size * 98 / 100]) + " fit=" + r?.first?.fit?.let { "a=%.4f b=%.4f n=%d res=%.2f".format(it.a, it.b, it.n, it.relResid) } + " src=" + r?.first?.groundSource + " alt=" + r?.first?.pose?.altM) }
                        if (r != null) { val u = r.first; total += u.stage.total; scaleMs += u.stage.scale
                            if (u.unscaled) unscaled++ else { mapped++; gridMs += u.stage.grid; u.fit?.let { fitsA += it.a } }
                            if (u.stage.plan > 0) planMs += u.stage.plan
                            sources.merge(u.groundSource, 1, Int::plus); lastNav = u.pose; u.pose?.let { path += floatArrayOf(it.north, it.east, it.down) }
                            if (nDepth % 25 == 0) pitchGimbal += "t=${t} pitch=${"%.1f".format(u.pose?.pitchDeg)} gimbal=${"%.1f".format(u.pose?.gimbalPitchDeg)} alt=${"%.1f".format(u.pose?.altM)}"
                        }
                        mapper.lastDecision?.let { d2 -> if (d2.tMs == t) { decisions++; if (d2.wouldBrake) brake++; if (!d2.backupSafe) noBackup++; if (d2.clearanceAheadM.isFinite()) clear += d2.clearanceAheadM; behaviours.merge(d2.behavior.name, 1, Int::plus) } }
                    }
                }
            }
        } }
        session.close()

        // ---- final map statistics
        val nowT = mapper.history.latest()?.tMs ?: 0L
        val keys = mapper.grid.occupiedKeys(nowT, 1); val c = mapper.grid.cfg.cell
        var maxRange = 0f; var maxUp = -99f; var nearPhantom = 0; var phantomZone = 0
        val farCells = ArrayList<Float>()
        for (k in keys) { val n = (VoxelKeys.idxN(k) + 0.5f) * c; val e = (VoxelKeys.idxE(k) + 0.5f) * c; val up = -(VoxelKeys.idxD(k) + 0.5f) * c
            var best = Float.MAX_VALUE; for (p in path) { val dd = Math.hypot((n - p[0]).toDouble(), (e - p[1]).toDouble()).toFloat(); if (dd < best) best = dd }
            maxRange = maxOf(maxRange, best); maxUp = maxOf(maxUp, up)
            if (best <= 5f) { phantomZone++; if (up in 1f..6f) nearPhantom++ } }
        fun med(v: List<Long>) = if (v.isEmpty()) -1 else v.sorted()[v.size / 2]
        fun p95(v: List<Long>) = if (v.isEmpty()) -1 else v.sorted()[(v.size * 0.95).toInt().coerceAtMost(v.size - 1)]
        val sb = StringBuilder()
        sb.appendLine("INT-1 live replay: ${jsonl.name}  depth frames $nDepth at ~$hz Hz  (JVM on sable CPU, NOT the Fold 7)")
        sb.appendLine("mapped $mapped  unscaled $unscaled  ground sources $sources")
        sb.appendLine("ms per stage (median / p95): depth(model) ${med(depthMs)}/${p95(depthMs)}  scale ${med(scaleMs)}/${p95(scaleMs)}  grid ${med(gridMs)}/${p95(gridMs)}  plan ${med(planMs)}/${p95(planMs)}  total(no model) ${med(total)}/${p95(total)}")
        sb.appendLine("scale fit a: n=${fitsA.size} median ${if (fitsA.isEmpty()) "-" else "%.3f".format(fitsA.sorted()[fitsA.size / 2])} min ${if (fitsA.isEmpty()) "-" else "%.3f".format(fitsA.minOrNull())} max ${if (fitsA.isEmpty()) "-" else "%.3f".format(fitsA.maxOrNull())}")
        sb.appendLine("parallax runs ${parRuns.size}: points median ${if (parRuns.isEmpty()) "-" else parRuns.map { it.points }.sorted()[parRuns.size / 2]} pairs median ${if (parRuns.isEmpty()) "-" else parRuns.map { it.pairs }.sorted()[parRuns.size / 2]} ms median ${med(parRuns.map { it.ms })} p95 ${p95(parRuns.map { it.ms })}")
        sb.appendLine("final map: occupied (speckle-filtered) ${keys.size}, farthest cell from the flight path ${"%.1f".format(maxRange)} m, highest cell ${"%.1f".format(maxUp)} m above take-off")
        sb.appendLine("phantom check: occupied cells within 5 m of the flight path $phantomZone, of them 1-6 m above take-off level $nearPhantom (the unfiltered MAP-1 replay had 351 / 30 within 3 m)")
        sb.appendLine("shadow planner: $decisions decisions, WOULD BRAKE $brake, no safe backup $noBackup, behaviours $behaviours, clearance ahead median ${if (clear.isEmpty()) "none" else "%.1f".format(clear.sorted()[clear.size / 2])} m (n=${clear.size})")
        sb.appendLine("pitch / gimbal samples: " + pitchGimbal.take(8).joinToString(" | "))
        outFile.parentFile?.mkdirs(); outFile.writeText(sb.toString()); println(sb)
    }
}
