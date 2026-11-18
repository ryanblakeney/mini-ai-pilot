package com.ryan.dronerelay.live

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import com.ryan.dronerelay.Telemetry
import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.awt.image.BufferedImage
import java.io.File
import java.nio.FloatBuffer
import javax.imageio.ImageIO

/**
 * MS-7 replay validation: replays flight_20261117_133851 through the REAL live pipeline (phone ONNX on the JVM, same plumbing as
 * [LiveReplayTest]) with MS-0's exact anchor recipe injected as source 3 through the [ModelAnchor] seam: at every anchor frame the
 * hyp model claims 3-8 m at known pixels (ms7_pix.json, produced by ms7_prep_pix.py from ms0/anchor/W*.json.work + COLMAP +
 * motion scales); the harness feeds (phone disp at those px, 1/claim) pairs. MS-0 says those claims are 0.19-0.34x of truth, so the
 * 15 % fuse gate must NEVER let "model" into agree — and on this gimbal-0 flight (ground source legitimately gated out, jsonl has
 * gimbal 0.0 and no us fields) that means those frames go UNSCALED rather than trusting the model.
 *
 * Env-gated (skipped in normal runs):
 *   LIVE_REPLAY_DIR=~/dji-relay-logs/flights/flight_20261117_133851
 *   LIVE_REPLAY_MS7_PIX=<ms7_pix.json>   LIVE_REPLAY_MS7_OUT=<dir>   LIVE_REPLAY_HZ=2   LIVE_REPLAY_MAX=1200
 * Outputs <OUT>/ms7_replay.jsonl (per processed frame: sf decision + stage ms + zPhone on anchor frames) and <OUT>/ms7_summary.txt.
 * The measured ms are JVM-on-sable numbers, NOT the Fold 7.
 */
class Ms7ReplayTest {
    private val W = 448; private val H = 252
    private class AnchorFrame(val window: String, val idx: IntArray, val claim: FloatArray)

    @Test fun replayWithModelAnchor() {
        val dirEnv = System.getenv("LIVE_REPLAY_DIR"); assumeTrue("LIVE_REPLAY_DIR not set", dirEnv != null)
        val pixEnv = System.getenv("LIVE_REPLAY_MS7_PIX"); assumeTrue("LIVE_REPLAY_MS7_PIX not set", pixEnv != null)
        val outEnv = System.getenv("LIVE_REPLAY_MS7_OUT"); assumeTrue("LIVE_REPLAY_MS7_OUT not set", outEnv != null)
        val flightDir = File(dirEnv!!.replace("~", System.getProperty("user.home")))
        val jsonl = File(flightDir.parentFile, flightDir.name + ".jsonl"); assumeTrue("missing ${jsonl}", jsonl.exists())
        val model = File("src/main/assets/models/depth_anything_v2_small_q.onnx"); assumeTrue("model missing", model.exists())
        val pixFile = File(pixEnv!!.replace("~", System.getProperty("user.home"))); assumeTrue("missing $pixFile", pixFile.exists())
        val outDir = File(outEnv!!.replace("~", System.getProperty("user.home"))); outDir.mkdirs()
        val hz = (System.getenv("LIVE_REPLAY_HZ") ?: "2").toDouble()
        val maxDepth = (System.getenv("LIVE_REPLAY_MAX") ?: "1200").toInt()

        // ---- MS-0 anchor map: tMs -> (window, phone-grid pixel indices, model claim metres)
        val anchors = HashMap<Long, AnchorFrame>()
        val pix = JSONObject(pixFile.readText())
        for (win in pix.keys()) {
            val frames = pix.getJSONObject(win)
            for (tStr in frames.keys()) {
                val fr = frames.getJSONObject(tStr)
                val px = fr.getJSONArray("px"); val cl = fr.getJSONArray("claim_m")
                val idx = IntArray(px.length()) { px.getJSONArray(it).getInt(1) * W + px.getJSONArray(it).getInt(0) }
                val claim = FloatArray(cl.length()) { cl.getFloat(it) }
                anchors[tStr.toLong()] = AnchorFrame(win, idx, claim)
            }
        }
        println("MS7 anchors: ${anchors.size} frames " + anchors.values.groupingBy { it.window }.eachCount())

        val env = OrtEnvironment.getEnvironment()
        val session = env.createSession(model.readBytes(), OrtSession.SessionOptions().apply { setIntraOpNumThreads(4) })
        val mean = floatArrayOf(0.485f, 0.456f, 0.406f); val std = floatArrayOf(0.229f, 0.224f, 0.225f)
        val data = FloatArray(3 * W * H)
        fun depth(img: BufferedImage): Pair<FloatArray, Long> {   // identical preprocessing to LiveReplayTest
            val t0 = System.nanoTime()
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

        // source 3 seam: at anchor frames, (phone disp at the MS-0 claim px, 1/claim_m), uniform cap 150; empty elsewhere
        val modelAnchor = ModelAnchor { disp, tMs ->
            val a = anchors[tMs] ?: return@ModelAnchor emptyList()
            if (a.idx.isEmpty()) return@ModelAnchor emptyList()
            val m = minOf(a.idx.size, 150); val step = a.idx.size.toFloat() / m
            List(m) { val j = (it * step).toInt(); DispPair(disp[a.idx[j]], 1f / a.claim[j]) }
        }
        val mapper = LiveMapper(LiveConfig(minGrayFrames = 4, parallaxWindowMs = 900L), modelAnchor = modelAnchor)

        val recs = ArrayList<String>()
        val depthMs = ArrayList<Long>(); val scaleMs = ArrayList<Long>(); val gridMs = ArrayList<Long>(); val totalMs = ArrayList<Long>()
        val chosenHist = HashMap<String, Int>(); val sModelVals = ArrayList<Float>(); val sModelRatio = ArrayList<Double>()
        var mapped = 0; var unscaled = 0; var modelInAgree = 0; var noPose = 0; var anchorFramesSeen = 0; var anchorPairsFed = 0
        var noneNoSource = 0; var noneDisagree = 0; var modelUncorroborated = 0
        var lastDepthT = 0L; var lastGrayT = 0L; var lastParT = 0L; var nDepth = 0
        val fTs = ArrayList<Long>(); val teleTs = ArrayList<Long>()
        jsonl.useLines { lines -> for (ln in lines) {
            if (nDepth >= maxDepth) break
            val j = runCatching { JSONObject(ln) }.getOrNull() ?: continue
            val t = j.optLong("t")
            when (j.optString("k")) {
                "t" -> { teleTs += t
                    mapper.onTelemetry(Telemetry(t, "rec", j.getDouble("pitch"), j.getDouble("roll"), j.getDouble("yaw"), j.getDouble("lat"), j.getDouble("lon"), j.getDouble("alt"),
                        j.getDouble("vn"), j.getDouble("ve"), j.getDouble("vd"), j.getInt("batt"), j.getDouble("gimbal"), j.getBoolean("flying"), j.getInt("sats"),
                        ultrasonicM = if (j.isNull("us") || !j.has("us")) Double.NaN else j.getDouble("us"), ultrasonicUsed = j.optBoolean("usu", false))) }
                "f" -> { fTs += t
                    val img = File(flightDir, File(j.getString("img")).name); if (!img.exists()) continue
                    if (t - lastGrayT >= 100) { lastGrayT = t; mapper.onGray(t, gray(ImageIO.read(img))) }
                    if (t - lastParT >= 1000) { lastParT = t; mapper.parallaxStep(t) }
                    val isAnchor = anchors.containsKey(t)
                    if (isAnchor || (t - lastDepthT >= (1000 / hz).toLong() && j.optDouble("alt") > 0.5)) {
                        lastDepthT = t; nDepth++; if (isAnchor) anchorFramesSeen++
                        val (d, ms) = depth(ImageIO.read(img)); depthMs += ms; mapper.lastDepthMs = ms
                        val r = mapper.onDisparity(d, t)
                        val rec = JSONObject().put("t", t)
                        if (r == null) { noPose++; rec.put("mapped", false).put("note", "no pose") }
                        else {
                            val u = r.first; val dec = u.scaleDecision!!
                            totalMs += u.stage.total; scaleMs += u.stage.scale
                            if (u.stage.grid > 0) gridMs += u.stage.grid
                            if (u.unscaled) unscaled++ else mapped++
                            chosenHist.merge(dec.chosen, 1, Int::plus)
                            if (dec.chosen == "none") { if (dec.uncorroborated) modelUncorroborated++ else { val act = listOfNotNull(dec.sGround, dec.sParallax, dec.sModel).size; if (act >= 2) noneDisagree++ else noneNoSource++ } }
                            if (dec.agreed.contains(ScaleFuse.MODEL)) modelInAgree++
                            dec.sModel?.let { mv -> sModelVals += mv; dec.sParallax?.let { sp -> if (sp > 0f) sModelRatio += mv.toDouble() / sp } }
                            rec.put("sf", JSONObject(dec.json())).put("scaleMs", u.stage.scale).put("gridMs", u.stage.grid)
                                .put("depthMs", ms).put("mapped", !u.unscaled)
                            if (isAnchor) {
                                val a = anchors[t]!!
                                if (a.idx.isNotEmpty()) anchorPairsFed++
                                rec.put("anchor", true).put("window", a.window)
                                val zp = JSONArray(); val fit = u.fit
                                for (ix in a.idx) { val z = if (fit == null) Float.NaN else fit.zOf(d[ix]); zp.put(if (z.isFinite()) z.toDouble() else JSONObject.NULL) }
                                rec.put("zPhone", zp)
                            }
                        }
                        recs += rec.toString()
                    }
                }
            }
        } }
        session.close()

        fun med(v: List<Long>) = if (v.isEmpty()) -1 else v.sorted()[v.size / 2]
        fun p95(v: List<Long>) = if (v.isEmpty()) -1 else v.sorted()[(v.size * 0.95).toInt().coerceAtMost(v.size - 1)]
        fun fmed(v: List<Float>) = if (v.isEmpty()) "-" else "%.2f".format(v.sorted()[v.size / 2])
        val sb = StringBuilder()
        sb.appendLine("MS-7 replay: ${jsonl.name}  depth frames processed $nDepth at ~$hz Hz (anchor frames always processed: $anchorFramesSeen/${anchors.size} seen)  — JVM on sable CPU, NOT the Fold 7")
        val fps = if (fTs.size > 1) "%.2f".format((fTs.size - 1) * 1000.0 / (fTs.last() - fTs.first())) else "-"
        val tps = if (teleTs.size > 1) "%.2f".format((teleTs.size - 1) * 1000.0 / (teleTs.last() - teleTs.first())) else "-"
        sb.appendLine("measured rates: frames $fps Hz over ${if (fTs.size > 1) "%.0f".format((fTs.last() - fTs.first()) / 1000.0) else "-"} s (${fTs.size} f-lines), telemetry $tps Hz (${teleTs.size} lines)")
        sb.appendLine("this flight: gimbal 0.0 throughout, no us/usok fields -> ground scale source legitimately gated out (MS-2 -20 gimbal footage validates source 2 later)")
        sb.appendLine("processed frames: mapped $mapped  unscaled $unscaled  no-pose $noPose  chosen-source histogram $chosenHist")
        sb.appendLine("GATE PROOF (MS-7b rule): frames where \"model\" appears in agree = $modelInAgree (expected 0: a model-only agreement is now marked uncorroborated instead of adopted). model pairs fed on $anchorPairsFed anchor frames (cap 150 uniform).")
        sb.appendLine("unscaled-by-cause: no active source $noneNoSource, model-only uncorroborated $modelUncorroborated, >=2 active disagreeing $noneDisagree. parallax source fit active on ${chosenHist["parallax"] ?: 0} alone + shared frames — see jsonl sp fields.")
        sb.appendLine("sModel (metres the hyp claims at ref disp): n=${sModelVals.size} median ${fmed(sModelVals)}; sModel/sParallax ratio median ${if (sModelRatio.isEmpty()) "-" else "%.3f".format(sModelRatio.sorted()[sModelRatio.size / 2])} (expect ~0.2-0.4x of parallax)")
        sb.appendLine("stage ms median/p95 — depth(model) ${med(depthMs)}/${p95(depthMs)}  scale ${med(scaleMs)}/${p95(scaleMs)}  grid ${med(gridMs)}/${p95(gridMs)}  total(no model) ${med(totalMs)}/${p95(totalMs)}   [JVM on sable CPU, NOT the Fold 7]")
        File(outDir, "ms7_replay.jsonl").writeText(recs.joinToString("\n") + "\n")
        File(outDir, "ms7_summary.txt").writeText(sb.toString()); println(sb)
    }
}
