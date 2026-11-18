package com.ryan.dronerelay.parallax

import com.ryan.dronerelay.Telemetry
import com.ryan.dronerelay.live.PoseHistory
import org.json.JSONObject
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.awt.image.BufferedImage
import java.io.File
import javax.imageio.ImageIO
import kotlin.math.tan

/**
 * JVM replay of a REAL flight recording through the exact window selection LiveMapper.parallaxStep does
 * (LiveConfig defaults: grayW=320 grayH=180 hFovDeg=73.7 parallaxWindowMs=700 minGrayFrames=5, PoseHistory videoLagMs=200).
 * Written because 0.15.5-0.15.7 ran 0 pts / 0 ms on EVERY phone window: System.getProperty("parallax2.*") is null on
 * Android (never on the Gradle test JVM, which materialises '' — build.gradle), the bare null receiver threw NPE inside
 * estimate(), and parallaxStep's runCatching swallowed it forever. Phase A is the regression test: the estimator must
 * run on real footage with the properties CLEARED (the phone condition) and produce points.
 *
 * Chronological replay like LiveReplayTest (telemetry + frames fed in arrival order: PoseHistory is a 400-sample ring).
 * Env-gated (skipped in normal runs):
 *   PARALLAX_FIELD_FLIGHT=~/dji-relay-logs/flights/flight_20261118_135340   (frames dir; the .jsonl sits next to it, same stem)
 *   PARALLAX_FIELD_FULL=1   additionally run Phase B: every window over the whole flight (~10-15 min on sable x86)
 * The measured ms are JVM-on-sable numbers, NOT the Fold 7.
 */
class ParallaxFieldReplayTest {
    // LiveMapper.LiveConfig defaults + PoseHistory default lag (read live so a cfg change breaks loudly here)
    private val grayW = com.ryan.dronerelay.live.LiveConfig().grayW
    private val grayH = com.ryan.dronerelay.live.LiveConfig().grayH
    private val hFovDeg = com.ryan.dronerelay.live.LiveConfig().hFovDeg
    private val parallaxWindowMs = com.ryan.dronerelay.live.LiveConfig().parallaxWindowMs
    private val minGrayFrames = com.ryan.dronerelay.live.LiveConfig().minGrayFrames
    private val lag = PoseHistory().videoLagMs

    /** One window as parallaxStep prepared it (frames decoded, poses converted, intrinsics from the gimbal pose). */
    private class Win(val t: Long, val frames: List<GrayFrame>, val poses: List<PoseSample>, val intr: Intrinsics)

    private class Ev(val t: Long, val j: JSONObject)

    private fun load(dirEnv: String): Pair<File, List<Ev>> {
        val framesDir = File(dirEnv.replace("~", System.getProperty("user.home")))
        val jsonl = File(framesDir.parentFile, framesDir.name + ".jsonl"); assumeTrue("missing $jsonl", jsonl.exists())
        val evs = ArrayList<Ev>()
        jsonl.useLines { lines -> for (ln in lines) {
            val j = runCatching { JSONObject(ln) }.getOrNull() ?: continue
            if (j.optString("k") == "t" || j.optString("k") == "f" || j.optString("k") == "e") evs += Ev(j.optLong("t"), j)
        } }
        evs.sortBy { it.t }   // the recorder interleaves streams; the replay drives one clock
        assumeTrue("no frames in $framesDir", evs.count { it.j.optString("k") == "f" } > 100)
        return framesDir to evs
    }

    /** BT.601 luma at cfg.gray size (LiveReplayTest.gray / LiveMapper.onGray parity: nearest sample of the recorded jpg). */
    private fun gray(img: BufferedImage): ByteArray {
        val o = ByteArray(grayW * grayH)
        for (y in 0 until grayH) for (x in 0 until grayW) { val p = img.getRGB(x * img.width / grayW, y * img.height / grayH)
            o[y * grayW + x] = (0.299 * ((p shr 16) and 255) + 0.587 * ((p shr 8) and 255) + 0.114 * (p and 255)).toInt().toByte() }
        return o
    }

    /** The phone condition: none of the parallax2.* knobs exist in Android's system properties. */
    private fun clearPhoneKnobs() {
        System.clearProperty("parallax2.timing"); System.clearProperty("parallax2.debug")
        System.clearProperty("parallax2.forceFallback"); System.clearProperty("parallax2.dumpTracks")
    }

    /** LiveMapper.parallaxStep pair gates (conf >= 1.0, dist 1.5..40 m); no logged depth here so no DispPair half. */
    private fun pairs(pts: List<ParallaxPoint>) = pts.count { it.confidence >= 1.0 && it.distM.isFinite() && it.distM in 1.5..40.0 }

    /**
     * Chronological replay: feed k:"t" into PoseHistory and k:"f" (decoded once) into the onGray retention deque
     * (60 frames / 4000 ms), run a 1 Hz snapshot grid; a snapshot s runs the estimator once s + window + 100 <= now
     * and the minGrayFrames / >=3-pose gates pass. `handle` returns false to stop the replay early.
     */
    private fun replay(framesDir: File, evs: List<Ev>, handle: (Win) -> Boolean) {
        val pos = PoseHistory()
        val grayBuf = ArrayDeque<Pair<Long, ByteArray>>()
        var nextSnap = -1L
        fun drain(now: Long): Boolean {
            while (nextSnap >= 0 && nextSnap + parallaxWindowMs + 100 <= now) {
                val s = nextSnap; nextSnap += 1000
                val fs = grayBuf.filter { it.first in s..(s + parallaxWindowMs) }
                if (fs.size < minGrayFrames) continue
                val ps = pos.samples(s - 100, s + parallaxWindowMs + 100)
                if (ps.size < 3) continue
                val frames = fs.map { GrayFrame(it.first / 1000.0, grayW, grayH, it.second) }
                val poses = ps.map { PoseSample(it.tMs / 1000.0, doubleArrayOf(it.north.toDouble(), it.east.toDouble(), it.down.toDouble()),
                    doubleArrayOf(it.velN.toDouble(), it.velE.toDouble(), it.velD.toDouble()), Math.toRadians(it.yawDeg.toDouble())) }
                val gimbal = pos.at(s - lag)?.gimbalPitchDeg ?: 0f
                val gfx = grayW / 2.0 / tan(Math.toRadians(hFovDeg / 2))
                if (!handle(Win(s, frames, poses, Intrinsics(gfx, gfx, grayW / 2.0, grayH / 2.0, gimbal.toDouble(), grayW, grayH)))) return false
            }
            return true
        }
        for (e in evs) {
            when (e.j.optString("k")) {
                // exactly LiveReplayTest's Telemetry construction (~7.7 Hz k:"t" cadence)
                "t" -> pos.add(Telemetry(e.t, "rec", e.j.getDouble("pitch"), e.j.getDouble("roll"), e.j.getDouble("yaw"), e.j.getDouble("lat"), e.j.getDouble("lon"), e.j.getDouble("alt"),
                    e.j.getDouble("vn"), e.j.getDouble("ve"), e.j.getDouble("vd"), e.j.getInt("batt"), e.j.getDouble("gimbal"), e.j.getBoolean("flying"), e.j.getInt("sats"),
                    ultrasonicM = if (e.j.isNull("us") || !e.j.has("us")) Double.NaN else e.j.getDouble("us"), ultrasonicUsed = e.j.optBoolean("usu", false)))
                "f" -> {
                    val jpg = File(framesDir, "frame_${e.t}.jpg"); if (!jpg.exists()) continue
                    if (nextSnap < 0) nextSnap = e.t
                    grayBuf.addLast(e.t to gray(ImageIO.read(jpg)))
                    while (grayBuf.size > 60 || (grayBuf.isNotEmpty() && e.t - grayBuf.first().first > 4000)) grayBuf.removeFirst()
                }
            }
            if (!drain(e.t)) return
        }
    }

    @Test fun segment1RunsOnPhoneProperties() {
        val dirEnv = System.getenv("PARALLAX_FIELD_FLIGHT")
        assumeTrue("PARALLAX_FIELD_FLIGHT not set", dirEnv != null)
        val (framesDir, evs) = load(dirEnv!!)
        val seg1 = evs.firstOrNull { it.j.optString("k") == "e" && it.j.optString("e") == "segment-good" && it.j.optString("i").startsWith("Segment 1 ") }?.t
        assumeTrue("no Segment 1 event line", seg1 != null)
        clearPhoneKnobs()
        val est = Parallax.estimator()
        var pts = -1; var pr = -1; var winT = -1L
        replay(framesDir, evs) { w ->
            if (w.t < seg1!! || w.t > seg1 + 15_000) return@replay true
            val t0 = System.nanoTime()
            val p = est.estimate(w.frames, w.poses, w.intr)   // must NOT throw — that is the regression under test
            winT = w.t; pts = p.size; pr = pairs(p)
            println("REPLAY seg1 window t=${w.t} frames=${w.frames.size} poses=${w.poses.size} pts=$pts pairs=$pr ms=${(System.nanoTime() - t0) / 1_000_000}")
            false   // Phase A = one straight-pass window
        }
        assert(winT > 0) { "no runnable window (>= $minGrayFrames gray frames + 3 poses) in the 15 s after the Segment 1 event" }
        assert(pts >= 1) { "Segment-1 window t=$winT produced $pts points on real footage" }
    }

    @Test fun fullFlightSummary() {
        val dirEnv = System.getenv("PARALLAX_FIELD_FLIGHT")
        assumeTrue("PARALLAX_FIELD_FLIGHT not set", dirEnv != null)
        assumeTrue("PARALLAX_FIELD_FULL not set", System.getenv("PARALLAX_FIELD_FULL") == "1")
        val (framesDir, evs) = load(dirEnv!!)
        clearPhoneKnobs()
        val est = Parallax.estimator()
        var windows = 0; var withPoints = 0; var withPairs = 0; var totalPts = 0; var totalPairs = 0; var maxPts = 0
        val perWindow = ArrayList<Int>()
        replay(framesDir, evs) { w ->
            val t0 = System.nanoTime()
            val pts = est.estimate(w.frames, w.poses, w.intr)
            val pr = pairs(pts)
            windows++; perWindow += pts.size; totalPts += pts.size; totalPairs += pr
            if (pts.isNotEmpty()) withPoints++; if (pr > 0) withPairs++; if (pts.size > maxPts) maxPts = pts.size
            if (windows % 25 == 0) println("REPLAY full: $windows windows, $totalPts pts so far (${(System.nanoTime() - t0) / 1_000_000} ms last)")
            true
        }
        val med = if (perWindow.isEmpty()) -1 else perWindow.sorted()[perWindow.size / 2]
        println("PARALLAX FIELD REPLAY ${File(dirEnv.replace("~", System.getProperty("user.home"))).name}: windows=$windows windowsWithPoints=$withPoints " +
            "windowsWithPairs=$withPairs totalPoints=$totalPts totalPairs=$totalPairs medianPts=$med maxPts=$maxPts (JVM on sable, NOT the Fold 7)")
    }
}
