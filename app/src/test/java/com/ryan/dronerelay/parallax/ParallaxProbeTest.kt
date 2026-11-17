package com.ryan.dronerelay.parallax

import org.json.JSONArray
import org.json.JSONObject
import org.junit.Test
import java.awt.image.BufferedImage
import javax.imageio.ImageIO
import kotlin.math.hypot
import kotlin.math.roundToInt

/** TEMPORARY probe (not part of the frozen wall): dumps per-point diagnostics. */
class ParallaxProbeTest {

    private fun resource(path: String) =
        ParallaxProbeTest::class.java.classLoader.getResourceAsStream("parallax/fixtures/$path")
            ?: error("missing $path")

    private fun json(path: String) = JSONObject(resource(path).reader().readText())
    private fun jsonArr(a: JSONArray) = DoubleArray(a.length()) { a.getDouble(it) }
    @Suppress("UNCHECKED_CAST")
    private fun <T> JSONArray.all(): List<T> = List(length()) { get(it) as T }

    private fun luma(img: BufferedImage): ByteArray {
        val out = ByteArray(img.width * img.height)
        var i = 0
        for (y in 0 until img.height) for (x in 0 until img.width) {
            val p = img.getRGB(x, y)
            out[i++] = (0.299 * ((p shr 16) and 0xFF) + 0.587 * ((p shr 8) and 0xFF) +
                0.114 * (p and 0xFF)).roundToInt().toByte()
        }
        return out
    }

    private fun median(xs: List<Double>): Double {
        val s = xs.sorted()
        return if (s.size % 2 == 1) s[s.size / 2] else 0.5 * (s[s.size / 2 - 1] + s[s.size / 2])
    }

    private data class Ep(
        val meta: JSONObject, val intr: Intrinsics,
        val frames: List<GrayFrame>, val poses: List<PoseSample>,
        val testPoints: List<JSONObject>,
    )

    private fun load(ep: String): Ep {
        val meta = json("$ep/meta.json")
        val posesJ = json("$ep/poses_mini_drift.json")
        val tAnchor = meta.getDouble("t_anchor")
        val t = posesJ.getJSONArray("t")
        val poses = ArrayList<PoseSample>(t.length())
        for (i in 0 until t.length()) {
            poses.add(
                PoseSample(
                    t.getDouble(i) - tAnchor,
                    jsonArr(posesJ.getJSONArray("pos").getJSONArray(i)),
                    jsonArr(posesJ.getJSONArray("vel").getJSONArray(i)),
                    posesJ.getJSONArray("yaw").getDouble(i),
                )
            )
        }
        val j = json("$ep/intrinsics.json")
        val intr = Intrinsics(
            j.getDouble("fx"), j.getDouble("fy"), j.getDouble("cx"), j.getDouble("cy"),
            j.getDouble("pitchDeg"), j.getInt("width"), j.getInt("height")
        )
        val exp = json("$ep/expected_points.json")
        val anchorStep = meta.getJSONObject("test_pair").getInt("anchor_step")
        val testPoints = exp.getJSONArray("points").all<JSONObject>()
            .filter { it.getInt("anchor_step") == anchorStep }
        val rot = json("$ep/rotations.json").getJSONArray("frames")
        val frames = meta.getJSONObject("test_pair").getJSONArray("window_frames")
            .all<String>().withIndex().map { (k, name) ->
                val img = ImageIO.read(resource("$ep/frames/$name"))
                GrayFrame(rot.getJSONObject(k).getDouble("t_relS"), img.width, img.height, luma(img))
            }
        return Ep(meta, intr, frames, poses, testPoints)
    }

    @Test
    fun probe() {
        val e = load("episode_0")
        val est = Parallax.estimator()
        val pts = est.estimate(e.frames, e.poses, e.intr)
        println("PROBE points=${pts.size} dists(sorted)=" + pts.map { it.distM }.sorted().joinToString(",") { "%.1f".format(it) })
        for (p in e.testPoints) {
            val tu = p.getDouble("u"); val tv = p.getDouble("v")
            val m = pts.minByOrNull { hypot(it.u - tu, it.v - tv) }
            val d = if (m == null) 999.0 else hypot(m.u - tu, m.v - tv)
            val ratio = if (m != null && d <= 4.0) m.distM / p.getDouble("true_dist_m") else -1.0
            val recEst = p.getDouble("est_dist_m")
            println("PROBE pt u=%.0f v=%.0f band=%s true=%.2f nearest_px=%.1f est=%.2f ratio=%.3f recEst=%.2f recRatio=%.3f".format(
                tu, tv, p.getString("band"), p.getDouble("true_dist_m"), d,
                m?.distM ?: -1.0, ratio, recEst, recEst / p.getDouble("true_dist_m")))
        }
        val errs = e.testPoints.mapNotNull { p ->
            pts.minByOrNull { q -> hypot(q.u - p.getDouble("u"), q.v - p.getDouble("v")) }
                ?.let { if (hypot(it.u - p.getDouble("u"), it.v - p.getDouble("v")) <= 4.0) kotlin.math.abs(it.distM / p.getDouble("true_dist_m") - 1.0) to p.getString("band") else null }
        }
        println("PROBE matched=${errs.size}/${e.testPoints.size} median=%.3f".format(median(errs.map { it.first })))
        for (b in listOf("1-2", "2-4", "4-8")) {
            val be = errs.filter { it.second == b }.map { it.first }
            if (be.isNotEmpty()) println("PROBE band $b n=${be.size} median=%.3f".format(median(be)))
        }
    }
}
