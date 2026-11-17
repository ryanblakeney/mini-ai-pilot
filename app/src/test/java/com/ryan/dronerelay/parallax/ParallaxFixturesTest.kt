package com.ryan.dronerelay.parallax

import org.json.JSONObject
import org.json.JSONArray
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.awt.image.BufferedImage
import javax.imageio.ImageIO
import kotlin.math.hypot
import kotlin.math.roundToInt

/**
 * PARALLAX-2 fixture wall (guide step 0 .. step 5).
 *
 * ONLY `step0_fixturesLoad` passes before you implement anything — the other
 * five tests fail on the PlaceholderEstimator/PlaceholderScaler TODOs. That
 * red wall is your scoreboard; make them green one guide step at a time.
 *
 * Resources expected on the test classpath under `parallax/fixtures/`
 * (see kotlin/README.md — one cp command copies the kit fixtures there).
 *
 * House rule: do not edit these tests to pass. If a bar looks wrong, note it
 * on the PARALLAX-2 card.
 *
 * NOTE: written for JUnit 4 to match dji-relay's existing test setup
 * (junit:junit:4.13.2) so the kit drops in with zero Gradle changes.
 */
class ParallaxFixturesTest {

    // ---------------------------------------------------------------- loading

    private class Episode(
        val dirName: String,
        val meta: JSONObject,
        val intrinsics: Intrinsics,
        val frames: List<GrayFrame>,        // test-pair window, anchor first
        val poses: List<PoseSample>,        // times relative to t_anchor
        val testPoints: List<JSONObject>,   // expected pts for the test pair
    )

    private fun resource(path: String) =
        ParallaxFixturesTest::class.java.classLoader.getResourceAsStream(
            "parallax/fixtures/$path"
        ) ?: error("missing test resource parallax/fixtures/$path — copy the kit fixtures (kotlin/README.md step 2)")

    private fun json(path: String) = JSONObject(resource(path).reader().readText())

    private fun loadIntrinsics(ep: String): Intrinsics {
        val j = json("$ep/intrinsics.json")
        return Intrinsics(
            j.getDouble("fx"), j.getDouble("fy"), j.getDouble("cx"),
            j.getDouble("cy"), j.getDouble("pitchDeg"),
            j.getInt("width"), j.getInt("height"),
        )
    }

    /** BT.601 full-range luma — matches cv2.cvtColor(..., COLOR_BGR2GRAY)
     *  within +-1 LSB, which KLT absorbs. */
    private fun luma(img: BufferedImage): ByteArray {
        val out = ByteArray(img.width * img.height)
        var i = 0
        for (y in 0 until img.height) for (x in 0 until img.width) {
            val p = img.getRGB(x, y)
            val r = (p shr 16) and 0xFF
            val g = (p shr 8) and 0xFF
            val b = p and 0xFF
            out[i++] = (0.299 * r + 0.587 * g + 0.114 * b).roundToInt().toByte()
        }
        return out
    }

    private fun frame(ep: String, name: String, tRel: Double): GrayFrame {
        val img = ImageIO.read(resource("$ep/frames/$name"))
            ?: error("cannot decode $ep/frames/$name")
        return GrayFrame(tRel, img.width, img.height, luma(img))
    }

    private fun loadEpisode(ep: String, withFrames: Boolean): Episode {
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
        val exp = json("$ep/expected_points.json")
        val anchorStep = meta.getJSONObject("test_pair").getInt("anchor_step")
        val testPoints = exp.getJSONArray("points").all<JSONObject>()
            .filter { it.getInt("anchor_step") == anchorStep }
        val frames = if (!withFrames) emptyList() else {
            val rot = json("$ep/rotations.json").getJSONArray("frames")
            meta.getJSONObject("test_pair").getJSONArray("window_frames")
                .all<String>().withIndex().map { (k, name) ->
                    frame(ep, name, rot.getJSONObject(k).getDouble("t_relS"))
                }
        }
        return Episode(ep, meta, loadIntrinsics(ep), frames, poses, testPoints)
    }

    private fun jsonArr(a: JSONArray) =
        DoubleArray(a.length()) { a.getDouble(it) }

    @Suppress("UNCHECKED_CAST")
    private fun <T> JSONArray.all(): List<T> = List(length()) { get(it) as T }

    private fun median(xs: List<Double>): Double {
        val s = xs.sorted()
        val n = s.size
        return if (n % 2 == 1) s[n / 2] else 0.5 * (s[n / 2 - 1] + s[n / 2])
    }

    /** nearest returned point within [tol] px of (u,v), or null */
    private fun match(pts: List<ParallaxPoint>, u: Double, v: Double, tol: Double): ParallaxPoint? =
        pts.minByOrNull { hypot(it.u - u, it.v - v) }?.let { if (hypot(it.u - u, it.v - v) <= tol) it else null }

    // ------------------------------------------------------------------ tests

    /** Step 0 — green before any implementation (fixtures load and are whole). */
    @Test
    fun step0_fixturesLoad() {
        val counts = mapOf("episode_0" to 33, "episode_1" to 16, "episode_2" to 123)
        for ((ep, n) in counts) {
            val e = loadEpisode(ep, withFrames = false)
            assertEquals("$ep test-pair point count", n, e.testPoints.size)
            assertTrue("$ep pose stream", e.poses.size > 50)
            val tp = e.meta.getJSONObject("test_pair")
            val scale = json("scale_pairs.json").getJSONArray("pairs").all<JSONObject>()
            val s = median(scale.filter { it.getDouble("confidence") >= 1.0 }
                .map { it.getDouble("parallax_depth_m") / it.getDouble("pred_depth_m") })
            assertTrue("scale fixture self-check ($s)", kotlin.math.abs(s - 1.17) <= 0.02)
            assertTrue(tp.getString("anchor_frame").isNotEmpty())
        }
        val e0 = loadEpisode("episode_0", withFrames = true)
        assertEquals("episode_0 chain frames on disk",
            e0.meta.getJSONObject("test_pair").getInt("n_window_frames"), e0.frames.size)
    }

    /** Guide step 1-4 smoke: one real pair yields a useful point cloud. */
    @Test
    fun step1_estimatorReturnsEnoughPoints() {
        val e = loadEpisode("episode_0", withFrames = true)
        val pts = Parallax.estimator().estimate(e.frames, e.poses, e.intrinsics)
        assertTrue("expected >= 25 points on episode_0 test pair, got ${pts.size}",
            pts.size >= 25)
    }

    /** Guide step 4: headline quality bar — report_v2 cell 11.5% (1-5 m);
     *  the per-anchor replay of episode_0 measured 7.8%, bar here 15%. */
    @Test
    fun step4_confidentPointsMedianError() {
        val e = loadEpisode("episode_0", withFrames = true)
        val pts = Parallax.estimator().estimate(e.frames, e.poses, e.intrinsics)
        val errs = ArrayList<Double>()
        for (p in e.testPoints) {
            val m = match(pts, p.getDouble("u"), p.getDouble("v"), 4.0) ?: continue
            errs.add(kotlin.math.abs(m.distM / p.getDouble("true_dist_m") - 1.0))
        }
        assertTrue("matched only ${errs.size} of ${e.testPoints.size} fixture points (<15)",
            errs.size >= 15)
        val med = median(errs)
        assertTrue("median |est/true-1| = ${(100 * med).toInt()}% > 15%", med <= 0.15)
    }

    /** Guide step 4 + FOE story: the near band is the weak spot; report cell
     *  34.1%, this anchor replayed at 18.9%, bar here 40%. */
    @Test
    fun step4_nearBandMedian() {
        val e = loadEpisode("episode_0", withFrames = true)
        val pts = Parallax.estimator().estimate(e.frames, e.poses, e.intrinsics)
        val near = e.testPoints.filter { it.getString("band") == "1-2" }
        assertTrue("fixture near band unexpectedly empty", near.isNotEmpty())
        val errs = near.mapNotNull { p ->
            match(pts, p.getDouble("u"), p.getDouble("v"), 4.0)
                ?.let { kotlin.math.abs(it.distM / p.getDouble("true_dist_m") - 1.0) }
        }
        assertTrue("only ${errs.size} near-band points matched (need >= 2)", errs.size >= 2)
        val med = median(errs)
        assertTrue("near-band median |err| = ${(100 * med).toInt()}% > 40%", med <= 0.40)
    }

    /** Guide step 4, b_par rule: a hover-with-yaw (zero lateral baseline)
     *  must produce NO point with confidence > 0.05 — rotation carries no
     *  distance information. */
    @Test
    fun step4_zeroLateralBaselineRejected() {
        val e = loadEpisode("episode_0", withFrames = true)
        val frozenPos = e.poses.first().posNed
        val stationary = e.poses.map { PoseSample(it.tSec, frozenPos, DoubleArray(3), it.yawRad) }
        val pts = Parallax.estimator().estimate(e.frames, stationary, e.intrinsics)
        val bad = pts.filter { it.confidence > 0.05 }
        assertTrue("${bad.size} points kept confidence > 0.05 with a zero baseline",
            bad.isEmpty())
    }

    /** Guide step 5: robust scale over confident pairs only — synthetic truth
     *  1.17 +- 0.03; low-confidence pairs are contaminated on purpose. */
    @Test
    fun step5_scaleEstimatorRecoversSyntheticScale() {
        val pairsJ = json("scale_pairs.json").getJSONArray("pairs").all<JSONObject>()
        val pairs = pairsJ.map {
            ScalePair(it.getDouble("pred_depth_m"),
                it.getDouble("parallax_depth_m"), it.getDouble("confidence"))
        }
        val r = Parallax.scaler().robustScale(pairs)
        assertNotNull("scale must be flagged (scale != null) with >= 8 confident pairs",
            r.scale)
        assertTrue("nUsed ${r.nUsed} < 8", r.nUsed >= 8)
        assertTrue("scale ${r.scale} not within 1.17 +- 0.03",
            kotlin.math.abs(r.scale!! - 1.17) <= 0.03)
    }
}
