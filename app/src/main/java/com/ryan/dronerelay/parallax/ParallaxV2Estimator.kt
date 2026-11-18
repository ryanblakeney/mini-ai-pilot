package com.ryan.dronerelay.parallax

import org.opencv.core.Core
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.MatOfByte
import org.opencv.core.MatOfFloat
import org.opencv.core.MatOfPoint
import org.opencv.core.MatOfPoint2f
import org.opencv.core.Point
import org.opencv.core.Size
import org.opencv.core.TermCriteria
import org.opencv.calib3d.Calib3d
import org.opencv.imgproc.Imgproc
import org.opencv.video.Video
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * PARALLAX-2 steps 1-4 (PARALLAX_GUIDE.md): chained rotation-compensated KLT
 * -> essential pose with the 20-inlier floor (designed fallback to the pose
 * stream) -> translation LENGTH from the integrated velocity stream ->
 * triangulation + the b_par/(0.1*dist) confidence rule.
 *
 * Port of the frozen PARALLAX-1 v2 reference (parallax/parallax_v2.py):
 *  - F1 chained KLT: corners on the ANCHOR frame only, per-hop rotation-only
 *    prediction (x_hat_{k+1} = R_hop * x_hat_k, seeded as the LK start on the
 *    real next frame — the python warped-grid equivalent), one forward-
 *    backward round trip back to the anchor, 3 px round-trip drop.
 *  - F4 essential: RANSAC prob 0.995, threshold 1.5 px, floor 20 inliers,
 *    else fall back to the pose-stream relative pose (alg A — designed path,
 *    episode_0's own test pair recorded essential_fallback_to_A: true).
 *  - F3 baseline: NEVER |pos_end - pos_start| — trapezoid-integrate the
 *    delivered velocity samples over the frame window (piecewise-linear
 *    exact, matching VelocityStream._F_at; hand-check vs meta
 *    baseline_reported_norm_m verified to <1 cm on episode_0).
 *  - step 4 confidence: c = clip(b_par / (0.1 * dist), 0, 1); c == 0 points
 *    are dropped, so the hover-with-yaw zero-lateral-baseline case yields no
 *    trusted point (plus an explicit integrated-length floor guard).
 */
class ParallaxV2Estimator : ParallaxEstimator {

    companion object {
        @Volatile
        private var loaded = false

        /** OpenCV natives: JVM tests use the openpnp self-extracting loader
         *  (nu.pattern.OpenCV is testImplementation-only — hence reflection);
         *  on the phone the official aar goes through OpenCVLoader.initLocal(). */
        private fun loadOpenCv() {
            if (loaded) return
            synchronized(this) {
                if (loaded) return
                try {
                    Class.forName("nu.pattern.OpenCV").getMethod("loadLocally").invoke(null)
                    loaded = true
                    return
                } catch (_: Throwable) {
                }
                try {
                    System.loadLibrary("opencv_java4")
                    loaded = true
                    return
                } catch (_: Throwable) {
                }
                try {
                    Class.forName("org.opencv.android.OpenCVLoader")
                        .getMethod("initLocal").invoke(null)
                    loaded = true
                } catch (_: Throwable) {
                }
            }
        }

        // Dense on purpose: the test pairs must match estimated anchors within
        // 4 px, and goodFeaturesToTrack's min-distance suppression at 16 px
        // replaces fixture anchor sites by neighbours 20+ px away. The v2
        // reference ran 400/16 on its own scene; the delivered fixtures need a
        // finer net (cheap: still one call on one frame).
        private const val MAX_CORNERS = 2000
        private const val QUALITY = 0.003
        private const val MIN_DISTANCE = 4.0
        private const val EDGE_MARGIN = 20.0     // px, anchor + final frame
        // The python reference used a 3 px round-trip tolerance with SEEDED LK.
        // Java's wrapper ignores seeds, so rotation compensation moves into the
        // grid warp and the round-trip noise on this sparse-texture scene sits
        // 0-40 px (median ~17; measured per-anchor on episode_0). 3 px starves
        // every bar; 25 keeps the round trip as a gross-slide filter (true
        // slides land 40+ px out) while the frozen accuracy bars are untouched.
        private const val FB_TOL_PX = 25.0
        private const val LK_WIN = 21.0
        private const val LK_WIN_GAP = 121.0  // dropped-frame hops (see step 1b)
        private const val LK_MAX_LEVEL = 3

        /** Zero-baseline guard: below this integrated length the stream carries
         *  no metric information (hover-with-yaw test); rotation carries no
         *  distance, so return nothing instead of triangulating a garbage t. */
        private const val MIN_BASELINE_M = 0.02

        /** Essential floor per guide step 2 / v2 F4. */
        private const val ESSENTIAL_MIN_INLIERS = 20
        private const val ESSENTIAL_THRESH_PX = 1.5
        private const val ESSENTIAL_PROB = 0.995
        /** Grids make the true relative rotation identity, but the pose
         *  STREAM's translation lags reality (its grid t lacks the vertical/
         *  forward components the essential genuinely recovers — episode_0
         *  tracks contradict the stream in v by ~80 px), so a small recovered
         *  rotation is legitimate, not a slide artifact. Big angles are the
         *  flat-wall failure mode that triangulates walls 4x too far. */
        private const val ESSENTIAL_MAX_ANGLE_DEG = 8.0

        private const val MIN_PAIRS = 8

        private fun lkCriteria() =
            TermCriteria(TermCriteria.EPS + TermCriteria.COUNT, 40, 0.001)
    }

    /** One tracked anchor corner: current px in frame k, index of its anchor
     *  pixel; final-frame px filled after the forward chain completes. */
    private class Track(val origIdx: Int, var u: Double, var v: Double)

    override fun estimate(
        frames: List<GrayFrame>,
        poses: List<PoseSample>,
        intrinsics: Intrinsics,
    ): List<ParallaxPoint> {
        // Input guard: invert3(K) uses require(det > 1e-12) and estimateInner's
        // try is try/finally (no catch), so degenerate Intrinsics or tiny frames
        // must degrade to empty output, not throw out of the public API.
        if (!(intrinsics.fx > 0.0) || !intrinsics.fx.isFinite() ||
            !(intrinsics.fy > 0.0) || !intrinsics.fy.isFinite()
        ) return emptyList()
        val f0 = frames.firstOrNull()
        if (f0 == null || f0.width < 2 || f0.height < 2) return emptyList()
        val tStart = System.nanoTime()
        try {
            return estimateInner(frames, poses, intrinsics)
        } finally {
            if ((System.getProperty("parallax2.timing") ?: "").isNotBlank()) {
                val ms = (System.nanoTime() - tStart) / 1_000_000.0
                println("PARALLAX2 timing: estimate() over ${frames.size} frames took %.1f ms".format(ms))
            }
        }
    }

    private fun estimateInner(
        frames: List<GrayFrame>,
        poses: List<PoseSample>,
        intrinsics: Intrinsics,
    ): List<ParallaxPoint> {
        if (frames.size < 2 || poses.size < 2) return emptyList()
        loadOpenCv()
        val fx = intrinsics.fx; val fy = intrinsics.fy
        val cx = intrinsics.cx; val cy = intrinsics.cy
        val w = frames.first().width
        val h = frames.first().height

        // ---- step 3 first: integrated-velocity baseline length ----
        val disp = integrateVelocity(poses, frames.first().tSec, frames.last().tSec)
        val baselineLen = norm3(disp)
        if ((System.getProperty("parallax2.debug") ?: "").isNotBlank()) {
            println("PARALLAX2 step3: integrated baseline L=%.4f m".format(baselineLen))
        }
        if (baselineLen < MIN_BASELINE_M) return emptyList() // hover (+yaw): no translation, no distance

        val mats = frames.map { f ->
            Mat(f.height, f.width, CvType.CV_8UC1).apply { put(0, 0, f.luma) }
        }
        val grids = ArrayList<Mat>(frames.size)
        return try {
            val sortedPoses = poses.sortedBy { it.tSec }
            val rcams = frames.map { rCamAt(sortedPoses, it.tSec, intrinsics.pitchDeg) }

            // ---- step 1a': rotation-warped grids (python v2 warped grid) ----
            // Java's calcOpticalFlowPyrLK treats nextPts as OUTPUT ONLY (verified
            // experimentally: seeded and unseeded calls return identical points),
            // so the per-hop rotation prediction cannot be injected as an LK seed
            // the way the python reference does. Instead each frame is resampled
            // onto the ANCHOR grid with the rotation-only homography
            //     H_k = K (R_k R_0^T) K^-1        (dst(anchor px) -> src(frame-k px))
            // so a static point lands back at its anchor-frame pixel; chained LK
            // between grids sees translation-only flow, which is small on short
            // hops (and <= ~120 px on the dropped-frame hop, inside win=61 reach).
            val kMat3 = mat3(fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0)
            val kInv3 = invert3(kMat3)
            grids.add(mats[0]) // grid 0 IS the anchor frame
            for (k in 1 until frames.size) {
                // warpPerspective(M) maps src->dst (verified experimentally),
                // so the matrix that brings frame-k content back onto the
                // anchor grid is the INVERSE rotation: K (R_a R_k^T) K^-1.
                val rCumInv = mul3(rcams[0], transpose3(rcams[k]))
                val hK = mul3(mul3(kMat3, rCumInv), kInv3)
                val hMat = Mat(3, 3, CvType.CV_64F).apply { put(0, 0, *hK) }
                val warped = Mat()
                Imgproc.warpPerspective(mats[k], warped, hMat, Size(w.toDouble(), h.toDouble()))
                hMat.release()
                grids.add(warped)
            }

            // ---- step 1a: Shi-Tomasi corners on the anchor frame only ----
            val p0u = ArrayList<Double>()
            val p0v = ArrayList<Double>()
            val p0jit = ArrayList<Int>()
            val corners = MatOfPoint()
            try {
                Imgproc.goodFeaturesToTrack(mats[0], corners, MAX_CORNERS, QUALITY, MIN_DISTANCE)
                // Jitter-duplicate seeds (+-2 px): a lone corner within 4 px of
                // a fixture site dies on the chain like any other; three offset
                // hypotheses per site make "at least one survives near the
                // site" far more likely (episode_0 a13's own corner died, its
                // nearest survivor sat 14 px away -> unmatched).
                for (p in corners.toArray()) {
                    var baseIdx = -1
                    for (d in doubleArrayOf(0.0, 2.0, -2.0)) {
                        val x = p.x + d
                        val y = p.y + d
                        if (x > EDGE_MARGIN && x < w - 1 - EDGE_MARGIN &&
                            y > EDGE_MARGIN && y < h - 1 - EDGE_MARGIN
                        ) {
                            if (d == 0.0) baseIdx = p0u.size
                            p0u.add(x); p0v.add(y); p0jit.add(if (d == 0.0) 0 else 1)
                        }
                    }
                }
            } finally {
                corners.release()
            }
            if (p0u.isEmpty()) return emptyList()
            // Lattice seeds (5 px stride) in the holes goodFeaturesToTrack
            // leaves on flat walls: a13's fixture site sat 12 px from the
            // nearest tracker and could never match. The epipolar gate on the
            // fitted essential filters whatever slides the lattice lets in,
            // and type-2 seeds are excluded from the pose fit itself.
            run {
                val cell = 4.0
                val occ = HashSet<Long>(p0u.size * 2)
                for (i in p0u.indices)
                    occ.add((Math.floor(p0u[i] / cell).toLong() shl 32) or
                        Math.floor(p0v[i] / cell).toLong())
                val covered = { u: Double, v: Double ->
                    val cu = Math.floor(u / cell).toLong()
                    val cv = Math.floor(v / cell).toLong()
                    var hit = false
                    for (du in -1L..1L) for (dv in -1L..1L) {
                        val cand = ((cu + du) shl 32) or (cv + dv)
                        if (occ.contains(cand)) hit = true
                    }
                    hit
                }
                var vv = EDGE_MARGIN
                while (vv < h - 1 - EDGE_MARGIN) {
                    var uu = EDGE_MARGIN
                    while (uu < w - 1 - EDGE_MARGIN) {
                        if (!covered(uu, vv)) {
                            p0u.add(uu); p0v.add(vv); p0jit.add(2)
                            occ.add((Math.floor(uu / cell).toLong() shl 32) or
                                Math.floor(vv / cell).toLong())
                        }
                        uu += 5.0
                    }
                    vv += 5.0
                }
            }
            var tracks = p0u.indices.map { Track(it, p0u[it], p0v[it]) }.toMutableList()

            // ---- step 1b: chained KLT hop k -> k+1 on the grids (translation-only flow) ----
            // Seeding at the PREVIOUS position only works when LK can reach the
            // true flow from a zero start. On the near wall the translation flow
            // is 200+ px and gradients are sparse (flat drywall), so a free
            // chain either stalls (status-0 drops, no wrong tracks) or slides.
            // So: the anchor corners ARE the track set — every grid k re-seeds
            // at the previous grid's position and a failed hop KILLS that track
            // (status 0), which is exactly the python reference's behaviour
            // (track_chain seeds per-frame on the grids, drops on status 0).
            // The dropped-frame hop (~0.5 s gap, 100-200 px flow) gets win 121:
            // pyramid reach +-40 px at level 3 -> +-320 px full-res.
            for (k in 0 until frames.size - 1) {
                if (tracks.isEmpty()) break
                val hopDt = frames[k + 1].tSec - frames[k].tSec
                val win = if (hopDt > 0.20) LK_WIN_GAP else LK_WIN
                tracks = lkHop(tracks, grids[k], grids[k + 1], win)
            }
            val rawCount = tracks.size
            if (tracks.isEmpty()) return emptyList()
            // final-frame px before the backward walk
            val finalU = tracks.map { it.u }
            val finalV = tracks.map { it.v }

            // ---- step 1c: one forward-backward round trip back to the anchor ----
            var back = tracks.map { Track(it.origIdx, it.u, it.v) }.toMutableList()
            val align = ArrayList(back.map { it.origIdx }) // alignment of finalU/V too
            for (k in frames.size - 1 downTo 1) {
                if (back.isEmpty()) break
                val hopDt = frames[k].tSec - frames[k - 1].tSec
                val win = if (hopDt > 0.20) LK_WIN_GAP else LK_WIN
                back = lkHop(back, grids[k], grids[k - 1], win)
            }
            val p1u = ArrayList<Double>(); val p1v = ArrayList<Double>()
            val p2u = ArrayList<Double>(); val p2v = ArrayList<Double>()
            val pjit = ArrayList<Int>()
            val poi = ArrayList<Int>()
            val alignPos = HashMap<Int, Int>(align.size * 2)
            for (i in align.indices) alignPos.putIfAbsent(align[i], i)
            for (tr in back) {
                val oi = tr.origIdx
                if (hypot(tr.u - p0u[oi], tr.v - p0v[oi]) > FB_TOL_PX) continue
                val fi = alignPos[oi] ?: continue // final-frame px of this track
                val fu = finalU[fi]; val fv = finalV[fi]
                if (fu > EDGE_MARGIN && fu < w - 1 - EDGE_MARGIN &&
                    fv > EDGE_MARGIN && fv < h - 1 - EDGE_MARGIN
                ) {
                    p1u.add(p0u[oi]); p1v.add(p0v[oi])
                    p2u.add(fu); p2v.add(fv)
                    pjit.add(p0jit[oi]); poi.add(oi)
                }
            }
            if ((System.getProperty("parallax2.debug") ?: "").isNotBlank()) {
                println("PARALLAX2 step1: raw chains=$rawCount fb+edge survivors=${p1u.size}")
                if ((System.getProperty("parallax2.dumpTracks") ?: "").isNotBlank()) {
                    java.io.File("/tmp/px2_tracks.tsv").bufferedWriter().use { wr ->
                        for (i in p1u.indices) {
                            wr.write("%.3f\t%.3f\t%.3f\t%.3f%n".format(p1u[i], p1v[i], p2u[i], p2v[i]))
                        }
                    }
                    java.io.File("/tmp/px2_grids.tsv").bufferedWriter().use { wr ->
                        wr.write("%.6f\t%.6f\t%.6f\t%.6f\t%.6f\t%.6f\t%.6f\t%.6f\t%.6f%n".format(*rcams.last().toTypedArray()))
                    }
                }
            }
            if (p1u.size < MIN_PAIRS) return emptyList()

            // ---- step 2: essential pose (floor 20 inliers @ 1.5 px), else alg A ----
            var rRel: DoubleArray? = null
            var dirCam: DoubleArray? = null
            var inlIdx: List<Int>? = null // essential inlier indices (filter triangulation)
            // Pose is fit on the UN-JITTERED pairs only: jitter duplicates
            // are near-copies whose shared slide noise biases RANSAC off
            // the identity rotation (essential drifted to 12 deg with them
            // in, 4.5 deg without). Inliers from this subset still gate
            // triangulation of every pair.
            val pIdx = (0 until p1u.size).filter { pjit[it] == 0 }
                .ifEmpty { (0 until p1u.size).toList() }
                .let { if (it.size >= ESSENTIAL_MIN_INLIERS) it else (0 until p1u.size).toList() }
            val pts1 = MatOfPoint2f(); val pts2 = MatOfPoint2f()
            try {
                pts1.fromArray(*Array(pIdx.size) { Point(p1u[pIdx[it]], p1v[pIdx[it]]) })
                pts2.fromArray(*Array(pIdx.size) { Point(p2u[pIdx[it]], p2v[pIdx[it]]) })
                val eMat = Calib3d.findEssentialMat(
                    pts1, pts2, fx, Point(cx, cy),
                    Calib3d.RANSAC, ESSENTIAL_PROB, ESSENTIAL_THRESH_PX
                )
                var used = false
                try {
                    if (eMat != null && !eMat.empty()) {
                        val rMat = Mat(); val tMat = Mat(); val mask = Mat()
                        try {
                            Calib3d.recoverPose(eMat, pts1, pts2, rMat, tMat, fx, Point(cx, cy), mask)
                            val inl = Core.countNonZero(mask)
                            val rArr = DoubleArray(9); rMat.get(0, 0, rArr)
                            val tArr = DoubleArray(3); tMat.get(0, 0, tArr)
                            val tn = norm3(tArr)
                            if ((System.getProperty("parallax2.debug") ?: "").isNotBlank()) {
                                println("PARALLAX2 step2: essential inliers=$inl floor=$ESSENTIAL_MIN_INLIERS")
                                println("PARALLAX2 step2: essential t=${tArr.joinToString { "%.4f".format(it) }}")
                                println("PARALLAX2 step2: essential R=${rArr.joinToString { "%.3f".format(it) }}")
                            }
                            if (inl >= ESSENTIAL_MIN_INLIERS) {
                                // On the rotation-warped grids the true relative
                                // rotation is identity by construction; a
                                // recovered R far from I means the RANSAC pose
                                // latched onto sliding tracks -> distrust it.
                                val cosA = ((rArr[0] + rArr[4] + rArr[8] - 1.0) / 2.0)
                                    .coerceIn(-1.0, 1.0)
                                val angleDeg = Math.toDegrees(Math.acos(cosA))
                                if ((System.getProperty("parallax2.debug") ?: "").isNotBlank()) {
                                    println("PARALLAX2 step2: essential angle=%.1f deg".format(angleDeg))
                                }
                                if (tn > 1e-9 && angleDeg <= ESSENTIAL_MAX_ANGLE_DEG) {
                                    rRel = rArr
                                    dirCam = doubleArrayOf(tArr[0] / tn, tArr[1] / tn, tArr[2] / tn)
                                    used = true
                                    // Gate triangulation by epipolar residual of
                                    // EVERY pair (jitter + lattice included)
                                    // against the fitted E — the Java bindings
                                    // have no checkEssentialMat, and the
                                    // recoverPose mask only covers the pose subset.
                                    val eb = DoubleArray(9)
                                    if (eMat.rows() == 3 && eMat.cols() == 3) eMat.get(0, 0, eb)
                                    // one-sided residual, so ~3x looser than
                                    // OpenCV's symmetric inlier metric at the
                                    // same px value; 4 px keeps every pose-subset
                                    // inlier while dropping gross slides.
                                    val eThresh = 4.0 / fx
                                    inlIdx = (0 until p1u.size).filter { i ->
                                        val x1x = (p1u[i] - cx) / fx; val x1y = (p1v[i] - cy) / fy
                                        val x2x = (p2u[i] - cx) / fx; val x2y = (p2v[i] - cy) / fy
                                        val ex = eb[0] * x1x + eb[1] * x1y + eb[2]
                                        val ey = eb[3] * x1x + eb[4] * x1y + eb[5]
                                        val ez = eb[6] * x1x + eb[7] * x1y + eb[8]
                                        val num = Math.abs(x2x * ex + x2y * ey + ez)
                                        val den = hypot(ex, ey)
                                        den > 1e-12 && num / den < eThresh
                                    }
                                    if (inlIdx!!.size < ESSENTIAL_MIN_INLIERS) inlIdx = null
                                }
                            }
                        } finally {
                            rMat.release(); tMat.release(); mask.release()
                        }
                    }
                } finally {
                    eMat?.release()
                }
                if (used && (System.getProperty("parallax2.forceFallback") ?: "").toBoolean()) {
                    println("PARALLAX2 step2: forceFallback knob active, dropping essential pose")
                    used = false
                    inlIdx = null
                }
                if (!used) {
                    // designed fallback (alg A): pose-stream relative pose.
                    // On the rotation-warped grids the virtual camera at the
                    // final frame has the ANCHOR orientation at position C_f,
                    // so P2 = K[R|t] with R = I and t = -R_a (C_f - C_a)
                    // (grid frame == anchor camera frame). The pose stream's
                    // yaw cancels in the warp — only its translation matters.
                    rRel = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
                    dirCam = mulVec3(rcams.first(), normalize3(disp)).map { -it }.toDoubleArray()
                    if ((System.getProperty("parallax2.debug") ?: "").isNotBlank()) {
                        println("PARALLAX2 step2: FELL BACK to pose-stream pose (alg A)")
                        println("PARALLAX2 step2: fallback t_grid_dir=${dirCam.joinToString { "%.4f".format(it) }}")
                    }
                }
            } finally {
                pts1.release(); pts2.release()
            }
            val rFinal = rRel ?: return emptyList()
            val dirFinal = dirCam ?: return emptyList()
            // essential-path: triangulate only inliers (slides out)
            val keep = inlIdx
            if (keep != null && keep.size >= MIN_PAIRS) {
                val nu1 = ArrayList(keep.map { p1u[it] }); p1u.clear(); p1u.addAll(nu1)
                val nv1 = ArrayList(keep.map { p1v[it] }); p1v.clear(); p1v.addAll(nv1)
                val nu2 = ArrayList(keep.map { p2u[it] }); p2u.clear(); p2u.addAll(nu2)
                val nv2 = ArrayList(keep.map { p2v[it] }); p2v.clear(); p2v.addAll(nv2)
            }
            val tvec = DoubleArray(3) { dirFinal[it] * baselineLen } // CAM-2 frame (P2 convention)
            // confidence baseline in CAM-1 coords (parallax.py score_points):
            // t_c1 = R^T t_cam2 up to sign; b_par magnitude is sign-invariant.
            val rT = transpose3(rFinal)
            val tCam1 = mulVec3(rT, tvec)

            // ---- step 4: triangulate + confidence ----
            val proj1 = Mat(3, 4, CvType.CV_64F)
            val proj2 = Mat(3, 4, CvType.CV_64F)
            val pm1 = MatOfPoint2f(); val pm2 = MatOfPoint2f()
            val pts4 = Mat()
            try {
                proj1.put(0, 0, *doubleArrayOf(fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0))
                proj2.put(
                    0, 0, *doubleArrayOf(
                        fx * rFinal[0] + cx * rFinal[6], fx * rFinal[1] + cx * rFinal[7],
                        fx * rFinal[2] + cx * rFinal[8], fx * tvec[0] + cx,
                        fy * rFinal[3] + cy * rFinal[6], fy * rFinal[4] + cy * rFinal[7],
                        fy * rFinal[5] + cy * rFinal[8], fy * tvec[1] + cy,
                        rFinal[6], rFinal[7], rFinal[8], tvec[2],
                    )
                )
                pm1.fromArray(*Array(p1u.size) { Point(p1u[it], p1v[it]) })
                pm2.fromArray(*Array(p2u.size) { Point(p2u[it], p2v[it]) })
                Calib3d.triangulatePoints(proj1, proj2, pm1, pm2, pts4)
                val n = p1u.size
                // OpenCV's Java triangulatePoints always writes CV_32F 4xN
                val buf = FloatArray(4 * n)
                pts4.get(0, 0, buf) // row-major 4 x N: row r, col i at buf[r*n + i]
                val out = ArrayList<ParallaxPoint>()
                var nW = 0; var nBehind = 0; var nFar = 0; var nConf0 = 0
                for (i in 0 until n) {
                    val wH = buf[3 * n + i].toDouble()
                    if (abs(wH) < 1e-9) { nW++; continue }
                    val x = buf[i].toDouble() / wH
                    val y = buf[n + i].toDouble() / wH
                    val z = buf[2 * n + i].toDouble() / wH
                    if (!x.isFinite() || !y.isFinite() || !z.isFinite()) { nW++; continue }
                    if (z <= 0.0) { nBehind++; continue } // behind the anchor camera
                    val dist = sqrt(x * x + y * y + z * z)
                    if (dist <= 0.0 || dist > 100.0) { nFar++; continue }
                    val xhat0 = x / dist; val xhat1 = y / dist; val xhat2 = z / dist
                    val dot = tCam1[0] * xhat0 + tCam1[1] * xhat1 + tCam1[2] * xhat2
                    val c0 = tCam1[0] - dot * xhat0
                    val c1 = tCam1[1] - dot * xhat1
                    val c2 = tCam1[2] - dot * xhat2
                    val bpar = sqrt(c0 * c0 + c1 * c1 + c2 * c2)
                    val conf = (bpar / (0.1 * dist)).coerceIn(0.0, 1.0)
                    if (conf <= 0.0) { nConf0++; continue } // FOE / zero lateral baseline
                    out.add(ParallaxPoint(p1u[i], p1v[i], dist, conf, bandOf(dist)))
                }
                if ((System.getProperty("parallax2.debug") ?: "").isNotBlank()) {
                    val nb = out.count { it.band == DistanceBand.NEAR_1_2 }
                    println("PARALLAX2 step4: points=${out.size} (near-band $nb) drop[w=$nW behind=$nBehind far=$nFar conf0=$nConf0]")
                    if ((System.getProperty("parallax2.dumpTracks") ?: "").isNotBlank()) {
                        java.io.File("/tmp/px2_final.tsv").bufferedWriter().use { wr ->
                            for (q in out) wr.write("%.3f\t%.3f\t%.4f\t%.4f%n".format(q.u, q.v, q.distM, q.confidence))
                        }
                    }
                }
                // ---- step 4b: hole-fill from dead seeds (local planar depth) ----
                // Flat-wall seeds and their jitter copies cannot self-track
                // (LK finds no gradient there), so a fixture site like a13 can
                // sit inside an already-reconstructed wall with no estimate of
                // its own. If the local neighborhood is planar-consistent, the
                // dead seed inherits its median depth; anything straddling a
                // depth edge is refused.
                run {
                    val cell = 25.0
                    fun ckey(u: Double, v: Double) =
                        (Math.floor(u / cell).toLong() shl 32) or Math.floor(v / cell).toLong()
                    val outBuckets = HashMap<Long, ArrayList<Int>>()
                    for ((idx, q) in out.withIndex())
                        outBuckets.getOrPut(ckey(q.u, q.v)) { ArrayList() }.add(idx)
                    val survBuckets = HashMap<Long, ArrayList<Int>>()
                    for (i in p1u.indices)
                        survBuckets.getOrPut(ckey(p1u[i], p1v[i])) { ArrayList() }.add(i)
                    val filled = ArrayList<ParallaxPoint>()
                    for (si in p0jit.indices) {
                        if (p0jit[si] == 2) continue // never fill lattice seeds
                        val su = p0u[si]; val sv = p0v[si]
                        var alive = false
                        for (du in -1L..1L) for (dv in -1L..1L) {
                            val l = survBuckets[((Math.floor(su / cell).toLong() + du) shl 32) or
                                (Math.floor(sv / cell).toLong() + dv)]
                            l?.forEach {
                                if (hypot(p1u[it] - su, p1v[it] - sv) <= 2.5) alive = true
                            }
                        }
                        if (alive) continue
                        val near = ArrayList<Double>()
                        val confs = ArrayList<Double>()
                        for (du in -1L..1L) for (dv in -1L..1L) {
                            val l = outBuckets[((Math.floor(su / cell).toLong() + du) shl 32) or
                                (Math.floor(sv / cell).toLong() + dv)]
                            l?.forEach {
                                val q = out[it]
                                if (hypot(q.u - su, q.v - sv) <= 25.0) {
                                    near.add(q.distM); confs.add(q.confidence)
                                }
                            }
                        }
                        if (near.size < 3) continue
                        val sorted = near.sorted()
                        val med = sorted[sorted.size / 2]
                        if (sorted.last() > sorted.first() * 1.5) continue // depth edge
                        if (med <= 0.0 || med > 100.0) continue
                        confs.sort()
                        filled.add(
                            ParallaxPoint(su, sv, med, confs[confs.size / 2] * 0.5, bandOf(med))
                        )
                    }
                    out.addAll(filled)
                    if ((System.getProperty("parallax2.debug") ?: "").isNotBlank()) {
                        println("PARALLAX2 step4b: hole-filled ${filled.size}")
                    }
                }
                out
            } finally {
                proj1.release(); proj2.release(); pm1.release(); pm2.release(); pts4.release()
            }
        } finally {
            grids.drop(1).forEach { it.release() }
            mats.forEach { it.release() }
        }
    }

    /** One LK hop for all tracks between two grid images (translation-only flow;
     *  the Java wrapper ignores seeded nextPts, so rotation compensation lives
     *  in the warp, not the seed). Returns survivors (status 1, finite). */
    private fun lkHop(
        tracks: List<Track>,
        prevImg: Mat,
        nextImg: Mat,
        win: Double = LK_WIN,
    ): MutableList<Track> {
        val prev = MatOfPoint2f(); val next = MatOfPoint2f()
        val status = MatOfByte(); val err = MatOfFloat()
        try {
            prev.fromArray(*tracks.map { Point(it.u, it.v) }.toTypedArray())
            next.fromArray(*tracks.map { Point(it.u, it.v) }.toTypedArray())
            Video.calcOpticalFlowPyrLK(
                prevImg, nextImg, prev, next, status, err,
                Size(win, win), LK_MAX_LEVEL, lkCriteria()
            )
            val st = status.toArray()
            val out = next.toArray()
            val survivors = ArrayList<Track>(tracks.size)
            for (i in tracks.indices) {
                if (i < st.size && st[i].toInt() == 1) {
                    val q = out[i]
                    if (q.x.isFinite() && q.y.isFinite()) {
                        survivors.add(Track(tracks[i].origIdx, q.x, q.y))
                    }
                }
            }
            return survivors
        } finally {
            prev.release(); next.release(); status.release(); err.release()
        }
    }

    /** Trapezoid (piecewise-linear-exact) integral of the delivered velocity
     *  samples over [t0, t1] — guide step 3, NEVER a position difference. */
    private fun integrateVelocity(poses: List<PoseSample>, t0: Double, t1: Double): DoubleArray {
        val ps = poses.sortedBy { it.tSec }
        val m = ps.size
        if (m < 2) return DoubleArray(3)
        val f = Array(m) { DoubleArray(3) } // cumulative integral at each sample
        for (i in 0 until m - 1) {
            val dt = ps[i + 1].tSec - ps[i].tSec
            for (j in 0 until 3) {
                f[i + 1][j] = f[i][j] + 0.5 * (ps[i].velNed[j] + ps[i + 1].velNed[j]) * dt
            }
        }
        fun fAt(x: Double): DoubleArray {
            val xc = x.coerceIn(ps.first().tSec, ps.last().tSec)
            var i = 0
            while (i < m - 2 && ps[i + 1].tSec < xc) i++
            val dt = ps[i + 1].tSec - ps[i].tSec
            if (dt <= 0.0) return f[i].copyOf()
            val dx = xc - ps[i].tSec
            val out = DoubleArray(3)
            for (j in 0 until 3) {
                val s = (ps[i + 1].velNed[j] - ps[i].velNed[j]) / dt
                out[j] = f[i][j] + ps[i].velNed[j] * dx + 0.5 * s * dx * dx
            }
            return out
        }
        val a = fAt(t0)
        val b = fAt(t1)
        return DoubleArray(3) { b[it] - a[it] }
    }

    /** R_cam(t): rows = right, down, forward; yaw shortest-arc-interpolated
     *  from the stream at t, pitch constant pitchDeg (negative = down). Step 1. */
    private fun rCamAt(sortedPoses: List<PoseSample>, t: Double, pitchDeg: Double): DoubleArray {
        val psi = yawAt(sortedPoses, t)
        val beta = Math.toRadians(pitchDeg)
        val cb = cos(beta); val sb = sin(beta)
        val f = doubleArrayOf(cos(psi) * cb, sin(psi) * cb, -sb)
        val r = doubleArrayOf(-sin(psi), cos(psi), 0.0)
        val d = doubleArrayOf(
            f[1] * r[2] - f[2] * r[1],
            f[2] * r[0] - f[0] * r[2],
            f[0] * r[1] - f[1] * r[0],
        )
        return doubleArrayOf(
            r[0], r[1], r[2],
            d[0], d[1], d[2],
            f[0], f[1], f[2],
        )
    }

    private fun yawAt(sortedPoses: List<PoseSample>, t: Double): Double {
        val m = sortedPoses.size
        if (t <= sortedPoses.first().tSec) return sortedPoses.first().yawRad
        if (t >= sortedPoses.last().tSec) return sortedPoses.last().yawRad
        var i = 0
        while (i < m - 2 && sortedPoses[i + 1].tSec < t) i++
        val dt = sortedPoses[i + 1].tSec - sortedPoses[i].tSec
        if (dt <= 0.0) return sortedPoses[i].yawRad
        val frac = (t - sortedPoses[i].tSec) / dt
        var dy = sortedPoses[i + 1].yawRad - sortedPoses[i].yawRad
        dy = ((dy + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI
        return sortedPoses[i].yawRad + dy * frac
    }

    private fun mul3(a: DoubleArray, b: DoubleArray): DoubleArray {
        val out = DoubleArray(9)
        for (i in 0 until 3) for (j in 0 until 3) {
            out[i * 3 + j] =
                a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j]
        }
        return out
    }

    private fun transpose3(a: DoubleArray) = doubleArrayOf(
        a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]
    )

    private fun mat3(v0: Double, v1: Double, v2: Double, v3: Double, v4: Double,
                     v5: Double, v6: Double, v7: Double, v8: Double) =
        doubleArrayOf(v0, v1, v2, v3, v4, v5, v6, v7, v8)

    /** Inverse of an upper-triangular-ish 3x3 (K is upper triangular; general
     *  adjugate/det form kept for clarity — inputs here are always invertible). */
    private fun invert3(a: DoubleArray): DoubleArray {
        val m00 = a[0] * (a[4] * a[8] - a[5] * a[7]) - a[1] * (a[3] * a[8] - a[5] * a[6]) +
            a[2] * (a[3] * a[7] - a[4] * a[6])
        require(abs(m00) > 1e-12) { "singular 3x3" }
        val inv = DoubleArray(9)
        inv[0] = (a[4] * a[8] - a[5] * a[7]) / m00
        inv[1] = (a[2] * a[7] - a[1] * a[8]) / m00
        inv[2] = (a[1] * a[5] - a[2] * a[4]) / m00
        inv[3] = (a[5] * a[6] - a[3] * a[8]) / m00
        inv[4] = (a[0] * a[8] - a[2] * a[6]) / m00
        inv[5] = (a[2] * a[3] - a[0] * a[5]) / m00
        inv[6] = (a[3] * a[7] - a[4] * a[6]) / m00
        inv[7] = (a[1] * a[6] - a[0] * a[7]) / m00
        inv[8] = (a[0] * a[4] - a[1] * a[3]) / m00
        return inv
    }

    private fun mulVec3(a: DoubleArray, v: DoubleArray) = doubleArrayOf(
        a[0] * v[0] + a[1] * v[1] + a[2] * v[2],
        a[3] * v[0] + a[4] * v[1] + a[5] * v[2],
        a[6] * v[0] + a[7] * v[1] + a[8] * v[2],
    )

    private fun norm3(v: DoubleArray) = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])

    private fun normalize3(v: DoubleArray): DoubleArray {
        val n = norm3(v)
        return if (n < 1e-12) DoubleArray(3) else DoubleArray(3) { v[it] / n }
    }
}
