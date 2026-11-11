package com.ryan.dronerelay

import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import java.util.Random                                    // java's, not kotlin's: we need nextGaussian()
import kotlin.math.abs
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * OFFLINE ReID threshold evaluation — runs ONLY when env REID_DATA points at a directory of jpgs
 * (tools/fetch_reid_smoke.py builds that dataset outside the repo; it is private eval data and is
 * never committed). Without the env var the test logs a skip and returns.
 *
 * Protocol (mirrors how the drone re-locks): the "person" is assumed to occupy the middle
 * 50 % width x 80 % height of each photo; that centre crop is the Det handed to [ReID.embed].
 *  (a) same-person pairs: 5 HARD variants per image — the crop re-drawn with +-8 % edge jitter,
 *      +-4 % horizontal shift, +-10 % box scale, +-20 % brightness, +-15 % hue-neutral saturation,
 *      additive Gaussian-ish pixel noise (sd 3.5/255, clipped +-10/255) and a 10-25 % vertical
 *      occlusion strip repainted in the frame's background mean at a random left/right box edge
 *      (what a byte-tracker hands back after the person moved behind something).
 *  (b) different-person pairs: base crop of every image against every other image.
 * Both RAW cosine and the shipping mean-centred [ReID.similarity] are reported; the asserts below
 * are hard-coded to the CENTRED separation actually measured on the 33-photo set (numbers also
 * next to ReID.matchMin). JPEG decoders differ a hair between machines — DECODER_TOL absorbs that.
 */
class ReidEvalTest {
    private class Img(val name: String, val w: Int, val h: Int, val argb: IntArray) {
        fun frame(k: Float = 1f, sat: Float = 1f): RgbFrame {
            if (k == 1f && sat == 1f) return RgbFrame(w, h, argb, 0L)
            val out = IntArray(argb.size)
            for (i in argb.indices) {
                val r0 = (argb[i] shr 16) and 0xFF; val g0 = (argb[i] shr 8) and 0xFF; val b0 = argb[i] and 0xFF
                val lo = min(r0, min(g0, b0)).toFloat(); val hi = max(r0, max(g0, b0)).toFloat()
                val mid = (lo + hi) / 2f          // scale around the mid-grey = hue stays put
                fun adj(c: Int): Int = (mid + (c - mid) * sat * k).toInt().coerceIn(0, 255)
                out[i] = (0xFF shl 24) or (adj(r0) shl 16) or (adj(g0) shl 8) or adj(b0)
            }
            return RgbFrame(w, h, out, 0L)
        }

        /** Hard same-person variant: hue-preserving photometric change + Gaussian-ish noise, then the
         *  occlusion strip (x range over the person box) repainted with bgPix. Noise is drawn from rnd. */
        fun variant(k: Float, sat: Float, rnd: Random, occX: IntRange?, occY: IntRange, bgPix: Int): RgbFrame {
            val out = IntArray(argb.size)
            for (i in argb.indices) {
                val r0 = (argb[i] shr 16) and 0xFF; val g0 = (argb[i] shr 8) and 0xFF; val b0 = argb[i] and 0xFF
                val lo = min(r0, min(g0, b0)).toFloat(); val hi = max(r0, max(g0, b0)).toFloat()
                val mid = (lo + hi) / 2f
                val nz = (rnd.nextGaussian() * 3.5).toFloat().coerceIn(-10f, 10f)
                fun adj(c: Int): Int = (mid + (c - mid) * sat * k + nz).toInt().coerceIn(0, 255)
                out[i] = (0xFF shl 24) or (adj(r0) shl 16) or (adj(g0) shl 8) or adj(b0)
            }
            if (occX != null) for (y in occY) for (x in occX) out[y * w + x] = bgPix
            return RgbFrame(w, h, out, 0L)
        }

        /** Mean colour of everything OUTSIDE the given inclusive pixel box (the frame background). */
        fun bgMean(bx0: Int, by0: Int, bx1: Int, by1: Int): Int {
            var r = 0.0; var g = 0.0; var b = 0.0; var n = 0
            for (y in 0 until h) for (x in 0 until w) {
                if (x in bx0..bx1 && y in by0..by1) continue
                val p = argb[y * w + x]
                r += (p shr 16) and 0xFF; g += (p shr 8) and 0xFF; b += p and 0xFF; n++
            }
            if (n == 0) return 0xFF808080.toInt()
            return (0xFF shl 24) or ((r / n).toInt() shl 16) or ((g / n).toInt() shl 8) or (b / n).toInt()
        }
    }

    /**
     * ImageIO/awt are NOT on the Android unit-test COMPILE classpath (mockable android.jar hides
     * them), so the jpg decoder goes through reflection — it still runs on the full JDK test JVM.
     */
    private fun load(f: File): Img? = try {
        val imageIO = Class.forName("javax.imageio.ImageIO")
        val b = imageIO.getMethod("read", File::class.java).invoke(null, f)
        if (b == null) null else {
            val cls = b.javaClass
            val w = cls.getMethod("getWidth").invoke(b) as Int
            val h = cls.getMethod("getHeight").invoke(b) as Int
            val getRGB = cls.getMethod("getRGB", Int::class.javaPrimitiveType, Int::class.javaPrimitiveType,
                Int::class.javaPrimitiveType, Int::class.javaPrimitiveType, IntArray::class.java,
                Int::class.javaPrimitiveType, Int::class.javaPrimitiveType)
            val px = IntArray(w * h)
            getRGB.invoke(b, 0, 0, w, h, px, 0, w)
            Img(f.name, w, h, px)
        }
    } catch (e: Exception) {
        println("ReidEvalTest: unreadable image ${f.name}: $e"); null
    }

    /** Person-occupies-centre assumption: middle 50 % width, middle 80 % height. */
    private val baseBox = Det(0, 1f, 0.25f, 0.10f, 0.75f, 0.90f)

    /** Same inclusive pixel box as ReID.embed computes internally. */
    private fun boxPx(img: Img, d: Det): IntArray {
        val x0 = (d.x1 * img.w).toInt().coerceIn(0, img.w - 1)
        val x1 = ((d.x2 * img.w).toInt() - 1).coerceIn(0, img.w - 1)
        val y0 = (d.y1 * img.h).toInt().coerceIn(0, img.h - 1)
        val y1 = ((d.y2 * img.h).toInt() - 1).coerceIn(0, img.h - 1)
        return intArrayOf(x0, y0, x1, y1)
    }

    private fun pct(sorted: FloatArray, p: Double): Float {
        if (sorted.isEmpty()) return Float.NaN
        val x = p / 100.0 * (sorted.size - 1)
        val lo = floor(x).toInt(); val hi = min(lo + 1, sorted.size - 1)
        return sorted[lo] + (sorted[hi] - sorted[lo]) * (x - lo).toFloat()
    }

    private fun row(tag: String, sims: Collection<Float>): String {
        val s = sims.toFloatArray(); s.sort()
        return "%-16s n=%-4d min=%.3f P05=%.3f P50=%.3f P95=%.3f max=%.3f".format(
            tag, s.size, s.first(), pct(s, 5.0), pct(s, 50.0), pct(s, 95.0), s.last())
    }

    /** Plain cosine, for the before/after-centring report. */
    private fun rawCos(a: FloatArray, b: FloatArray): Float {
        var dot = 0.0; var na = 0.0; var nb = 0.0
        for (i in a.indices) { dot += a[i] * b[i]; na += a[i] * a[i]; nb += b[i] * b[i] }
        if (na <= 0.0 || nb <= 0.0) return 0f
        return (dot / (sqrt(na) * sqrt(nb))).toFloat().coerceIn(-1f, 1f)
    }

    /**
     * Offline helper (NOT part of the shipped asserts): with REID_MEAN_DUMP=1 prints the element-wise mean
     * of every sample embedding available — the 33 centre-cropped Commons embeddings PLUS the two synthetic
     * flat-colour persons from ReidTest — so it can be pasted into ReID.center. m and embed are a matched
     * pair: recomputed whenever the crop recipe or dataset changes. Run:
     *   REID_DATA=~/datasets/reid-smoke/img REID_MEAN_DUMP=1 ./build.sh :app:testDebugUnitTest --tests '*ReidEvalTest*'
     */
    @Test
    fun dumpMeanEmbedding() {
        if (System.getenv("REID_MEAN_DUMP").isNullOrBlank()) return
        val dir = System.getenv("REID_DATA")
        val files = File(dir).walkTopDown().filter { it.extension.lowercase() in setOf("jpg", "jpeg") }
            .sortedBy { it.path }.toList()
        val imgs = files.mapNotNull { load(it) }
        val samples = imgs.mapNotNull { ReID.embed(it.frame(), baseBox) } + ReidTest().syntheticPersonEmbeddings()
        assertTrue("no embeddings", samples.isNotEmpty())
        val mean = DoubleArray(54)
        for (e in samples) { for (k in 0 until 54) { mean[k] = mean[k] + e[k].toDouble() } }
        for (k in 0 until 54) { mean[k] = mean[k] / samples.size }
        println("ReidEvalTest mean over ${samples.size} embeddings (${imgs.size} Commons crops + 2 synthetic):")
        println("mean = floatArrayOf(" + mean.joinToString(", ") { "%.5f".format(it) } + ")")
    }

    @Test
    fun relockThresholdSeparation() {
        val dir = System.getenv("REID_DATA")
        if (dir.isNullOrBlank() || !File(dir).isDirectory) {
            println("ReidEvalTest: REID_DATA unset or not a directory — offline eval skipped.")
            return
        }
        val files = File(dir).walkTopDown().filter { it.extension.lowercase() in setOf("jpg", "jpeg") }
            .sortedBy { it.path }.toList()
        val imgs = files.mapNotNull { load(it) }
        assertTrue("no readable jpgs under $dir", imgs.isNotEmpty())

        val base = imgs.map { ReID.embed(it.frame(), baseBox) }
        val emb = base.mapIndexed { i, e -> e ?: error("embed null for ${imgs[i].name}") }

        // (a) same-person: 5 HARD variants per image (see class doc)
        val sameRaw = ArrayList<Float>(); val sameCtr = ArrayList<Float>()
        for (i in imgs.indices) {
            val img = imgs[i]
            val bb = boxPx(img, baseBox)
            val bgPix = img.bgMean(bb[0], bb[1], bb[2], bb[3])
            for (v in 0 until VARIANTS_PER_IMAGE) {
                val rnd = Random(2000L + i * 31L + v)
                val k = 1f + (rnd.nextFloat() * 2f - 1f) * 0.20f
                val sat = 1f + (rnd.nextFloat() * 2f - 1f) * 0.15f
                var x1 = baseBox.x1 + rnd.nextFloat() * 0.16f - 0.08f
                var y1 = baseBox.y1 + rnd.nextFloat() * 0.16f - 0.08f
                var x2 = baseBox.x2 + rnd.nextFloat() * 0.16f - 0.08f
                var y2 = baseBox.y2 + rnd.nextFloat() * 0.16f - 0.08f
                val dx = rnd.nextFloat() * 0.08f - 0.04f                              // small horizontal shift
                x1 += dx; x2 += dx
                val s = 1f + (rnd.nextFloat() * 2f - 1f) * 0.10f                      // +-10 % box scale
                val cx = (x1 + x2) / 2f; val cy = (y1 + y2) / 2f
                x1 = cx + (x1 - cx) * s; x2 = cx + (x2 - cx) * s
                y1 = cy + (y1 - cy) * s; y2 = cy + (y2 - cy) * s
                val jit = Det(0, 1f, x1.coerceIn(0f, 0.45f), y1.coerceIn(0f, 0.15f),
                    x2.coerceIn(0.55f, 1f), y2.coerceIn(0.85f, 1f))
                val bp = boxPx(img, jit)
                val occW = ((bp[2] - bp[0] + 1) * (0.10f + rnd.nextFloat() * 0.15f)).toInt().coerceAtLeast(2)
                val occX = if (rnd.nextBoolean()) bp[0] until (bp[0] + occW).coerceAtMost(bp[2] + 1)
                           else (bp[2] - occW + 1).coerceAtLeast(bp[0])..bp[2]
                val e = ReID.embed(img.variant(k, sat, rnd, occX, bp[1]..bp[3], bgPix), jit) ?: continue
                sameRaw += rawCos(emb[i], e)
                sameCtr += ReID.similarity(emb[i], e)
            }
        }

        // (b) different-person: every unordered pair of distinct images
        val diffRaw = ArrayList<Float>(); val diffCtr = ArrayList<Float>()
        for (i in emb.indices) for (j in i + 1 until emb.size) {
            diffRaw += rawCos(emb[i], emb[j])
            diffCtr += ReID.similarity(emb[i], emb[j])
        }

        println("ReidEvalTest — ${imgs.size} images from $dir, " +
                "${sameCtr.size} same-person pairs, ${diffCtr.size} different-person pairs")
        println(row("same (raw cos)", sameRaw))
        println(row("same (centred)", sameCtr))
        println(row("different (raw)", diffRaw))
        println(row("different (ctr)", diffCtr))
        println("ReID.matchMin=${ReID.matchMin} ReID.swapBelow=${ReID.swapBelow}")

        val sameCtrA = sameCtr.toFloatArray().also { it.sort() }
        val diffCtrA = diffCtr.toFloatArray().also { it.sort() }
        val p05s = pct(sameCtrA, 5.0); val p50s = pct(sameCtrA, 50.0)
        val p95d = pct(diffCtrA, 95.0)
        println("CENTRED gap: P95_diff=$p95d -> P05_same=$p05s | matchMin=${ReID.matchMin} needs [p95d+0.04, p05s-0.02]")
        for (t in floatArrayOf(0.60f, 0.62f, 0.63f, 0.64f, 0.66f)) {
            val fl = diffCtr.count { it >= t }
            val fr = sameCtr.count { it < t }
            println("matchMin=$t -> false-lock ${fl}/${diffCtr.size} (${100.0 * fl / diffCtr.size}%), false-reject ${fr}/${sameCtr.size} (${100.0 * fr / sameCtr.size}%)")
        }

        // Structural tuning requirements on the CENTRED scale (measured 2026-11-11 on this machine):
        assertTrue("no separation: P95_diff=$p95d >= P05_same=$p05s", p95d < p05s)
        assertTrue("same-person P05 drifted off measured ($MEASURED_SAME_P05 +/- $DECODER_TOL): got $p05s",
            abs(p05s - MEASURED_SAME_P05) <= DECODER_TOL)
        assertTrue("same-person P50 drifted off measured ($MEASURED_P50_SAME +/- $DECODER_TOL): got $p50s",
            abs(p50s - MEASURED_P50_SAME) <= DECODER_TOL)
        assertTrue("different-person P95 drifted off measured ($MEASURED_P95_DIFF +/- $DECODER_TOL): got $p95d",
            abs(p95d - MEASURED_P95_DIFF) <= DECODER_TOL)
        assertTrue("P95_diff ($p95d) + 0.04 above matchMin ${ReID.matchMin}: strangers would re-lock",
            p95d + 0.04f <= ReID.matchMin)
        assertTrue("matchMin ${ReID.matchMin} above same-P05 ($p05s) - 0.02: the same person would be rejected",
            ReID.matchMin + 0.02f <= p05s)
    }

    companion object {
        private const val VARIANTS_PER_IMAGE = 5

        // Hard-coded from the measured 33-photo HARD-augmentation run on the CENTRED scale (see ReID.matchMin doc).
        // Re-measured 2026-11-11 after the f[49..51] global-RGB fix. DECODER_TOL absorbs jpeg-decoder differences between machines.
        const val MEASURED_SAME_P05 = 0.666f
        const val MEASURED_P50_SAME = 0.896f
        const val MEASURED_P95_DIFF = 0.578f
        const val DECODER_TOL = 0.012f
    }
}
