package com.ryan.dronerelay.kf

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * RYAN-KF wall (guide steps 0..4). Only [step0_generatorIsDeterministic]
 * passes before you implement anything — everything else fails on the
 * PlaceholderKf TODOs, which is your scoreboard. Make them green one guide
 * step at a time.
 *
 * No fixture files: every measurement stream is generated in-code from a
 * seeded java.util.Random (deterministic across JVMs), with a closed-form
 * truth trajectory you can re-derive by hand. Bars were set from a reference
 * CV-KF run (numbers in KF_GUIDE.md) — passable, not free.
 *
 * House rule: do not edit these tests to pass. If a bar looks wrong, note it
 * on the RYAN-KF card.
 *
 * JUnit 4 to match dji-relay (junit:junit:4.13.2) — zero Gradle changes.
 */
class TargetKfTest {

    // ------------------------------------------------------------- helpers

    /** Virtual clock: the tests' stand-in for System.currentTimeMillis. */
    private class Clock {
        var nowMs = 0L
    }

    /** Measurement sigma the generator injects per axis (matches KfConfig default R). */
    private val sigmaFix = 0.3

    private fun norm(dx: Double, dy: Double, dz: Double) = sqrt(dx * dx + dy * dy + dz * dz)

    private fun median(xs: List<Double>): Double {
        val s = xs.sorted()
        return if (s.size % 2 == 1) s[s.size / 2] else 0.5 * (s[s.size / 2 - 1] + s[s.size / 2])
    }

    private fun mean(xs: List<Double>) = xs.sum() / xs.size

    /** Straight walk, +x (north) at 1.5 m/s, starting at the anchor origin. */
    private fun straightTruth(tMs: Long) = doubleArrayOf(1.5 * tMs / 1000.0, 0.0, 0.0)

    /**
     * Walk +x at 1.5 m/s, turn 90 deg to +y (east) over [5 s, 7 s] at a
     * constant angular rate w = (pi/2)/2 rad/s. Closed form: during the turn
     * the path is a circular arc of radius v/w = 1.91 m.
     */
    private fun turnTruth(tMs: Long): DoubleArray {
        val t = tMs / 1000.0
        val v = 1.5
        val t0 = 5.0
        val t1 = 7.0
        val w = PI / 2.0 / (t1 - t0)
        return when {
            t <= t0 -> doubleArrayOf(v * t, 0.0, 0.0)
            t <= t1 -> {
                val a = (t - t0) * w
                doubleArrayOf(v * t0 + v / w * sin(a), v / w * (1.0 - cos(a)), 0.0)
            }
            else -> doubleArrayOf(v * t0 + v / w, v * (t - t1) + v / w, 0.0)
        }
    }

    /** One noisy fix at time tMs: truth + per-axis Gaussian(0, sigmaFix). */
    private fun noisyFix(rng: Random, truth: (Long) -> DoubleArray, tMs: Long): DoubleArray {
        val p = truth(tMs)
        return doubleArrayOf(
            p[0] + rng.nextGaussian() * sigmaFix,
            p[1] + rng.nextGaussian() * sigmaFix,
            p[2] + rng.nextGaussian() * sigmaFix,
        )
    }

    private fun feed(kf: TargetStatePredictor, clk: Clock, fix: DoubleArray, tMs: Long) {
        clk.nowMs = tMs
        kf.update(fix[0], fix[1], fix[2], tMs)
    }

    /** 1 s-ahead prediction error at time tMs (clock sits at the last fix). */
    private fun errAt1s(kf: TargetStatePredictor, truth: (Long) -> DoubleArray, tMs: Long): Double {
        val p = kf.predict(1000L) ?: error("predict(1000) returned null at t=$tMs while the stream was live")
        val tf = truth(tMs + 1000L)
        return norm(p.x - tf[0], p.y - tf[1], p.z - tf[2])
    }

    private fun assertFinite(tag: String, p: Target3D) {
        assertTrue("$tag: non-finite prediction ${p.x}, ${p.y}, ${p.z}",
            p.x.isFinite() && p.y.isFinite() && p.z.isFinite())
    }

    // ------------------------------------------------------------- step 0

    @Test
    fun step0_generatorIsDeterministic() {
        fun stream(seed: Long): List<DoubleArray> {
            val rng = Random(seed)
            return (1..80L).map { noisyFix(rng, ::straightTruth, it * 125L) }
        }
        val a = stream(5025L)
        val b = stream(5025L)
        for (i in a.indices) assertEquals(a[i].toList(), b[i].toList())
        // noise level self-check: mean 3-D fix error should sit near the
        // Maxwell mean 2*sigma*sqrt(2/pi) ~= 0.48 m
        val rng = Random(7L)
        val mags = (1..400L).map {
            val f = noisyFix(rng, ::straightTruth, it * 125L)
            val t = straightTruth(it * 125L)
            norm(f[0] - t[0], f[1] - t[1], f[2] - t[2])
        }
        val m = mean(mags)
        assertTrue("generator noise mean ${"%.3f".format(m)} m off 0.48 m", m in 0.40..0.56)
    }

    // ------------------------------------------------------------- step 1

    @Test
    fun step1_noFix_returnsNull_resetReclears() {
        val clk = Clock()
        val kf = Kf.predictor(clock = { clk.nowMs })
        assertTrue("fresh predictor must report lost", kf.lost)
        assertNull("predict before the first fix must be null", kf.predict(1000L))
        feed(kf, clk, straightTruth(1000L), 1000L)
        assertFalse("a fix clears lost", kf.lost)
        assertNotNull(kf.predict(1000L))
        kf.reset()
        assertTrue("reset must re-arm lost", kf.lost)
        assertNull("reset must blank the state", kf.predict(1000L))
        // re-arming fix works after reset
        feed(kf, clk, straightTruth(2000L), 2000L)
        assertFalse(kf.lost)
        assertNotNull(kf.predict(1000L))
    }

    // ------------------------------------------------------------- step 2

    @Test
    fun step2_straightWalk_1sAheadMedianError() {
        val rng = Random(5025L)
        val clk = Clock()
        val kf = Kf.predictor(clock = { clk.nowMs })
        val errs = ArrayList<Double>()
        var t = 0L
        while (t < 10_000L) {
            t += 125L
            feed(kf, clk, noisyFix(rng, ::straightTruth, t), t)
            if (t >= 3000L && t % 500L == 0L) errs.add(errAt1s(kf, ::straightTruth, t))
        }
        assertEquals(15, errs.size)
        val m = median(errs)
        assertTrue("1 s-ahead median error ${"%.3f".format(m)} m >= 0.85 m bar (reference CV-KF: 0.56)", m < 0.85)
    }

    @Test
    fun step2_irregularFixRate_1sAhead() {
        // 6..12 Hz irregular fixes, mean ~8 Hz. dt MUST come from the
        // timestamps: a filter assuming a fixed 1/15 s dt converges to ~2x
        // the true speed and misses this bar by metres.
        val rng = Random(5029L)
        val clk = Clock()
        val kf = Kf.predictor(clock = { clk.nowMs })
        val errs = ArrayList<Double>()
        var t = 0L
        while (t < 10_000L) {
            t += (83 + rng.nextDouble() * 84).toLong()
            feed(kf, clk, noisyFix(rng, ::straightTruth, t), t)
            if (t >= 3000L && t % 500L < 90L) errs.add(errAt1s(kf, ::straightTruth, t))
        }
        assertTrue(errs.isNotEmpty())
        val m = median(errs)
        assertTrue("irregular-rate median error ${"%.3f".format(m)} m >= 1.05 m bar (reference CV-KF: 0.73)", m < 1.05)
    }

    @Test
    fun step2_horizon1500_finite() {
        val rng = Random(5030L)
        val clk = Clock()
        val kf = Kf.predictor(clock = { clk.nowMs })
        val errs = ArrayList<Double>()
        var t = 0L
        while (t < 10_000L) {
            t += 125L
            feed(kf, clk, noisyFix(rng, ::straightTruth, t), t)
            if (t >= 3000L && t % 500L == 0L) {
                val p = kf.predict(1500L) ?: error("predict(1500) null at t=$t")
                assertFinite("horizon 1500 t=$t", p)
                val tf = straightTruth(t + 1500L)
                errs.add(norm(p.x - tf[0], p.y - tf[1], p.z - tf[2]))
            }
        }
        val m = median(errs)
        assertTrue("1.5 s-ahead median error ${"%.3f".format(m)} m >= 0.95 m bar (reference CV-KF: 0.60)", m < 0.95)
    }

    @Test
    fun step2_noisyFixes_smoothsBetterThanRaw() {
        val rng = Random(5028L)
        val clk = Clock()
        val kf = Kf.predictor(clock = { clk.nowMs })
        val filt = ArrayList<Double>()
        val raw = ArrayList<Double>()
        var t = 0L
        while (t < 30_000L) {
            t += 125L
            val fix = noisyFix(rng, ::straightTruth, t)
            feed(kf, clk, fix, t)
            if (t > 2000L) {
                val now = straightTruth(t)
                val p = kf.predict(0L) ?: error("predict(0) null at t=$t — it is the smoothed output for FOL-1")
                assertFinite("smoothed t=$t", p)
                filt.add(norm(p.x - now[0], p.y - now[1], p.z - now[2]))
                raw.add(norm(fix[0] - now[0], fix[1] - now[1], fix[2] - now[2]))
            }
        }
        val ratio = mean(filt) / mean(raw)
        assertTrue("smoothed/raw error ratio ${"%.3f".format(ratio)} >= 0.8 (reference CV-KF: 0.54)", ratio < 0.8)
    }

    // ------------------------------------------------------------- step 3

    @Test
    fun step3_turn_thenReconverged() {
        val rng = Random(5026L)
        val clk = Clock()
        val kf = Kf.predictor(clock = { clk.nowMs })
        val rightAfter = ArrayList<Double>()
        val after4s = ArrayList<Double>()
        var t = 0L
        while (t < 13_000L) {
            t += 125L
            feed(kf, clk, noisyFix(rng, ::turnTruth, t), t)
            if (t in 6750L..7000L) rightAfter.add(errAt1s(kf, ::turnTruth, t))
            if (t in 11000L..11250L) after4s.add(errAt1s(kf, ::turnTruth, t))
        }
        assertEquals(3, rightAfter.size)
        assertEquals(3, after4s.size)
        // 0.8 m right-after-turn is not physically reachable by any CV filter
        // (mid-turn chord error alone is ~0.6 m at a 1 s horizon even with a
        // perfect filter) — bars are the reference-run values + margin, see
        // the guide's reference table.
        val mAfter = median(rightAfter)
        assertTrue("right-after-turn median ${"%.3f".format(mAfter)} m >= 1.30 m bar (reference CV-KF: 0.99)", mAfter < 1.30)
        val m4 = median(after4s)
        assertTrue("4 s post-turn median ${"%.3f".format(m4)} m >= 1.00 m bar (reference CV-KF: 0.68)", m4 < 1.00)
    }

    // ------------------------------------------------------------- step 4

    @Test
    fun step4_occlusionGap_forecastLostRearm() {
        val rng = Random(5027L)
        val clk = Clock()
        val kf = Kf.predictor(clock = { clk.nowMs })
        var t = 0L
        while (t < 5_000L) {
            t += 125L
            feed(kf, clk, noisyFix(rng, ::straightTruth, t), t)
        }
        // --- 5 s occlusion gap: no fixes, clock advances to lastFix + 5 s ---
        clk.nowMs = 10_000L
        val p = kf.predict(1000L) ?: error("predict must survive an occlusion gap (null only before first fix / after reset)")
        assertFinite("gap forecast", p)
        val lastFix = straightTruth(5_000L)   // truth position at the last fix
        val tf = straightTruth(11_000L)       // straight-line truth at now + horizon
        val err = norm(p.x - tf[0], p.y - tf[1], p.z - tf[2])
        val along = p.x - lastFix[0]          // distance pushed along the known heading
        val dx = p.x - lastFix[0]; val dy = p.y - lastFix[1]; val dz = p.z - lastFix[2]
        val dirCos = if (norm(dx, dy, dz) > 1e-9) dx / norm(dx, dy, dz) else 0.0
        assertTrue("gap forecast ${"%.2f".format(err)} m off straight-line truth — must stay bounded (< 14 m; a diverging or zeroing filter fails)", err < 14.0)
        assertTrue("gap forecast only moved ${"%.2f".format(along)} m along the heading after 6 s of look-ahead — the filter froze instead of coasting (need >= 4 m)", along >= 4.0)
        assertTrue("gap forecast heading off the known direction (cos=${"%.2f".format(dirCos)}, need >= 0.8)", dirCos >= 0.8)
        // --- 10 s total silence => lost ---
        clk.nowMs = 15_500L
        assertTrue("must be lost after 10.5 s of silence", kf.lost)
        // --- fresh fixes re-arm the filter at the new position ---
        val resume = 15_500L
        var k = 0L
        while (k < 8L) {
            k++
            val tNew = resume + 125L * k
            feed(kf, clk, noisyFix(rng, ::straightTruth, tNew), tNew)
        }
        assertFalse("a fresh fix must clear lost", kf.lost)
        val e = errAt1s(kf, ::straightTruth, resume + 1000L)
        assertTrue("post-rearm error ${"%.2f".format(e)} m >= 2.2 m bar (reference CV-KF: 0.85 after 8 fixes)", e < 2.2)
        // --- even a long silence after re-arm must stay finite, never null ---
        clk.nowMs = resume + 100_000L
        assertFinite("100 s silence after re-arm", kf.predict(1000L) ?: error("predict must not go null just because the stream is stale"))
    }
}
