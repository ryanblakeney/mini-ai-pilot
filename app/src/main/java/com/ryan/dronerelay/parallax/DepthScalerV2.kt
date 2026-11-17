package com.ryan.dronerelay.parallax

/**
 * PARALLAX-2 step 5 (PARALLAX_GUIDE.md): robust metric scale for the depth net.
 *
 * s = median(parallax / pred) over pairs with confidence >= 1.0 ONLY — the
 * fixture's low-confidence pairs are contaminated on purpose (~0.5-0.6x), and
 * one confident pair is a 2.3x outlier: the median absorbs it, a mean blows
 * up. Fewer than 8 confident pairs -> ScaleResult(null, nUsed): never scale
 * the net on a handful of noisy points.
 */
class DepthScalerV2 : DepthScaler {

    override fun robustScale(pairs: List<ScalePair>): ScaleResult {
        val confident = pairs.filter { it.confidence >= 1.0 }
        if (confident.size < MIN_CONFIDENT_PAIRS) return ScaleResult(null, confident.size)
        val ratios = confident
            .map { it.parallaxDepthM / it.predDepthM }
            .filter { it.isFinite() && it > 0.0 }
            .sorted()
        if (ratios.size < MIN_CONFIDENT_PAIRS) return ScaleResult(null, confident.size)
        val n = ratios.size
        val median = if (n % 2 == 1) ratios[n / 2] else 0.5 * (ratios[n / 2 - 1] + ratios[n / 2])
        return ScaleResult(median, confident.size)
    }

    private companion object {
        const val MIN_CONFIDENT_PAIRS = 8
    }
}
