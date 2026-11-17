package com.ryan.dronerelay.parallax

/**
 * Dumb placeholders so the kit compiles and the tests are RED for the right
 * reason. Delete/replace nothing here — implement your own classes (e.g.
 * ParallaxV2Estimator.kt, DepthScalerV2.kt) and repoint Parallax.estimator()
 * / Parallax.scaler() at them. See PARALLAX_GUIDE.md.
 */
class PlaceholderEstimator : ParallaxEstimator {
    override fun estimate(
        frames: List<GrayFrame>,
        poses: List<PoseSample>,
        intrinsics: Intrinsics,
    ): List<ParallaxPoint> =
        TODO("PARALLAX-2 steps 1-4: chained rotation-compensated KLT -> essential pose (floor 20 @1.5px) -> translation LENGTH from integrated velocity -> triangulate + confidence c=clip(b_par/(0.1*dist),0,1). See PARALLAX_GUIDE.md")
}

class PlaceholderScaler : DepthScaler {
    override fun robustScale(pairs: List<ScalePair>): ScaleResult =
        TODO("PARALLAX-2 step 5: s = median(parallax/pred) over pairs with confidence >= 1.0, require >= 8, else ScaleResult(null, nUsed). See PARALLAX_GUIDE.md")
}
