package com.ryan.dronerelay.parallax

import com.ryan.dronerelay.pilot.map.CameraRays
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.GridPose

/**
 * PARALLAX-2 guide step 6: the ground plane as a second metric-height source.
 *
 * Pure math only — this package never imports DJI SDK types. The flight stack
 * adapts its ultrasonic/ToF telemetry to this interface upstream (the reading is
 * "being used" exactly when the firmware is actually holding altitude with it).
 */
interface UltrasonicSource {
    /** Slant height of the vehicle above the ground, metres; null = no reading. */
    val heightM: Double?

    /** True only while the altitude fuse is actually using this sensor. */
    val isBeingUsed: Boolean
}

/**
 * Ground-plane scale for the depth net: a ray whose unit world direction dips
 * by `dz` (> 0 = below the horizon) meets flat ground at slant range `h / dz`
 * when the vehicle hovers h m above it. Sampled like RollingGrid.update does —
 * the cfg.raysY x cfg.raysX grid through CameraRays — with the same confidence
 * gate; rays at or above the flat-ray cutoff carry no ground truth and are
 * dropped. The pairs feed the frozen DepthScalerV2 (its >= 8 confident-pairs
 * rule applies to ground pairs too), so the verdict shape is ScaleResult.
 */
class GroundPlaneScaler(val cfg: GridConfig = GridConfig(), private val scaler: DepthScaler = DepthScalerV2()) {

    /** A reading counts only while actively used, present, and inside the sensor's
     *  trustworthy band (the Mavic flow/sonic works to ~5 m; below 0.1 m returns
     *  are ground-bloom junk). */
    fun usable(us: UltrasonicSource): Boolean {
        val h = us.heightM
        return us.isBeingUsed && h != null && h.isFinite() && h in HEIGHT_MIN_M..HEIGHT_MAX_M
    }

    /** One full-confidence ScalePair per usable downward ray: pred from the depth
     *  frame at that pixel, parallax = geometric ground range h / dz. Empty when
     *  the reading is not [usable] or the pose is invalid. */
    fun scalePairs(pose: GridPose, frame: DepthFrame, us: UltrasonicSource): List<ScalePair> {
        if (!pose.valid) return emptyList()
        val h = us.heightM
        if (!(us.isBeingUsed && h != null && h.isFinite() && h in HEIGHT_MIN_M..HEIGHT_MAX_M)) return emptyList()
        val dirs = CameraRays.directions(pose, frame, cfg)
        val out = ArrayList<ScalePair>()
        for (ri in 0 until cfg.raysY) {
            val row = CameraRays.pixelOf(ri, cfg.raysY, frame.height)
            for (ci in 0 until cfg.raysX) {
                val col = CameraRays.pixelOf(ci, cfg.raysX, frame.width)
                if (frame.confAt(row, col) < cfg.minConf) continue
                val pred = frame.at(row, col).toDouble()
                if (!pred.isFinite() || pred <= 0.0) continue
                val i3 = 3 * (ri * cfg.raysX + ci)
                val dd = dirs[i3 + 2].toDouble() // world-down component (NED: down positive)
                if (dd < MIN_SIN_DOWN) continue   // horizon or above: no ground under this ray
                val groundM = h / dd              // slant range to the flat ground plane
                if (!groundM.isFinite() || groundM > cfg.maxRayM) continue
                out.add(ScalePair(pred, groundM, 1.0))
            }
        }
        return out
    }

    /** Robust scale decision from the ground pairs (DepthScalerV2 rules, so
     *  ScaleResult(null, n < 8) flags "not enough usable ground"). */
    fun robustScale(pose: GridPose, frame: DepthFrame, us: UltrasonicSource): ScaleResult =
        scaler.robustScale(scalePairs(pose, frame, us))

    companion object {
        const val HEIGHT_MIN_M = 0.1
        const val HEIGHT_MAX_M = 5.0
        /** Minimum sin(depression) for a usable ground ray (~14.5 deg below the
         *  horizon): near-grazing rays blow h/dz up past the ring and turn every
         *  pitch error into metres of false scale. */
        const val MIN_SIN_DOWN = 0.25
    }
}
