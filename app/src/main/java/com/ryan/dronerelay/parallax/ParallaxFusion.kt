package com.ryan.dronerelay.parallax

import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.MemoryGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * PARALLAX-2 step 6: fuse metric parallax into the MAP-1 rolling memory grid.
 *
 * Two jobs, both strictly through the PUBLIC MemoryGrid surface (updateCell /
 * queryCell / cfg) + VoxelKeys — the frozen MAP-1 store is never forked or
 * mutated from the inside:
 *
 *  1. [ingestRays] — each confident parallax point becomes a world ray from the
 *     pose (camera basis + pitch/yaw math copied from CameraRays: rows right /
 *     down / forward, NED, negative camPitchDeg = looking down) and a walk that
 *     mirrors RollingGrid.walk's Amanatides-Woo traversal: FREE (cfg.lFree) on
 *     every cell before the end cell, the end cell a strong hit at
 *     1.5 * cfg.lHit (OctoMap clamps to cfg.lMax inside updateCell — parallax
 *     triangulation is far more trustworthy than one depth ray). Points with
 *     confidence <= 0.05 (FOE / yaw-only rejection upstream) or distM beyond
 *     cfg.maxRayM insert nothing at all; the whole frame is stamped pose.tMs.
 *
 *  2. [scalePairsFor] / [correctedFrame] / [fuse] — the depth frame is checked
 *     against parallax truth at each point's own pixel; DepthScalerV2 (frozen)
 *     decides the robust scale; a NEW DepthFrame carries it (the input frame is
 *     never mutated). Below the confident-pair threshold the original frame is
 *     returned with the ScaleResult(null, n) flag — never scale on a handful.
 */
class ParallaxFusion {

    /** Outcome of [fuse]: the (possibly rescaled) frame, the scale verdict, and
     *  how many points actually walked a ray. */
    data class FusionResult(val frame: DepthFrame, val scale: ScaleResult, val pointsIngested: Int)

    /** One ScalePair per parallax point, sampled at the point's anchor pixel
     *  (pred = depth.at(row, col), parallax = distM, confidence = the point's
     *  own confidence). Points whose pixel has no usable prediction are skipped. */
    fun scalePairsFor(frame: DepthFrame, points: List<ParallaxPoint>): List<ScalePair> {
        val out = ArrayList<ScalePair>(points.size)
        for (p in points) {
            if (!p.distM.isFinite() || p.distM <= 0.0) continue
            val row = pixelIndex(p.v, frame.height)
            val col = pixelIndex(p.u, frame.width)
            val pred = frame.at(row, col).toDouble()
            if (!pred.isFinite() || pred <= 0.0) continue
            out.add(ScalePair(pred, p.distM, p.confidence))
        }
        return out
    }

    /** Apply [scale] as a NEW DepthFrame (same clock, dims and intrinsics); a
     *  null scale (flagged unscaled) returns the original frame untouched. */
    fun correctedFrame(frame: DepthFrame, scale: ScaleResult): DepthFrame {
        val s = scale.scale ?: return frame
        val meters = FloatArray(frame.meters.size) { i -> (frame.meters[i] * s).toFloat() }
        return DepthFrame(frame.tMs, frame.width, frame.height, frame.fx, frame.fy, frame.cx, frame.cy,
            meters, frame.conf?.copyOf())
    }

    /**
     * Walk one ray per usable point into [grid] (gates: pose valid, confidence
     * > 0.05, 0 < distM <= cfg.maxRayM of the grid). Returns the number of
     * points ingested. nowMs = pose.tMs for every cell touched.
     */
    fun ingestRays(grid: MemoryGrid, pose: GridPose, frame: DepthFrame, points: List<ParallaxPoint>): Int {
        if (!pose.valid) return 0
        val cfg = grid.cfg
        var n = 0
        for (p in points) {
            if (!p.confidence.isFinite() || p.confidence <= MIN_POINT_CONF) continue
            if (!p.distM.isFinite() || p.distM <= 0.0 || p.distM > cfg.maxRayM) continue
            val d = rayDir(pose, frame, p.u, p.v)
            walk(grid, pose, d[0], d[1], d[2], p.distM + HIT_MARGIN_M, pose.tMs)
            n++
        }
        return n
    }

    /** Correct the frame from parallax truth, then ingest the points: one call
     *  for the whole frame (scale first so downstream depth passes see it too). */
    fun fuse(grid: MemoryGrid, pose: GridPose, frame: DepthFrame, points: List<ParallaxPoint>,
             scaler: DepthScaler = DepthScalerV2()): FusionResult {
        val res = scaler.robustScale(scalePairsFor(frame, points))
        val corrected = correctedFrame(frame, res)
        val n = ingestRays(grid, pose, frame, points)
        return FusionResult(corrected, res, n)
    }

    // ------------------------------------------------------------------ internals

    /** Pixel index (not ray subsample) of a continuous pixel coordinate: pixel i
     *  covers [i, i+1) — the same centre-at-i+0.5 system CameraRays documents. */
    private fun pixelIndex(px: Double, size: Int): Int =
        if (!px.isFinite()) 0 else floor(px).toInt().coerceIn(0, size - 1)

    /** Unit world direction of pixel (u, v): CameraRays' camera basis (forward /
     *  right / camera-down from GridPose.yawDeg + camPitchDeg, NED) with the
     *  point's CONTINUOUS pixel coords — no +0.5 index shift, u and v are already
     *  sub-pixel feature positions in the frame's pixel system. */
    private fun rayDir(pose: GridPose, frame: DepthFrame, u: Double, v: Double): DoubleArray {
        val psi = Math.toRadians(pose.yawDeg.toDouble()); val b = Math.toRadians(pose.camPitchDeg.toDouble())
        val fx = cos(psi) * cos(b); val fy = sin(psi) * cos(b); val fz = -sin(b)
        val rx = -sin(psi); val ry = cos(psi); val rz = 0.0
        val dx = fy * rz - fz * ry; val dy = fz * rx - fx * rz; val dz = fx * ry - fy * rx
        val uu = (u - frame.cx) / frame.fx; val vv = (v - frame.cy) / frame.fy
        val x = uu * rx + vv * dx + fx; val y = uu * ry + vv * dy + fy; val z = uu * rz + vv * dz + fz
        val inv = 1.0 / sqrt(x * x + y * y + z * z)
        return doubleArrayOf(x * inv, y * inv, z * inv)
    }

    /** Amanatides-Woo 3-D DDA mirroring RollingGrid.walk, but on the PUBLIC
     *  grid: FREE cells before the end cell, the end cell the strong parallax hit. */
    private fun walk(grid: MemoryGrid, p: GridPose, dx: Double, dy: Double, dz: Double, len: Double, nowMs: Long) {
        val cfg = grid.cfg
        val c = cfg.cell.toDouble()
        var cn = floor(p.north / c).toInt(); var ce = floor(p.east / c).toInt(); var cd = floor(p.down / c).toInt()
        val endN = floor((p.north + dx * len) / c).toInt(); val endE = floor((p.east + dy * len) / c).toInt(); val endD = floor((p.down + dz * len) / c).toInt()
        val sn = if (dx > 0) 1 else -1; val se = if (dy > 0) 1 else -1; val sd = if (dz > 0) 1 else -1
        val inf = Double.POSITIVE_INFINITY
        val tdN = if (dx != 0.0) c / abs(dx) else inf; val tdE = if (dy != 0.0) c / abs(dy) else inf; val tdD = if (dz != 0.0) c / abs(dz) else inf
        var tmN = if (dx != 0.0) ((if (dx > 0) (cn + 1) * c else cn * c) - p.north) / dx else inf
        var tmE = if (dy != 0.0) ((if (dy > 0) (ce + 1) * c else ce * c) - p.east) / dy else inf
        var tmD = if (dz != 0.0) ((if (dz > 0) (cd + 1) * c else cd * c) - p.down) / dz else inf
        var guard = 3 * (cfg.ringX + cfg.ringY + cfg.ringZ)
        while (guard-- > 0) {
            val atEnd = cn == endN && ce == endE && cd == endD
            val key = VoxelKeys.packIdx(cn, ce, cd)
            if (atEnd) { grid.updateCell(key, HIT_DELTA_FACTOR * cfg.lHit, nowMs); return }
            grid.updateCell(key, cfg.lFree, nowMs)
            if (tmN <= tmE && tmN <= tmD) { if (tmN > len) { return }; cn += sn; tmN += tdN }
            else if (tmE <= tmD) { if (tmE > len) { return }; ce += se; tmE += tdE }
            else { if (tmD > len) { return }; cd += sd; tmD += tdD }
        }
    }

    private companion object {
        /** Upstream FOE / yaw-only rejection lands as confidence ~0; the frozen
         *  estimator contract is "no point with confidence > 0.05 is trusted". */
        const val MIN_POINT_CONF = 0.05
        /** Trust hint: triangulated parallax out-weighs a single depth ray — the
         *  OctoMap clamp (cfg.lMax) inside updateCell bounds the extra confidence. */
        const val HIT_DELTA_FACTOR = 1.5f
        /** Same convention as RollingGrid: a measured range ends ON the surface;
         *  probe this far behind it so boundary hits land deterministically. */
        const val HIT_MARGIN_M = 0.025
    }
}
