package com.ryan.dronerelay

import kotlin.math.exp
import kotlin.math.max
import kotlin.math.min

/** A detection in NORMALISED frame coordinates (0..1, origin top-left). */
data class Det(val cls: Int, val score: Float, val x1: Float, val y1: Float, val x2: Float, val y2: Float) {
    val cx get() = (x1 + x2) / 2f
    val cy get() = (y1 + y2) / 2f
    val w get() = x2 - x1
    val h get() = y2 - y1
}

object Classes {
    // COCO ids the app cares about
    val names = mapOf(0 to "person", 1 to "bicycle", 2 to "car", 3 to "motorcycle", 5 to "bus", 7 to "truck")
    fun name(c: Int) = names[c] ?: "cls$c"
    val vehicles = setOf(2, 3, 5, 7)
    /** Preferred box height (fraction of frame height) when following, by class. Tunable. */
    fun followHeight(c: Int) = when (c) { 0 -> 0.40f; 1 -> 0.30f; 3 -> 0.30f; else -> 0.25f }
}

/** Pure decode of YOLOX raw output [N x (5+nc)] -> detections; verified against the Python reference on a real photo. */
object Yolox {
    const val SIZE = 416
    private val strides = intArrayOf(8, 16, 32)

    /**
     * @param out flattened [3549 x 85] raw network output
     * @param scale letterbox scale used on input (pixels in 416-space per source pixel); boxes are divided by it
     * @param srcW,srcH source frame size in pixels (used to normalise)
     */
    fun decode(out: FloatArray, nc: Int, conf: Float, nmsIou: Float, scale: Float, srcW: Int, srcH: Int, keep: Set<Int>): List<Det> {
        val stride = 5 + nc
        val cands = ArrayList<Det>()
        var idx = 0
        for (s in strides) {
            val n = SIZE / s
            for (gy in 0 until n) for (gx in 0 until n) {
                val o = idx * stride; idx++
                val obj = out[o + 4]
                if (obj < conf * 0.5f) continue
                var best = -1; var bs = 0f
                for (c in 0 until nc) { val v = out[o + 5 + c]; if (v > bs) { bs = v; best = c } }
                val score = obj * bs
                if (score < conf || best !in keep) continue
                val cx = (out[o] + gx) * s; val cy = (out[o + 1] + gy) * s
                val w = exp(out[o + 2].toDouble()).toFloat() * s; val h = exp(out[o + 3].toDouble()).toFloat() * s
                cands += Det(best, score,
                    ((cx - w / 2) / scale / srcW).coerceIn(0f, 1f), ((cy - h / 2) / scale / srcH).coerceIn(0f, 1f),
                    ((cx + w / 2) / scale / srcW).coerceIn(0f, 1f), ((cy + h / 2) / scale / srcH).coerceIn(0f, 1f))
            }
        }
        return nms(cands, nmsIou)
    }

    fun iou(a: Det, b: Det): Float {
        val iw = max(0f, min(a.x2, b.x2) - max(a.x1, b.x1)); val ih = max(0f, min(a.y2, b.y2) - max(a.y1, b.y1))
        val inter = iw * ih
        return inter / (a.w * a.h + b.w * b.h - inter + 1e-9f)
    }

    fun nms(dets: List<Det>, thr: Float): List<Det> {
        val sorted = dets.sortedByDescending { it.score }
        val kept = ArrayList<Det>()
        for (d in sorted) if (kept.none { it.cls == d.cls && iou(it, d) > thr }) kept += d
        return kept
    }
}

/**
 * Monocular range from apparent size: range = real_height / (box_height_fraction * C), where C = 2*tan(vertical FOV/2) of the camera.
 * Default C assumes the Mini's video is its full-width 16:9 crop (about 44 degrees vertical); the real value is CALIBRATED on the phone by
 * standing the target at a known distance. Typical-height assumptions make this ROUGH (+-20-30%): people vary, a bicycle box may or may not
 * include the rider, a box cut off at the frame edge is useless (those samples are ignored).
 */
object Range {
    @Volatile var c = 0.815f
    fun realHeightM(cls: Int) = when (cls) { 0 -> 1.7f; 1 -> 1.0f; 2 -> 1.5f; 3 -> 1.2f; 5 -> 3.0f; 7 -> 2.8f; else -> 1.5f }
    fun estimate(cls: Int, boxH: Float) = realHeightM(cls) / (boxH * c)
    fun calibrate(cls: Int, boxH: Float, knownM: Float) { c = (realHeightM(cls) / (boxH * knownM)).coerceIn(0.4f, 1.6f) }
    fun touchesEdge(d: Det) = d.y1 < 0.01f || d.y2 > 0.99f
    const val FT = 3.28084f
}

class Track(val id: Int, var cls: Int, var box: Det, var firstMs: Long, var lastSeenMs: Long) {
    var vx = 0f; var vy = 0f          // box-centre velocity RELATIVE TO THE BACKGROUND, normalised units per second
    var rangeM = Float.NaN            // smoothed range estimate, NaN until a usable (not edge-cut) box has been seen
    var embedding: FloatArray? = null // appearance fingerprint of the last-seen box ([ReID]), refreshed by PerceptionEngine for persons
    var embMs = 0L                    // when [embedding] was last computed (0 = unknown); identity streaks count DISTINCT embeddings
    var idScore = Float.NaN           // last similarity of this track to the followed person's gallery ([TargetIdentity]); NaN = not scored
    var lostMs = 0L                   // ms since lastSeenMs, refreshed on every Tracker.update
    var exitSide = 0f                 // set when the track loses its last match: +1 leaving right, -1 leaving left
    // global camera pose (CameraMotion accumulator snapshot) at this track's last match: predictions and velocity
    // learning subtract it so a panning camera does not move the expected position or pollute vx/vy
    var camX = 0.0; var camY = 0.0; var camSin = 0.0; var camCos = 1.0; var camLogS = 0.0
    fun updateRange() {
        if (Range.touchesEdge(box)) return
        val r = Range.estimate(cls, box.h)
        rangeM = if (rangeM.isNaN()) r else 0.7f * rangeM + 0.3f * r
    }
    var hits = 1
    val ageMs get() = lastSeenMs - firstMs
    fun predicted(nowMs: Long): Det {
        val dt = ((nowMs - lastSeenMs).coerceIn(0L, 2000L)) / 1000f
        return Det(box.cls, box.score, box.x1 + vx * dt, box.y1 + vy * dt, box.x2 + vx * dt, box.y2 + vy * dt)
    }
    /** Predicted box carried by the camera: [cam] maps previous-frame image points to this frame (centre + size). */
    fun predicted(nowMs: Long, cam: CamMotion): Det {
        val p = predicted(nowMs)
        if (cam.source == CamMotion.Source.None) return p
        val c = cam.mapPoint(p.cx.toDouble(), p.cy.toDouble())
        val w = (p.w * cam.scale).toFloat(); val h = (p.h * cam.scale).toFloat()
        return Det(p.cls, p.score, (c.first - w / 2).toFloat(), (c.second - h / 2).toFloat(), (c.first + w / 2).toFloat(), (c.second + h / 2).toFloat())
    }
}

/**
 * Answer to "is this detection the same person as this long-lost track's embedding?" The engine wires ReIdNet
 * ([ReIdAppearanceGate]); tests inject an oracle. Must be cheap and side-effect free. When appearance is unknown
 * or cannot be computed, return FALSE: a long-gap id stays lost and the detection gets a fresh id — a miss costs
 * one re-lock cycle, a false pass is exactly the wrong-person bug this gate exists to prevent.
 */
interface AppearanceGate {
    fun sameAsLost(trackEmb: FloatArray?, det: Det): Boolean
}

/**
 * ByteTrack-style tracker (the idea: match high-score boxes first, then use low-score boxes to keep existing tracks alive through
 * partial occlusion). Tracks are KEPT LONG after loss (keepLostMs, default 25 s >= the 10 s requirement) so the same id can be
 * resumed; update() itself returns only tracks seen on this frame. maxLostMs is IGNORED, kept only so old callers still compile.
 *
 * TRK-1 (camera motion + long-gap appearance gate):
 *  - With a [CamMotion] passed to update(), predicted boxes are carried by the camera (a lost track's expected position moves
 *    with the background) and the learned vx/vy are BACKGROUND-RELATIVE (the camera shift since the track's last match is
 *    subtracted before the EMA), so a panning camera neither fragments the id nor bakes the pan into the person's velocity.
 *  - LONG-GAP RULE: a track lost for more than longGapMs (default 700 ms) may NOT be re-associated by IoU at all. Its id only
 *    continues through appearance re-acquisition: an unmatched detection within IoU ~0.2 of its camera-carried predicted box
 *    whose appearance passes [AppearanceGate.sameAsLost]. gate = null (no appearance available) means long-gap tracks simply
 *    never re-acquire — that is the point: IoU alone re-locking after a long gap is the wrong-person bug.
 * PERF NOTE: with keepLostMs = 25 s the kept-track list can grow in busy scenes, and associate() costs O(tracks x dets) per
 * update; the long-gap skip bounds the IoU part to recently-lost tracks.
 */
class Tracker(private val highScore: Float = 0.5f, private val lowScore: Float = 0.15f,
              @Deprecated("ignored, kept for API compat; expiry uses keepLostMs")
              private val maxLostMs: Long = 1500,
              private val keepLostMs: Long = 25000,    // a track may re-acquire until this long after its last sighting
              private val longGapMs: Long = 700) {    // beyond this gap IoU association stops; only appearance re-acquisition continues the id
    private var nextId = 1
    val tracks = ArrayList<Track>()

    // accumulated global camera pose since tracker start (per-frame CamMotion composed here)
    private var camX = 0.0; private var camY = 0.0
    private var camSin = 0.0; private var camCos = 1.0; private var camLogS = 0.0

    /** Camera motion from a track's last-match frame to now (translation sums; rot/scale compose exactly). */
    private fun relCam(t: Track): CamMotion {
        val s = camSin; val c = camCos
        val sinRel = s * t.camCos - c * t.camSin
        val cosRel = c * t.camCos + s * t.camSin
        return CamMotion(camX - t.camX, camY - t.camY, sinRel, cosRel, Math.exp(camLogS - t.camLogS), 0, CamMotion.Source.Flow)
    }

    fun update(dets: List<Det>, nowMs: Long, cam: CamMotion = CamMotion.NONE, gate: AppearanceGate? = null): List<Track> {
        camX += cam.dx; camY += cam.dy
        if (cam.source != CamMotion.Source.None) {
            val nc = camCos * cam.cosRot - camSin * cam.sinRot
            val ns = camSin * cam.cosRot + camCos * cam.sinRot
            val r = Math.hypot(nc, ns)
            if (r > 1e-9) { camCos = nc / r; camSin = ns / r }
            if (cam.scale != 1.0 && cam.scale > 0.0) camLogS += kotlin.math.ln(cam.scale)
        }
        val high = dets.filter { it.score >= highScore }.toMutableList()
        val low = dets.filter { it.score in lowScore..highScore }.toMutableList()
        val unmatched = tracks.toMutableList()
        val aliveBefore = HashSet<Track>()
        for (t in tracks) if (t.lostMs == 0L) aliveBefore += t

        fun match(t: Track, d: Det) {
            val dt = ((nowMs - t.lastSeenMs).coerceAtLeast(1L)) / 1000f
            // velocity EXCLUDING the camera shift since this track's last match: what the PERSON did, not what the pan did
            val nvx = ((d.cx - t.box.cx).toDouble() - (camX - t.camX)) / dt
            val nvy = ((d.cy - t.box.cy).toDouble() - (camY - t.camY)) / dt
            t.vx = 0.6f * t.vx + 0.4f * nvx.coerceIn(-2.0, 2.0).toFloat(); t.vy = 0.6f * t.vy + 0.4f * nvy.coerceIn(-2.0, 2.0).toFloat()
            t.box = d; t.lastSeenMs = nowMs; t.hits++; t.updateRange()
            t.camX = camX; t.camY = camY; t.camSin = camSin; t.camCos = camCos; t.camLogS = camLogS
        }

        fun associate(pool: MutableList<Det>, minIou: Float) {
            val pairs = ArrayList<Triple<Float, Track, Det>>()
            for (t in unmatched) {
                if (nowMs - t.lastSeenMs > longGapMs) continue      // LONG-GAP RULE: no IoU re-association past longGapMs
                val p = t.predicted(nowMs, relCam(t))
                for (d in pool) if (d.cls == t.cls) { val i = Yolox.iou(p, d); if (i >= minIou) pairs += Triple(i, t, d) }
            }
            pairs.sortByDescending { it.first }
            val usedT = HashSet<Track>(); val usedD = HashSet<Det>()
            for ((_, t, d) in pairs) {
                if (t in usedT || d in usedD) continue
                usedT += t; usedD += d
                match(t, d)
            }
            unmatched.removeAll(usedT); pool.removeAll(usedD)
        }
        associate(high, 0.3f)
        associate(low, 0.5f)

        // appearance re-acquisition for long-gap tracks only: a still-unmatched detection near the camera-carried
        // predicted box continues the SAME id iff the gate vouches for it; gate==null -> never re-acquire after longGapMs.
        if (gate != null) for (t in unmatched) {
            if (nowMs - t.lastSeenMs <= longGapMs) continue
            val p = t.predicted(nowMs, relCam(t))
            var bestD: Det? = null; var bestI = 0.0
            for (d in high + low) if (d.cls == t.cls) {
                val i = Yolox.iou(p, d).toDouble()
                if (i >= 0.2 && i > bestI) { bestI = i; bestD = d }
            }
            val d = bestD ?: continue
            if (!gate.sameAsLost(t.embedding, d)) continue
            high.remove(d); low.remove(d)
            match(t, d)
        }

        for (d in high) tracks += Track(nextId++, d.cls, d, nowMs, nowMs).also {
            it.updateRange(); it.camX = camX; it.camY = camY; it.camSin = camSin; it.camCos = camCos; it.camLogS = camLogS
        }
        for (t in tracks) {
            t.lostMs = nowMs - t.lastSeenMs
            // the update where a track goes from matched to unmatched: remember which way it left the frame
            if (t.lostMs > 0 && t in aliveBefore)
                t.exitSide = if (t.vx > 0.1f) 1f
                             else if (t.vx < -0.1f) -1f
                             else if (t.box.cx > 0.5f) 1f else if (t.box.cx < 0.5f) -1f else 1f
        }
        tracks.removeAll { nowMs - it.lastSeenMs > keepLostMs }
        return tracks.filter { it.lastSeenMs == nowMs }
    }

    fun byId(id: Int) = tracks.firstOrNull { it.id == id }
    fun reset() { tracks.clear() }
}

object ObstacleGrid {
    /**
     * Reduce a relative-depth map (larger value = closer, e.g. Depth Anything output) to a 3 x 5 grid of closeness 0..1
     * using the 90th percentile per cell, normalised against the frame's own range (EMA-smoothed by the caller via [Norm]).
     */
    class Norm { var lo = 0f; var hi = 1f; var init = false
        fun update(l: Float, h: Float) { if (!init) { lo = l; hi = h; init = true } else { lo += 0.2f * (l - lo); hi += 0.2f * (h - hi) } } }

    fun reduce(depth: FloatArray, w: Int, h: Int, norm: Norm, nowMs: Long): Pair<ObstacleInfo, FloatArray> {
        val sorted = depth.copyOf().also { it.sort() }
        norm.update(sorted[(sorted.size * 0.05f).toInt()], sorted[(sorted.size * 0.99f).toInt()])
        val span = max(norm.hi - norm.lo, 1e-3f)
        val grid = FloatArray(15)
        val buf = ArrayList<Float>()
        for (r in 0 until 3) for (c in 0 until 5) {
            buf.clear()
            val y0 = r * h / 3; val y1 = (r + 1) * h / 3; val x0 = c * w / 5; val x1 = (c + 1) * w / 5
            var y = y0; while (y < y1) { var x = x0; while (x < x1) { buf += depth[y * w + x]; x += 2 }; y += 2 }
            buf.sort()
            val p90 = buf[(buf.size * 0.9f).toInt().coerceAtMost(buf.size - 1)]
            grid[r * 5 + c] = ((p90 - norm.lo) / span).coerceIn(0f, 1f)
        }
        // rows 0-1 are the flight band (row 2 is mostly ground); columns 1-3 ahead, 0-1 left, 3-4 right
        fun m(vararg i: Int) = i.maxOf { grid[it] }
        val front = m(1, 2, 3, 6, 7, 8)
        val left = m(0, 1, 5, 6)
        val right = m(3, 4, 8, 9)
        return Pair(ObstacleInfo(front, left, right, nowMs), grid)
    }
}
