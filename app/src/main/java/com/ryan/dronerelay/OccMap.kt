package com.ryan.dronerelay

import kotlin.math.PI
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.min
import kotlin.math.sin

/** One confirmed obstacle hit in the home-relative world frame (north/east metres, up metres AGL-ground). */
class OccPoint(val northM: Float, val eastM: Float, val upM: Float, val tMs: Long)

/**
 * K-18 onboard metric polar map: a rolling home-relative N/E point cloud with the FROZEN python
 * clearance semantics on top. Pure Kotlin, no Android, JVM-unit-tested against python goldens
 * (tools/k18_gen_fixtures.py / K18OccMapTest).
 *
 * Ports, with provenance:
 *  - `polar_clearance` (follow_pilot.py L578): first-hit distance per 360/24-degree sector relative to
 *    the nose, bin 0 = straight ahead, bins CLOCKWISE, `bin = round(rel / (2pi/24)) % 24` (numpy rint ==
 *    Math.rint, both round-half-even). The proximity transform is `prox = 1 - clip(clearance,0,3)/3`, so an
 *    unseen / farther-than-3 m sector reports exactly prox 0 ("unseen = clear").
 *  - `ray_clear` (follow_pilot.py L229): distance to the nearest point in a beam of fixed angular
 *    half-width 0.35 rad, capped at RMAX = 8.0 — mirrored LITERALLY (abs(wrapped bearing delta) < half_w).
 *  - R_SAFE = 0.764 (0.614 contact + 0.15 margin, follow_pilot.py L80) and the [BoundaryMap] rule below.
 *
 * CONFIDENCE DEVIATION (honest): the python OccMap requires conf>=2 (a point seen twice) before it acts as
 * an obstacle. The phone map treats every stored point as confirmed — the writer (DepthCloudMapper) only
 * pushes points the camera actually measured, and TTL is the forgetting mechanism. The fixture cloud sets
 * conf=2 in python so the goldens match this semantics exactly.
 *
 * Thread model: ONE lock (the instance) guards the point list — the vision thread writes via [addCloud],
 * the pilot thread reads via [polarProximity]/[rayClear]. 4000 points x 24 bins per policy tick is cheap.
 */
class OccMap(
    val ttlMs: Long = 30_000L,          // card K-18: default TTL 30 s
    val capacity: Int = 4000,           // card K-18: cap 4000 pts, drop oldest
    private val rmax: Double = RMAX,
) : BoundaryMap {
    private val n = ArrayList<Float>(capacity)
    private val e = ArrayList<Float>(capacity)
    private val up = ArrayList<Float>(capacity)
    private val t = ArrayList<Long>(capacity)

    /** Points currently held (after the last prune). Cheap, for the log line. */
    @get:Synchronized var pointCount: Int = 0; private set

    /** Append a batch of confirmed hits (tMs = observation time). Prunes by TTL against the newest tMs seen, then caps. */
    @Synchronized
    fun addCloud(points: List<OccPoint>) {
        if (points.isEmpty()) return
        for (p in points) { n.add(p.northM); e.add(p.eastM); up.add(p.upM); t.add(p.tMs) }
        var newest = 0L
        for (i in t.indices) if (t[i] > newest) newest = t[i]
        var w = 0                                       // compact: drop expired, keep insertion order (oldest first)
        for (i in t.indices) if (newest - t[i] <= ttlMs) {
            if (w != i) { n[w] = n[i]; e[w] = e[i]; up[w] = up[i]; t[w] = t[i] }
            w++
        }
        while (n.size > w) { n.removeAt(n.size - 1); e.removeAt(e.size - 1); up.removeAt(up.size - 1); t.removeAt(t.size - 1) }
        val over = n.size - capacity                    // capacity cap: drop the OLDEST (list is oldest-first)
        if (over > 0) { repeat(over) { n.removeAt(0); e.removeAt(0); up.removeAt(0); t.removeAt(0) } }
        pointCount = n.size
    }

    /** Forget everything (engage / mode change). */
    @Synchronized
    fun reset() { n.clear(); e.clear(); up.clear(); t.clear(); pointCount = 0 }

    /**
     * The 24-bin polar proximity, EXACTLY the obs31 dims 0-23 convention: bin 0 straight ahead,
     * CLOCKWISE, prox = 1 - clip(first-hit clearance, 0, 3)/3, unseen => clearance 3 => prox 0.
     * yawRad = heading (world bearing of the nose, radians, north=0, clockwise+).
     */
    @Synchronized
    fun polarProximity(posN: Float, posE: Float, yawRad: Double): FloatArray {
        val dd = FloatArray(BC_BINS) { BC_RCAP }                       // unseen bins report exactly the cap
        synchronized(this) {
            for (i in n.indices) {
                val dn = n[i] - posN; val de = e[i] - posE
                val d = hypot(dn.toDouble(), de.toDouble())
                if (d >= BC_RCAP) continue                              // farther than the cap cannot change any bin
                val rel = wrap(atan2(de.toDouble(), dn.toDouble()) - yawRad)
                var bi = Math.rint(rel / (2.0 * PI / BC_BINS)).toInt() % BC_BINS
                if (bi < 0) bi += BC_BINS
                if (d < dd[bi]) dd[bi] = d.toFloat()
            }
        }
        return FloatArray(BC_BINS) { 1f - (min(dd[it], BC_RCAP.toFloat()) / BC_RCAP.toFloat()) }
    }

    /**
     * `ray_clear` (follow_pilot.py L229) mirrored literally: nearest point distance in a beam of half-width
     * 0.35 rad around `bearingRad` (world bearing, north=0 clockwise+), capped at RMAX. bearing convention:
     * atan2(east, north) — same atan2(dy, dx) as python's NED code.
     */
    @Synchronized
    fun rayClear(posN: Float, posE: Float, bearingRad: Double): Double {
        var best = rmax
        for (i in n.indices) {
            val dn = n[i] - posN; val de = e[i] - posE
            val d = hypot(dn.toDouble(), de.toDouble())
            if (d >= best || d >= rmax) continue
            if (kotlin.math.abs(wrap(atan2(de.toDouble(), dn.toDouble()) - bearingRad)) < HALF_W) best = d
        }
        return best
    }

    /**
     * K-18 frozen rule (documented choice, per card): the corridor toward `dirN,dirE` is free only to what
     * the camera CONFIRMED, minus the keep-out: freeAlong == (rayClear - R_SAFE) >= distM. This is the
     * stop_v envelope read at the boundary level (space within clear - 0.764 m of a confirmed point is the
     * only space a stop-from-here can be trusted for); the numeric stop-speed shield itself lives in
     * [StopShield] and the DriftGuard applies this as its boundary predicate.
     */
    override fun freeAlong(originNorthM: Float, originEastM: Float, dirN: Float, dirE: Float, distM: Float): Boolean {
        if (distM <= 0f) return true
        val clear = rayClear(originNorthM, originEastM, atan2(dirE.toDouble(), dirN.toDouble()))
        return clear - R_SAFE >= distM
    }

    companion object {
        const val R_SAFE = 0.764                 // follow_pilot.py L80 (0.614 + 0.15, FOL17 locked)
        const val RMAX = 8.0                     // follow_pilot.py L91
        const val HALF_W = 0.35                  // ray_clear half-width rad (frozen default, follow_pilot.py L229)
        const val BC_BINS = 24                   // follow_pilot.py L565
        const val BC_RCAP = 3.0f                 // follow_pilot.py L565

        /** (x + pi) % (2 pi) - pi exactly like python wrap(). */
        fun wrap(x: Double): Double {
            var w = (x + PI) % (2.0 * PI)
            if (w < 0.0) w += 2.0 * PI
            return w - PI
        }
    }
}
