package com.ryan.dronerelay.live

import com.ryan.dronerelay.Geo
import com.ryan.dronerelay.Telemetry
import com.ryan.dronerelay.pilot.map.GridPose

/** One navigation sample in the local NED frame (origin = home fix), with the angles we want to check against the camera. */
data class NavSample(
    val tMs: Long, val north: Float, val east: Float, val down: Float,
    val velN: Float, val velE: Float, val velD: Float,
    val yawDeg: Float, val pitchDeg: Float, val rollDeg: Float, val gimbalPitchDeg: Float,
    val altM: Float, val ultrasonicM: Float, val ultrasonicUsed: Boolean, val flying: Boolean, val sats: Int,
) {
    val valid get() = north.isFinite() && east.isFinite() && down.isFinite() && yawDeg.isFinite()
    val groundSpeed get() = Math.hypot(velN.toDouble(), velE.toDouble()).toFloat()
}

/**
 * Telemetry -> NED samples + time-interpolated lookup. The video lags the telemetry (decode + link, ~[videoLagMs]): the pose that matches
 * a frame that ARRIVES at time t is the telemetry from t - lag. Fix (c): the camera pitch is the REAL gimbal pitch from telemetry
 * (not a constant); aircraft pitch/roll and gimbal are both kept so the log can show whether the gimbal angle is earth-referenced.
 */
class PoseHistory(private val capacity: Int = 400, val videoLagMs: Long = 200L) {
    private val buf = ArrayDeque<NavSample>()
    private var homeLat = Double.NaN; private var homeLon = Double.NaN

    /** Every telemetry sample, WITH OR WITHOUT a GPS fix (north/east/down NaN without one): attitude + height + velocity for the
     *  ground-pair scale fit, which needs no position (PIVOT audit 2026-11-19: the 11-18 tape walk had no fix for 160 s and every
     *  frame in that time was unscaled because the whole pose was dropped). */
    private val att = ArrayDeque<NavSample>()

    @Synchronized fun add(t: Telemetry): NavSample? {
        val a = NavSample(t.tMs, Float.NaN, Float.NaN, Float.NaN, t.velN.toFloat(), t.velE.toFloat(), t.velD.toFloat(), t.yaw.toFloat(), t.pitch.toFloat(), t.roll.toFloat(),
            t.gimbalPitch.toFloat(), t.altM.toFloat(), t.ultrasonicM.toFloat(), t.ultrasonicUsed, t.flying, t.sats)
        if (a.yawDeg.isFinite() && a.gimbalPitchDeg.isFinite() && (att.isEmpty() || a.tMs > att.last().tMs)) { att.addLast(a); while (att.size > capacity) att.removeFirst() }
        if (!t.lat.isFinite() || !t.lon.isFinite() || (t.lat == 0.0 && t.lon == 0.0)) return null
        if (homeLat.isNaN()) { if (t.homeSet && t.homeLat != 0.0) { homeLat = t.homeLat; homeLon = t.homeLon } else { homeLat = t.lat; homeLon = t.lon } }
        val (n, e) = Geo.northEast(homeLat, homeLon, t.lat, t.lon)
        val s = NavSample(t.tMs, n, e, -t.altM.toFloat(), t.velN.toFloat(), t.velE.toFloat(), t.velD.toFloat(), t.yaw.toFloat(), t.pitch.toFloat(), t.roll.toFloat(),
            t.gimbalPitch.toFloat(), t.altM.toFloat(), t.ultrasonicM.toFloat(), t.ultrasonicUsed, t.flying, t.sats)
        if (!s.valid) return null
        if (buf.isNotEmpty() && s.tMs <= buf.last().tMs) return null               // out of order / duplicate clock: ignore
        buf.addLast(s); while (buf.size > capacity) buf.removeFirst()
        return s
    }

    @Synchronized fun latest(): NavSample? = buf.lastOrNull()
    @Synchronized fun samples(fromMs: Long, toMs: Long): List<NavSample> = buf.filter { it.tMs in fromMs..toMs }

    /** Linear interpolation at [tMs] (clamped to the ends; null when empty or the nearest sample is older than [maxGapMs]). */
    @Synchronized fun at(tMs: Long, maxGapMs: Long = 1500L): NavSample? = interp(buf, tMs, maxGapMs)

    /** Attitude/height/velocity at [tMs] whether or not GPS has a fix (position fields NaN when it has none). */
    @Synchronized fun attitudeAt(tMs: Long, maxGapMs: Long = 1500L): NavSample? = interp(att, tMs, maxGapMs)

    private fun interp(buf: ArrayDeque<NavSample>, tMs: Long, maxGapMs: Long): NavSample? {
        if (buf.isEmpty()) return null
        val first = buf.first(); val last = buf.last()
        if (tMs <= first.tMs) return if (first.tMs - tMs <= maxGapMs) first else null
        if (tMs >= last.tMs) return if (tMs - last.tMs <= maxGapMs) last else null
        var lo = 0; var hi = buf.size - 1
        while (hi - lo > 1) { val mid = (lo + hi) ushr 1; if (buf[mid].tMs <= tMs) lo = mid else hi = mid }
        val a = buf[lo]; val b = buf[hi]
        val k = ((tMs - a.tMs).toFloat() / (b.tMs - a.tMs).coerceAtLeast(1)).coerceIn(0f, 1f)
        fun l(x: Float, y: Float) = x + k * (y - x)
        fun ang(x: Float, y: Float): Float { var d = (y - x) % 360f; if (d > 180f) d -= 360f; if (d < -180f) d += 360f; return x + k * d }
        return NavSample(tMs, l(a.north, b.north), l(a.east, b.east), l(a.down, b.down), l(a.velN, b.velN), l(a.velE, b.velE), l(a.velD, b.velD),
            ang(a.yawDeg, b.yawDeg), l(a.pitchDeg, b.pitchDeg), l(a.rollDeg, b.rollDeg), l(a.gimbalPitchDeg, b.gimbalPitchDeg), l(a.altM, b.altM),
            if (k < 0.5f) a.ultrasonicM else b.ultrasonicM, if (k < 0.5f) a.ultrasonicUsed else b.ultrasonicUsed, a.flying && b.flying, minOf(a.sats, b.sats))
    }

    /** The pose the grid wants for a frame that arrived at [frameArrivalMs]; camera pitch = the live gimbal pitch (fix c). */
    fun gridPoseForFrame(frameArrivalMs: Long): GridPose? {
        val s = at(frameArrivalMs - videoLagMs) ?: return null
        return GridPose(frameArrivalMs, s.north, s.east, s.down, s.yawDeg, s.gimbalPitchDeg)
    }
}
