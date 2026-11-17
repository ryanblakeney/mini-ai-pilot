package com.ryan.dronerelay.pilot.predict

import com.ryan.dronerelay.pilot.ports.RobotState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertSame
import org.junit.Test

class LatencyPredictorTest {
    private fun st(tMs: Long, n: Float = 0f, e: Float = 0f, d: Float = 0f,
                   vn: Float = 0f, ve: Float = 0f, vd: Float = 0f, yaw: Float = 45f) =
        RobotState(tMs, n, e, d, vn, ve, vd, yaw)

    private fun close(a: Float, b: Float, eps: Float = 1e-3f) = assertEquals(b, a, eps)

    @Test fun firstSamplePassthrough() {
        val p = LatencyPredictor(0.3f)
        val s = st(1000, n = 1f, vn = 2f)
        assertSame(s, p.predict(s))
    }

    @Test fun constantVelocityPredictsPosPlusVLead() {
        val p = LatencyPredictor(0.3f)
        p.predict(st(0, n = 0f, e = 1f, d = 2f, vn = 2f, ve = -1f, vd = 0.5f))
        val out = p.predict(st(200, n = 0.4f, e = 0.8f, d = 2.1f, vn = 2f, ve = -1f, vd = 0.5f))
        close(out.north, 0.4f + 2f * 0.3f)
        close(out.east, 0.8f - 1f * 0.3f)
        close(out.down, 2.1f + 0.5f * 0.3f)
        close(out.velN, 2f)                       // accel 0 -> velocity unchanged
        close(out.yawDeg, 45f)                    // yaw never touched
    }

    @Test fun acceleratingSeriesLeadsBeyondLinear() {
        val p = LatencyPredictor(0.3f)
        // constant 1 m/s, then a step to 2 m/s over 100 ms -> a = 10 m/s^2 clamped to 3.0
        p.predict(st(0, vn = 1f))
        val out = p.predict(st(100, n = 0.1f, vn = 2f))
        val a = LatencyPredictor.MAX_ACCEL
        close(out.north, 0.1f + 2f * 0.3f + 0.5f * a * 0.09f)
        close(out.velN, 2f + a * 0.3f)
        // beyond the pure linear term:
        assert(out.north > 0.1f + 2f * 0.3f)
    }

    @Test fun accelClampedPerAxis() {
        val p = LatencyPredictor(0.3f)
        p.predict(st(0, vn = 0f, ve = 0f, vd = 0f))
        val out = p.predict(st(100, vn = 100f, ve = -100f, vd = 100f))
        val a = LatencyPredictor.MAX_ACCEL
        close(out.velN, 100f + a * 0.3f)
        close(out.velE, -100f - a * 0.3f)
        close(out.velD, 100f + a * 0.3f)
    }

    @Test fun staleOrZeroDtSkipsAccelButStillLeadsLinearly() {
        val p = LatencyPredictor(0.3f)
        p.predict(st(0, vn = 1f))
        val stale = p.predict(st(1000, n = 5f, vn = 9f))   // dt = 1000 ms > 500 -> accel skipped
        close(stale.north, 5f + 9f * 0.3f)
        close(stale.velN, 9f)
        val dup = p.predict(st(1000, n = 5f, vn = 9f))     // dt = 0 -> same
        close(dup.north, 5f + 9f * 0.3f)
    }

    @Test fun garbagePassthrough() {
        val p = LatencyPredictor(0.3f)
        val bad = st(0, n = Float.NaN, vn = 1f)
        assertSame(bad, p.predict(bad))
        val e = st(0, n = Float.NEGATIVE_INFINITY)
        assertSame(e, p.predict(e))
        // garbage does not poison the predictor: the next valid pair behaves like a first sample
        val good = st(100, n = 1f, vn = 1f)
        assertSame(good, p.predict(good))
    }

    @Test fun resetWorks() {
        val p = LatencyPredictor(0.3f)
        p.predict(st(0, vn = 1f))
        p.reset()
        val s = st(200, n = 0.2f, vn = 1f)
        assertSame(s, p.predict(s))               // passthrough again = no stale prev
    }

    @Test fun leadZeroIsIdentity() {
        val p = LatencyPredictor(0f)
        p.predict(st(0, n = 1f, vn = 5f))
        val s = st(200, n = 2f, e = 1f, d = -3f, vn = 5f, ve = 2f, vd = -1f)
        val out = p.predict(s)
        assertEquals(s, out)
    }

    @Test fun leadClampedToHalfSecond() {
        val p = LatencyPredictor(10f)             // absurd lead
        p.predict(st(0, vn = 1f))
        val out = p.predict(st(100, n = 0.1f, vn = 1f))
        close(out.north, 0.1f + 1f * 0.5f)        // lead clamped to 0.5 s
        assertNotSame(out, st(100))
    }
}
