package com.ryan.dronerelay

import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.core.Geo

import org.junit.Assert.*
import org.junit.Test


class GeoTest {
    @Test fun nedBodyRoundTrip() {
        val (f, r, _) = Geo.nedToBody(1f, 0f, 0f, 90f)          // facing east, moving north -> that is to the LEFT of the aircraft
        assertEquals(0f, f, 1e-4f); assertEquals(-1f, r, 1e-4f)
        val (n, e) = Geo.bodyToNe(f, r, 90f); assertEquals(1f, n, 1e-4f); assertEquals(0f, e, 1e-4f)
    }
}

class TrackerTest {
    private fun d(cx: Float, s: Float = 0.9f, cls: Int = 0) = Det(cls, s, cx - 0.05f, 0.4f, cx + 0.05f, 0.7f)
    @Test fun keepsIdentityWhileMoving() {
        val t = Tracker(); var id = -1
        for (i in 0 until 10) { val r = t.update(listOf(d(0.2f + i * 0.02f)), i * 100L); if (id < 0) id = r[0].id; assertEquals(id, r[0].id) }
    }
    @Test fun lowScoreKeepsTrackAlive() {
        val t = Tracker(); val id = t.update(listOf(d(0.5f)), 0)[0].id
        val r = t.update(listOf(d(0.5f, s = 0.25f)), 100)
        assertEquals(id, r[0].id)
    }
    @Test fun twoObjectsTwoIds() { val r = Tracker().update(listOf(d(0.2f), d(0.8f)), 0); assertEquals(2, r.map { it.id }.toSet().size) }
    @Test fun expiresAfterKeepLost() { val t = Tracker(maxLostMs = 1000, keepLostMs = 1500); t.update(listOf(d(0.5f)), 0); t.update(emptyList(), 1000); assertFalse(t.tracks.isEmpty()); t.update(emptyList(), 2000); assertTrue(t.tracks.isEmpty()) }
    @Test fun lostTrackSurvives20sAndReacquiresSameId() {
        val t = Tracker(maxLostMs = 1000)                          // old semantics would have expired it at 1.5 s
        val id = t.update(listOf(d(0.5f)), 0)[0].id
        for (s in 1..20) { t.update(emptyList(), s * 1000L); assertEquals("alive at ${s}s", 1, t.tracks.size) }
        assertEquals(id, t.update(listOf(d(0.5f)), 20_000L)[0].id)  // back at the predicted spot -> SAME id, not a new track
    }
    @Test fun exitSideSetWhenTrackLosesItsLastMatch() {
        val t = Tracker()
        t.update(listOf(d(0.9f)), 0)                               // leaving on the RIGHT edge
        t.update(emptyList(), 100)
        assertEquals(1f, t.tracks[0].exitSide, 1e-6f)
        assertEquals(100L, t.tracks[0].lostMs)
        val l = Tracker(); l.update(listOf(d(0.1f)), 0); l.update(emptyList(), 100)
        assertEquals(-1f, l.tracks[0].exitSide, 1e-6f)
    }
}

class FollowTest {
    private fun obs(box: Det, range: Float, now: Long = 1000, seen: Long = 1000): Observation {
        val tr = Track(1, box.cls, box, 0, seen); tr.rangeM = range
        return Observation(null, now, tr, null, 0f, 0f, 0f)
    }
    private val mid = Det(0, 1f, 0.45f, 0.3f, 0.55f, 0.7f)
    private fun f(des: Float = 5f) = FollowBehavior({ des })
    @Test fun yawsTowardTargetOnTheRight() { assertTrue(f().step(obs(Det(0, 1f, 0.7f, 0.3f, 0.8f, 0.7f), 5f)).yawRate > 5f) }
    @Test fun movesForwardWhenTooFar() { assertTrue(f(5f).step(obs(mid, 10f)).fwd > 0.5f) }
    @Test fun backsOffWhenTooClose() { assertTrue(f(8f).step(obs(mid, 5f)).fwd <= -0.45f) }
    @Test fun holdsAtTheGoalRange() { assertEquals(0f, f(5f).step(obs(mid, 5.2f)).fwd, 1e-6f) }
    @Test fun noForwardMotionWithoutRange() { assertEquals(0f, f().step(obs(mid, Float.NaN)).fwd, 1e-6f) }
    @Test fun neverAdvancesInsideMinimumRange() { assertTrue(FollowBehavior({ 1f }).step(obs(mid, 1.8f)).fwd <= 0f) }
    @Test fun hoversWhenLostAndGivesUp() {
        val b = FollowBehavior({ 5f }, searchBudgetMs = 3000)      // giveUpMs is superseded by the search budget
        assertEquals(VelCmd.ZERO, b.step(obs(mid, 5f, now = 5000, seen = 1000)))   // HOLD: the person may walk back
        assertFalse(b.finished)
        b.step(obs(mid, 5f, now = 9000, seen = 1000)); assertTrue(b.finished)      // 4 s of searching > 3 s budget
    }
    @Test fun resetIdentityClearsGiveUpAndPhase() {
        val b = FollowBehavior({ 5f }, searchBudgetMs = 3000)
        b.step(obs(mid, 5f, now = 5000, seen = 1000))                               // lost -> HOLD
        b.step(obs(mid, 5f, now = 9000, seen = 1000))                               // budget expired -> DONE
        assertTrue(b.finished); assertEquals(FollowBehavior.Phase.DONE, b.phase)
        b.resetIdentity()                                                           // fresh tap starts clean
        assertFalse(b.finished)
        assertEquals(FollowBehavior.Phase.CHASING, b.phase)
        assertTrue(b.step(obs(mid, 10f, now = 9500, seen = 9500)).fwd > 0.5f)        // chasing again: too far -> forward
    }
}

class RangeTest {
    @Test fun personAtFortyPercentIsAboutFiveMetres() { assertEquals(5.2f, Range.estimate(0, 0.40f), 0.3f) }
    @Test fun calibrationRoundTrips() {
        val old = Range.c
        Range.calibrate(0, 0.30f, 6f); assertEquals(6f, Range.estimate(0, 0.30f), 0.01f)
        Range.c = old
    }
    @Test fun edgeCutBoxIsIgnored() {
        val t = Track(1, 0, Det(0, 1f, 0.4f, 0.0f, 0.6f, 0.5f), 0, 0); t.updateRange(); assertTrue(t.rangeM.isNaN())
    }
}

class YoloxTest {
    @Test fun decodesOneBox() {
        val out = FloatArray(3549 * 85)
        // cell (gx=10, gy=10) at stride 8 -> index 10*52+10; put a 'person' of 80x160 px centred at (88,88)
        val i = (10 * 52 + 10) * 85
        out[i] = 88f / 8 - 10; out[i + 1] = 88f / 8 - 10
        out[i + 2] = Math.log(80.0 / 8).toFloat(); out[i + 3] = Math.log(160.0 / 8).toFloat()
        out[i + 4] = 0.9f; out[i + 5] = 0.95f
        val r = Yolox.decode(out, 80, 0.3f, 0.45f, 1f, 416, 416, setOf(0))
        assertEquals(1, r.size)
        assertEquals(88f / 416, r[0].cx, 1e-3f); assertEquals(160f / 416, r[0].h, 1e-3f)
    }
}
