package com.ryan.dronerelay.world

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

private fun snap(seq: Int, tMs: Long): WorldSnapshot = WorldSnapshot(
    seq = seq, tMs = tMs,
    pose = Pose(doubleArrayOf(seq.toDouble(), 0.0, 0.0), doubleArrayOf(1.0, 0.0, 0.0, 0.0)),
    voxels = Voxels(IntArray(0), IntArray(0), IntArray(0), doubleArrayOf(0.0, 0.0, 0.0), 0.2),
    paths = null, tgt = null, tag = null
)

class WorldFeedTest {

    @Test fun publishLatestRoundTrip() {
        val f = WorldFeed()
        assertNull(f.latest())
        val s1 = snap(1, 0L); val s2 = snap(2, 100L)
        f.publish(s1); assertSame(s1, f.latest())
        f.publish(s2); assertSame(s2, f.latest())
        f.publish(null); assertNull("publish(null) clears the slot", f.latest())
    }

    @Test fun pauseGateHoldsLastFrame() {
        val f = WorldFeed()
        val a = snap(1, 0L)
        f.publish(a)
        f.pause()
        assertSame("paused feed still shows the frame visible at pause time", a, f.latest())
        val b = snap(2, 100L)
        f.publish(b)
        assertSame("publishes while paused must not reach the display", a, f.latest())
        f.resume()
        assertSame("resume reveals the newest slot value", b, f.latest())
    }

    @Test fun pauseBeforeAnyFrame() {
        val f = WorldFeed()
        f.pause()
        assertNull(f.latest())
        f.publish(snap(9, 0L))
        assertNull("paused with nothing shown yet stays empty, does not blank later frames in", f.latest())
        f.resume()
        assertEquals(9, f.latest()!!.seq)
    }

    @Test fun publishNeverThrowsOnNullAndOverwriteStorm() {
        val f = WorldFeed()
        for (i in 0 until 10_000) f.publish(if (i % 7 == 0) null else snap(i, i.toLong()))
        // no exception is the assertion; a final clear lands and the slot round-trips
        f.publish(null)
        assertNull(f.latest())
    }
}

class WorldReplayDriverTest {

    private val fixture: List<WorldSnapshot> by lazy { readAllFrames() }

    @Test fun fakeClockStepsLogSpacingAndLoops() {
        val frames = (0 until 5).map { snap(it, it * 500L) }   // 5 frames, 500 ms apart
        val feed = WorldFeed()
        var fakeNs = 1_000_000L
        val d = WorldReplayDriver(frames, feed, { fakeNs })
        d.step()
        assertEquals("frame 0 is due at t=0 immediately", 0, feed.latest()!!.seq)
        fakeNs += 400_000_000L; d.step()
        assertEquals("400 ms: still frame 0", 0, feed.latest()!!.seq)
        fakeNs += 100_000_000L; d.step()
        assertEquals("500 ms: frame 1", 1, feed.latest()!!.seq)
        fakeNs += 1_400_000_000L; d.step()   // jump lands mid-gap: catches up through frame 3
        assertEquals("jump lands on the last due frame", 3, feed.latest()!!.seq)
        fakeNs += 100_000_000L; d.step()   // frame 4 due at 2000 ms
        assertEquals(4, feed.latest()!!.seq)
        // the loop seam carries LOOP_GAP_MS of extra spacing before frame 0 returns
        fakeNs += 200_000_000L; d.step()   // 2200 ms: inside the seam gap
        assertEquals(4, feed.latest()!!.seq)
        fakeNs += 50_000_000L; d.step()    // 2250 ms = 2000 + 250 gap -> lap 1 frame 0
        assertEquals("loop restarts at frame 0 after the seam gap", 0, feed.latest()!!.seq)
        fakeNs += 500_000_000L; d.step()
        assertEquals(1, feed.latest()!!.seq)
    }

    @Test fun rateMultiplierSpeedsUpSpacing() {
        val frames = (0 until 4).map { snap(it, it * 1000L) }   // 1 s apart at 1x
        val feed = WorldFeed()
        var fakeNs = 0L
        val d = WorldReplayDriver(frames, feed, { fakeNs }, rate = 2.0)
        d.step()
        assertEquals(0, feed.latest()!!.seq)
        fakeNs = 499_000_000L; d.step()   // 499 ms real = 998 log-ms at 2x
        assertEquals(0, feed.latest()!!.seq)
        fakeNs = 501_000_000L; d.step()   // 501 ms real = 1002 log-ms -> frame 1
        assertEquals(1, feed.latest()!!.seq)
    }

    @Test fun fixtureReplaysAllFramesInOrderThenLoops() {
        val frames = fixture
        val feed = WorldFeed()
        var fakeNs = 0L
        val d = WorldReplayDriver(frames, feed, { fakeNs })
        val seen = mutableListOf<Int>()
        val totalMs = frames.last().tMs + WorldReplayDriver.LOOP_GAP_MS.toLong()
        var ms = 0L
        while (ms < totalMs) {
            fakeNs = ms * 1_000_000L
            d.step()
            feed.latest()?.let { if (seen.isEmpty() || seen.last() != it.seq) seen.add(it.seq) }
            ms += 10L
        }
        assertEquals("every fixture frame played once in log order", frames.map { it.seq }, seen)
        assertEquals("full log consumed", frames.size.toLong(), d.published.toLong())
        fakeNs = (totalMs + 1) * 1_000_000L
        d.step()
        assertEquals("loops back to first frame", frames.first().seq, feed.latest()!!.seq)
    }

    @Test fun pausedFeedHoldsLastDuringReplay() {
        val feed = WorldFeed()
        var fakeNs = 0L
        val frames = (0 until 5).map { snap(it, it * 500L) }
        val d = WorldReplayDriver(frames, feed, { fakeNs })
        d.step()
        feed.pause()
        fakeNs = 2_000_000_000L; d.step()
        assertEquals("feed holds last visible frame while paused", 0, feed.latest()!!.seq)
        assertTrue("driver still advances the log behind the gate", d.published >= 4)
    }

    @Test fun emptyFrameListIsInert() {
        val feed = WorldFeed()
        val d = WorldReplayDriver(emptyList(), feed, { 0L })
        d.step(); d.step()
        assertNull(feed.latest())
        assertFalse(feed.isPaused())
    }
}
