package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/**
 * Tracker + CamMotion association tests (no frames needed: the Tracker takes CamMotion directly).
 * Scene: a person STATIC IN THE WORLD while the camera pans right => every frame its detection centre shifts left
 * by cam.dx (negative). The per-frame shift is chosen big (0.08 normalised/frame at 33 ms = ~29 deg/s) so that
 * WITHOUT camera compensation the predicted box (velocity starts at 0) misses the det at IoU < 0.3 and the id
 * fragments; WITH compensation the same id must survive the whole pan.
 */
class TrackerCamCompTest {
    private val step = 0.08

    private fun camDx(i: Int): CamMotion =
        if (i == 0) CamMotion.NONE else CamMotion(-step, 0.0, 0.0, 1.0, 1.0, 30, CamMotion.Source.Flow)

    private fun personAt(cx: Double) = Det(0, 0.9f, (cx - 0.06).toFloat(), 0.40f, (cx + 0.06).toFloat(), 0.68f)

    /** Feeds 30 frames of a world-static person under a constant right-pan. Returns the ids seen at the person's detections. */
    private fun run(compensate: Boolean): Pair<Tracker, List<Int>> {
        val t = Tracker()
        var cx = 0.50
        val ids = ArrayList<Int>()
        for (i in 0 until 30) {
            val now = i * 33L
            val dets = listOf(personAt(cx))
            val r = t.update(dets, now, if (compensate) camDx(i) else CamMotion.NONE)
            if (r.isNotEmpty()) { ids += r[0].id; cx += -step }
        }
        return Pair(t, ids)
    }

    @Test fun withCamCompensationOneIdSurvivesPan() {
        val (t, ids) = run(compensate = true)
        assertEquals("all 30 frames matched", 30, ids.size)
        assertEquals("exactly one id across the pan", 1, ids.toSet().size)
        val tr = t.byId(ids[0])!!
        // velocity is background-relative: a world-static person keeps ~0 velocity even under a hard pan
        assertTrue("vx should stay near 0 (background-relative), got ${tr.vx}", abs(tr.vx) < 0.25f)
    }

    @Test fun withoutCamCompensationIdFragments() {
        val (_, ids) = run(compensate = false)
        assertTrue("expected fragmentation without cam compensation, ids seen: ${ids.toSet()}", ids.toSet().size > 1)
    }

    @Test fun velocityStaysBackgroundRelativeUnderPan() {
        val t = Tracker()
        var cx = 0.50
        for (i in 0 until 20) {
            val r = t.update(listOf(personAt(cx)), i * 33L, camDx(i))
            if (r.isNotEmpty()) cx -= step
        }
        val tr = t.tracks.first()
        assertTrue("learned vx ${tr.vx} must not contain the ~2.4/s pan", abs(tr.vx) < 0.25f)
    }
}
