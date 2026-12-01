package com.ryan.dronerelay

import com.ryan.dronerelay.SubjectMaskScenes.FX
import com.ryan.dronerelay.SubjectMaskScenes.distToTrack
import com.ryan.dronerelay.SubjectMaskScenes.run
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.roundToInt
import kotlin.math.tan

/**
 * ENV-2-R2 GHOST TRAIL regression: the walked subject's own (drift-pulled) depth returns entering OccMap
 * through the production DepthCloudMath -> OccMap stages form a ghost trail that pins the StopShield's
 * forward ray_clear (~90% shield uptime freeze, ENV-2 sim). Mask OFF must REPRODUCE the pin, mask ON must
 * clear it and leave no point near the person's true world track. Fixture: 448x252 metric grid, flat ground
 * 2.5 m below the (camera-level) drone, a 0.5x1.8 m person walking away from 2.5 m at 0.6 m/s (60 frames
 * at 4 Hz) with fed metric depth = r_true - 1.0 (the drift) and a tracker estimate pulled the same 1.0 m
 * (tss 0.1 s — a fresh estimate of the drifted pixels, exactly the production situation).
 *
 * SCENE-SCALE DEVIATION (deliberate, documented): the card's sketch used r_true starting at 8 m, but the
 * app's frozen FAR_M is 6.0 m — depth beyond 6 m never enters OccMap, so an 8 m subject could not pin
 * ray_clear AT ALL and the bug being reproduced would be vacuous. The fixture keeps the ROOT CAUSE math
 * (1.0 m drift pull, receding subject, fresh drifted estimate, production TTL/confirm) and scales the
 * walk (2.5 -> 8.4 m) so the ghost lands inside the metric band.
 */
class SubjectMaskGhostTrailTest {

    private val nFrames = 60
    private val rStart = 2.5
    private val rStep = 0.1          // 0.6 m/s at 4 Hz
    private val trackLo = rStart
    private val trackHi = rStart + rStep * (nFrames - 1)

    @Test
    fun offGhostTrailPinsForwardRayClear() {
        val r = run(nFrames = nFrames, mask = false, rStart = rStart, rStep = rStep)
        assertTrue("ghost points expected", r.points.isNotEmpty())
        // the bug: forward ray_clear stays pinned at <= 1.6 m the whole run (shield stop_v ~= 0)
        for ((i, rc) in r.rayClearPerFrame.withIndex())
            assertTrue("frame $i rayClear $rc must stay pinned <= 1.6", rc <= 1.6)
        // and confirmed points sit right on the person's true world track (the ghosts)
        val nearest = r.points.minOf { distToTrack(it, trackLo, trackHi) }
        assertTrue("expected ghost point on track, nearest was $nearest", nearest < 1.2)
    }

    @Test
    fun onMaskClearsTheGhostTrail() {
        val r = run(nFrames = nFrames, mask = true, rStart = rStart, rStep = rStep)
        assertTrue("mask must zero pixels every frame", r.maskedPerFrame.all { it > 0 })
        for ((i, rc) in r.rayClearPerFrame.withIndex())
            assertTrue("frame $i rayClear $rc must be clear >= 4.0", rc >= 4.0)
        // nothing left within 1.2 m of the person's true world track (the scene has no other point source,
        // the ground sits past the 6 m far cap — so this asserts the trail is GONE, not merely quiet)
        assertEquals("no points expected at all, ghost trail must be gone", 0, r.points.size)
        assertTrue(r.points.all { distToTrack(it, trackLo, trackHi) > 1.2 })
    }

    @Test
    fun maskGeometryMatchesSpecFormulaAtProbePixels() {
        // Probe pixels computed INDEPENDENTLY from the spec pinhole: the pixel (u,v) whose ray passes the
        // world point (est+DRIFT to the north-east offset..., up) is u = cx + fx*tan(az),
        // v = cy - fx*tan(el - pitchRad) with az = atan2(east, north), el = atan2(up - z_agl, horizontal)
        // — algebraically identical to the spec row formula cy + fx*tan(pitch - atan2(y - z_agl, rw)).
        val rTrue = 4.3; val est = rTrue - SubjectMaskScenes.DRIFT
        val zAgl = SubjectMaskScenes.ALT; val pitchRad = Math.toRadians(SubjectMaskScenes.GIMBAL_DEG)
        val grid = SubjectMaskScenes.depthGrid(rTrue)
        val mask = SubjectEst(0.0, est, 0.0)
        // read BOTH probe pixels BEFORE masking, then apply once, then require both zeroed
        val probes = ArrayList<Pair<Int, Int>>()
        val before = ArrayList<Float>()
        for (up in doubleArrayOf(1.6, 1.0)) {                     // head-ish and torso probe rays of the TRUE person
            val el = atan2(up - zAgl, rTrue)
            val uPx = (SubjectMaskScenes.CX + FX * tan(0.0)).roundToInt()
            val vPx = (SubjectMaskScenes.CY - FX * (tan(el - pitchRad))).roundToInt()
            assertTrue("probe pixel ($uPx,$vPx) inside grid", uPx in 0 until SubjectMaskScenes.W && vPx in 0 until SubjectMaskScenes.H)
            probes += uPx to vPx
            before += grid[vPx * SubjectMaskScenes.W + uPx]
        }
        for ((i, b) in before.withIndex())
            assertTrue("probe ${probes[i]} must see the drifted person depth: $b", abs(b - est) < 0.05)
        val n = SubjectMask.apply(grid, SubjectMaskScenes.W, SubjectMaskScenes.H,
            SubjectMaskScenes.YAW_RAD, SubjectMaskScenes.GIMBAL_DEG, zAgl, mask)
        assertTrue("spec box must zero person pixels", n > 0)
        for ((i, p) in probes.withIndex())
            assertEquals("person pixel $p must be zeroed by the spec box", 0f, grid[p.second * SubjectMaskScenes.W + p.first], 0f)
    }
}
