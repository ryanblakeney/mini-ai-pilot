package com.ryan.dronerelay.live

import com.ryan.dronerelay.parallax.DistanceBand
import com.ryan.dronerelay.parallax.ParallaxPoint
import org.json.JSONObject
import org.junit.Assert.*
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin

/**
 * MS-7 shadow fuse through the whole LiveMapper: gimbal gate on ground->scale feeding, the ModelAnchor seam (a fake metric claim),
 * the 15 % outlier rejection and the "sf" REC-1 line. Reuses LiveTestScene's synthetic flat-ground + wall world (truth 1/z = A*disp + B).
 */
class LiveMapperScaleFuseTest {
    private val none = ParallaxProvider { _, _, _ -> emptyList() }

    private fun run(n: Int, gimbal: Double, alt: Double = 3.0, wall: Float = 30f, usUsed: Boolean = true,
                    provider: ParallaxProvider = none, anchor: ModelAnchor? = null, parallaxRun: Boolean = false,
                    corroboration: Boolean = true)
            : Pair<LiveMapper, List<Pair<LiveUpdate, List<String>>>> {
        val m = LiveMapper(LiveConfig(modelNeedsCorroboration = corroboration), parallax = provider, modelAnchor = anchor)
        val ups = ArrayList<Pair<LiveUpdate, List<String>>>()
        var t = 0L
        for (i in 0 until n) {
            repeat(5) { k -> m.onTelemetry(LiveTestScene.tele(t + k * 50L, alt = alt, gimbal = gimbal, us = alt, usUsed = usUsed)) }
            t += 250L
            m.onDisparity(LiveTestScene.disparity(0f, alt.toFloat(), 0f, gimbal.toFloat(), wall), t)?.let { ups += it }
            repeat(8) { j -> m.onGray(t + j * 100L - 200L, ByteArray(320 * 180) { (it % 251).toByte() }) }
            if (parallaxRun) m.parallaxStep(t + 600L)      // processes the PREVIOUS frame's snapshot (window t-250..t+450 fully covered)
        }
        return m to ups
    }

    /** Fake PARALLAX-2: metric wall points matching the scene (yaw 0, aircraft [altM] m up, wall [wallM] m north):
     *  dist along the ray = wallM / forward-cosine, and only where the wall is actually what the camera sees (the ground is nearer when dd/dn > alt/wall). */
    private fun wallProvider(wallM: Double, altM: Double = 3.0) = ParallaxProvider { _, _, intr ->
        val bt = Math.toRadians(intr.pitchDeg)
        val out = ArrayList<ParallaxPoint>()
        for (r in 0 until 8) for (c in 0 until 10) {
            val u = 30.0 + c * 30; val v = 20.0 + r * 20
            val uu = (u - intr.cx) / intr.fx; val vv = (v - intr.cy) / intr.fy
            val slantF = kotlin.math.sqrt(1.0 + uu * uu + vv * vv)
            val dn = (cos(bt) + vv * sin(bt)) / slantF      // forward component of the (u,v,1) ray at yaw 0 (matches LiveTestScene)
            val dd = (vv * cos(bt) - sin(bt)) / slantF      // down component
            if (dn <= 0.02 || dd > (altM / wallM) * dn) continue   // ray misses the wall, or the ground is nearer than the wall
            out += ParallaxPoint(u, v, wallM / dn, 1.0, DistanceBand.OTHER)
        }
        out
    }

    /** Fake metric model claim: every ~1000th pixel the model "claims" z metres as (disp, 1/claim); [factor] = 1.0 is honest, 3.0 is garbage. */
    private fun anchorClaiming(factor: Double) = ModelAnchor { disp, _ ->
        val out = ArrayList<DispPair>()
        var i = 100
        while (i < disp.size && out.size < 120) { val d = disp[i]; val inv = LiveTestScene.A * d + LiveTestScene.B; if (inv > 0.001f) out += DispPair(d, inv / factor.toFloat()); i += 1000 }
        out
    }

    @Test fun gimbalShallowFeedsNoGroundScale_butPairsStillCount() {
        val (m, ups) = run(8, gimbal = 0.0)
        val (u, lines) = ups.last()
        assertTrue("gimbal 0 must not scale from the ground", u.unscaled)
        assertTrue("ground pairs are still generated for the grid filter", u.groundPairs > 0)
        val d = u.scaleDecision!!
        assertTrue(d.unscaled); assertNull(d.sGround); assertEquals("none", d.chosen)
        assertTrue("every processed frame emits an sf line", ups.all { (_, l) -> l.count { it.contains("\"k\":\"sf\"") } == 1 })
        assertEquals(0, m.framesMapped)
    }

    @Test fun gimbalSteepFeedsGroundScale_chosenIsGround() {
        val (m, ups) = run(8, gimbal = -20.0)
        val (u, _) = ups.last()
        assertFalse(u.unscaled)
        val d = u.scaleDecision!!
        assertFalse(d.unscaled); assertEquals("ground", d.chosen); assertEquals(listOf("ground"), d.agreed)
        assertNotNull(d.sGround); assertNull(d.sParallax); assertNull(d.sModel)
        assertEquals(d.sGround!!, d.sFused!!, 1e-3f)                       // single source: pooled refit = the source claim
        // the scene truth at the frame's median disparity: s must sit on the real geometry (hover 3 m, wall 30 m north)
        assertTrue("sGround=${d.sGround}", d.sGround!! in 2f..40f)
        assertEquals("ground", u.scaleDecision!!.chosen)
        assertTrue(m.framesMapped > 4)
    }

    @Test fun modelAnchorTruthClaimAloneIsUncorroborated() {
        // MS-7b through the whole mapper: gimbal -10 gates ground OUT of scale, so the injected claim — even one that IS the scene
        // truth — is a model-only self-report with nothing independent to check it: UNSCALED, claim logged, nothing mapped.
        val (m, ups) = run(8, gimbal = -10.0, anchor = anchorClaiming(1.0))
        val (u, lines) = ups.last()
        assertTrue("a model-only claim must not set scale alone", u.unscaled)
        assertEquals(0, m.framesMapped)
        val d = u.scaleDecision!!
        assertTrue(d.uncorroborated); assertEquals("none", d.chosen); assertNull(d.sGround); assertNotNull(d.sModel)
        assertTrue(d.sModel!! > 0f)
        val sf = JSONObject(lines.first { it.contains("\"k\":\"sf\"") })
        assertEquals("none", sf.getString("chosen")); assertTrue(sf.getBoolean("uncorroborated")); assertTrue(sf.getBoolean("unscaled"))
        assertTrue(sf.getDouble("sm") > 0)                                          // sModel logged even when uncorroborated
    }

    @Test fun modelAnchorTruthClaimBecomesTheChosenSourceWhenCorroborated() {
        // honest fix of the child-1 test: under MS-7b a truth claim is adopted only when an INDEPENDENT source agrees — here parallax
        // triangulates the same wall the anchor claims, model + parallax agree within the gate -> "model" is chosen (corroborated).
        val (_, ups) = run(8, gimbal = -10.0, wall = 8f, provider = wallProvider(8.0), anchor = anchorClaiming(1.0), parallaxRun = true)
        val (u, _) = ups.last()
        assertFalse(u.unscaled)
        val d = u.scaleDecision!!
        assertFalse(d.uncorroborated); assertEquals("model+parallax", d.chosen)
        assertNull(d.sGround); assertNotNull(d.sModel); assertNotNull(d.sParallax)
        assertTrue(d.sModel!! > 0f)
        assertTrue(kotlin.math.abs(d.sModel!! / d.sParallax!! - 1f) <= 0.15f)         // the corroboration that earned adoption
    }

    @Test fun modelAnchorAloneAdoptedWhenCorroborationFlagFalse() {
        // the flag=false legacy path (future D2 metric model opt-in): the model-only truth claim is adopted as-is again
        val (m, ups) = run(8, gimbal = -10.0, anchor = anchorClaiming(1.0), corroboration = false)
        val (u, lines) = ups.last()
        assertFalse(u.unscaled)
        val d = u.scaleDecision!!
        assertEquals("model", d.chosen); assertFalse(d.uncorroborated); assertNotNull(d.sModel)
        assertFalse(JSONObject(lines.first { it.contains("\"k\":\"sf\"") }).getBoolean("uncorroborated"))
        assertTrue(m.framesMapped > 4)
    }

    @Test fun threeXWrongModelClaimIsRejectedByTheMajority() {
        // the MS-7 validation target in miniature: ground + parallax agree with the scene, the injected 3x-wrong model claim is the rejected outlier
        val (m, ups) = run(8, gimbal = -20.0, wall = 8f, provider = wallProvider(8.0), anchor = anchorClaiming(3.0), parallaxRun = true)
        assertTrue("the fake parallax run must have produced pairs", (m.lastParallax?.pairs ?: 0) >= 20)
        val (u, lines) = ups.last()
        assertFalse(u.unscaled)
        val d = u.scaleDecision!!
        assertEquals("ground+parallax", d.chosen); assertEquals(listOf("ground", "parallax"), d.agreed)
        assertNotNull(d.sGround); assertNotNull(d.sParallax); assertNotNull(d.sModel)
        assertEquals(3.0, d.sModel!!.toDouble() / d.sFused!!.toDouble(), 0.15)   // the garbage claim is logged at ~3x and excluded
        // the sf line on the wire carries every claim honestly
        val sf = JSONObject(lines.first { it.contains("\"k\":\"sf\"") })
        assertEquals("sf", sf.getString("k")); assertEquals(u.tMs, sf.getLong("t"))
        assertEquals("ground+parallax", sf.getString("chosen")); assertEquals("ground+parallax", sf.getString("agree"))
        assertFalse(sf.getBoolean("unscaled"))
        assertTrue(sf.getDouble("sg") > 0); assertTrue(sf.getDouble("sp") > 0); assertTrue(sf.getDouble("sm") > 3 * sf.getDouble("s") * 0.8)
    }

    @Test fun sfLineJsonShapeOnTheGroundCase() {
        val (_, ups) = run(6, gimbal = -20.0)
        val (u, lines) = ups.last()
        val sf = JSONObject(lines.first { it.contains("\"k\":\"sf\"") })
        assertEquals("sf", sf.getString("k")); assertEquals(u.tMs, sf.getLong("t"))
        assertEquals("ground", sf.getString("chosen")); assertEquals("ground", sf.getString("agree"))
        assertTrue(sf.getDouble("sg") > 0); assertTrue(sf.getDouble("s") > 0)
        assertTrue(sf.isNull("sp")); assertTrue(sf.isNull("sm"))
        assertFalse(sf.getBoolean("unscaled"))
        // the fused metres must match the decision object the UI reads
        assertEquals(u.scaleDecision!!.sFused!!, sf.getDouble("s").toFloat(), 1e-3f)
    }
}
