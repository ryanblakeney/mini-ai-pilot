package com.ryan.dronerelay.live

import org.json.JSONObject
import org.junit.Assert.*
import org.junit.Test

/** MS-7 shadow fuse: per-source scale scalars at dRef, median + inclusive 15 % agreement gate, pooled refit owned by the caller. */
class ScaleFuseTest {
    private val dRef = 1.0f

    /** Affine fit whose claim at dRef is exactly [sMetres]: 1/z = a*disp + (1/s - a*dRef). */
    private fun claiming(sMetres: Float, a: Float = 0.5f): AffineFit = AffineFit(a, 1f / sMetres - a * dRef, 60, 0.05f, 0L)
    private fun src(source: String, s: Float?): SourceFit = SourceFit(source, if (s == null) null else claiming(s), 50)
    /** Pooled refit stand-in: a fit claiming [s] metres at dRef (LiveMapper does the real pooled AffineDepth.fit the same way). */
    private fun pooledClaiming(s: Float): (List<String>) -> AffineFit = { claiming(s) }

    @Test fun singleSourceIsUsedAsIs() {
        val d = ScaleFuse.fuse(listOf(src(ScaleFuse.GROUND, 10f)), dRef, 1000L, pooledFit = pooledClaiming(10f))
        assertFalse(d.unscaled); assertEquals("ground", d.chosen); assertEquals(listOf("ground"), d.agreed)
        assertEquals(10f, d.sGround!!, 1e-4f); assertEquals(10f, d.sFused!!, 1e-4f)
        assertNull(d.sParallax); assertNull(d.sModel)
    }

    @Test fun majorityOfThreeRejectsTheModelOutlier() {
        // ground and parallax within 5 %, model +52 % (MS-0-style garbage claim): the two honest sources agree, model is rejected but logged
        val d = ScaleFuse.fuse(listOf(src(ScaleFuse.GROUND, 10f), src(ScaleFuse.PARALLAX, 10.5f), src(ScaleFuse.MODEL, 16f)),
            dRef, 2000L) { agreed -> claiming(if (agreed.contains(ScaleFuse.MODEL)) 12f else 10.25f) }
        assertFalse(d.unscaled)
        assertEquals(listOf("ground", "parallax"), d.agreed); assertEquals("ground+parallax", d.chosen)
        assertEquals(10.25f, d.sFused!!, 1e-4f)
        assertEquals(16f, d.sModel!!, 1e-3f)                     // the rejected claim is still logged every frame (rate honesty)
        val j = JSONObject(d.json())
        assertEquals("sf", j.getString("k")); assertEquals(2000L, j.getLong("t"))
        assertEquals("ground+parallax", j.getString("agree"))
        assertEquals(16.0, j.getDouble("sm"), 1e-2)
    }

    @Test fun twoDisagreeingSourcesAreUnscaled() {
        // ground claims 10 m, model claims 20 m: median 15, gate +-2.25 -> nobody agrees -> no scale this frame (the two-point gate needs > 35.3 % apart to split)
        val d = ScaleFuse.fuse(listOf(src(ScaleFuse.GROUND, 10f), src(ScaleFuse.MODEL, 20f)), dRef, 3000L) { claiming(15f) }
        assertTrue(d.unscaled); assertEquals("none", d.chosen); assertNull(d.sFused); assertTrue(d.agreed.isEmpty())
        assertEquals(10f, d.sGround!!, 1e-4f); assertEquals(20f, d.sModel!!, 1e-4f)   // both claims still logged
        val j = JSONObject(d.json())
        assertEquals("none", j.getString("chosen")); assertEquals("", j.getString("agree")); assertTrue(j.getBoolean("unscaled"))
    }

    @Test fun agreementBoundaryIsInclusiveAndBeyondItFails() {
        // ground claims 6.8 m vs 8 m from the other two: deviation 1.2 = exactly 15 % of the median 8 -> agrees (inclusive boundary)
        val ok = ScaleFuse.fuse(listOf(src(ScaleFuse.GROUND, 6.8f), src(ScaleFuse.PARALLAX, 8f), src(ScaleFuse.MODEL, 8f)), dRef, 4000L, pooledFit = pooledClaiming(8f))
        assertTrue("exactly-15% source must be kept: $ok", ok.agreed.contains(ScaleFuse.GROUND))
        assertFalse(ok.unscaled); assertEquals("ground+model+parallax", ok.chosen)
        // 6.7 m: deviation 1.3 > 1.2 -> rejected (the other two still agree with each other)
        val no = ScaleFuse.fuse(listOf(src(ScaleFuse.GROUND, 6.7f), src(ScaleFuse.PARALLAX, 8f), src(ScaleFuse.MODEL, 8f)), dRef, 4500L, pooledFit = pooledClaiming(8f))
        assertFalse(no.agreed.contains(ScaleFuse.GROUND)); assertEquals("model+parallax", no.chosen)
    }

    @Test fun invalidFitIsInactive() {
        // model has pairs but no valid fit: excluded from the vote, no sm in the log; the single ground source is used as-is
        val d = ScaleFuse.fuse(listOf(src(ScaleFuse.GROUND, 10f), SourceFit(ScaleFuse.MODEL, null, 90)), dRef, 5000L, pooledFit = pooledClaiming(10f))
        assertFalse(d.unscaled); assertEquals("ground", d.chosen); assertNull(d.sModel)
        assertTrue(JSONObject(d.json()).isNull("sm"))
    }

    @Test fun noActiveSourceIsUnscaledWithNullClaims() {
        val d = ScaleFuse.fuse(listOf(SourceFit(ScaleFuse.GROUND, null, 4), SourceFit(ScaleFuse.MODEL, null, 0)), dRef, 6000L) { claiming(5f) }
        assertTrue(d.unscaled); assertEquals("none", d.chosen); assertNull(d.sFused)
        val j = JSONObject(d.json())
        assertTrue(j.isNull("sg")); assertTrue(j.isNull("sp")); assertTrue(j.isNull("sm")); assertTrue(j.isNull("s"))
        assertTrue(j.getBoolean("unscaled"))
    }

    @Test fun nonFiniteClaimAtRefIsInactive() {
        // fit whose zOf(dRef) is +Inf (inverse depth at/below the MAX_Z floor): the source cannot state a scale -> inactive
        val infFit = AffineFit(1f, 0f, 50, 0.05f, 0L)                                       // 1/z = disp -> at dRef = 0 the claim is +Inf
        val d = ScaleFuse.fuse(listOf(SourceFit(ScaleFuse.MODEL, infFit, 50)), 0f, 7000L) { claiming(50f) }
        assertTrue("non-finite claim must not scale: $d", d.unscaled)
        assertNull(d.sModel)
    }

    @Test fun failedPooledRefitIsUnscaledButAgreementIsLogged() {
        val d = ScaleFuse.fuse(listOf(src(ScaleFuse.GROUND, 10f), src(ScaleFuse.PARALLAX, 10f)), dRef, 8000L) { null }
        assertTrue(d.unscaled); assertEquals("none", d.chosen); assertNull(d.sFused)
        assertEquals(listOf(ScaleFuse.GROUND, ScaleFuse.PARALLAX), d.agreed)                // they agreed; the refit failing is the honest reason
    }

    @Test fun dRefIsTheMedianOfEverySixteenthPixel() {
        val disp = FloatArray(ScaleFuse.DREF_STRIDE * 4) { it.toFloat() }     // sampled values 0,16,32,48 -> median 24
        assertEquals(24f, ScaleFuse.dRef(disp), 1e-6f)
        assertTrue(ScaleFuse.dRef(FloatArray(64) { Float.NaN }).isNaN())
    }

    // ---- MS-7b: a model-only scale claim requires corroboration
    @Test fun modelAloneIsUncorroboratedByDefault() {
        // the MS-0 verdict as a rule: the model's OWN metric claim, with nothing independent to check it against, never sets scale
        val d = ScaleFuse.fuse(listOf(src(ScaleFuse.MODEL, 9f)), dRef, 9000L, pooledFit = pooledClaiming(9f))
        assertTrue(d.uncorroborated); assertTrue(d.unscaled); assertEquals("none", d.chosen); assertTrue(d.agreed.isEmpty())
        assertNull(d.sFused); assertEquals(9f, d.sModel!!, 1e-4f)              // the unadopted claim is still logged (rate honesty)
        val j = JSONObject(d.json())
        assertTrue(j.getBoolean("uncorroborated")); assertTrue(j.getBoolean("unscaled"))
        assertEquals("none", j.getString("chosen")); assertEquals("", j.getString("agree"))
        assertEquals(9.0, j.getDouble("sm"), 1e-2)
    }

    @Test fun modelAloneAdoptedWhenCorroborationFlagIsFalse() {
        // the documented escape hatch: flag=false restores the legacy "single active source adopted as-is" rule (future D2 metric model opts in)
        val d = ScaleFuse.fuse(listOf(src(ScaleFuse.MODEL, 9f)), dRef, 9100L, modelNeedsCorroboration = false, pooledFit = pooledClaiming(9f))
        assertFalse(d.uncorroborated); assertFalse(d.unscaled); assertEquals("model", d.chosen); assertEquals(9f, d.sFused!!, 1e-4f)
        assertFalse(JSONObject(d.json()).getBoolean("uncorroborated"))
    }

    @Test fun modelCorroboratedByParallaxIsAdopted() {
        // the model claiming WITH an independent metric source inside the 15 % gate is adopted as usual — the rule is about being ALONE, not about the model
        val d = ScaleFuse.fuse(listOf(src(ScaleFuse.PARALLAX, 10f), src(ScaleFuse.MODEL, 10.5f)), dRef, 9200L, pooledFit = pooledClaiming(10.25f))
        assertFalse(d.uncorroborated); assertFalse(d.unscaled)
        assertEquals("model+parallax", d.chosen); assertTrue(d.agreed.contains(ScaleFuse.MODEL)); assertEquals(10.25f, d.sFused!!, 1e-4f)
    }

    @Test fun modelAsSoleAgreeingSourceAmongSeveralIsUncorroborated() {
        // ground 10 vs parallax 18 vs model 12: median 12, gate +-1.8 -> ONLY the model agrees with the median. Still a self-report: uncorroborated.
        val d = ScaleFuse.fuse(listOf(src(ScaleFuse.GROUND, 10f), src(ScaleFuse.MODEL, 12f), src(ScaleFuse.PARALLAX, 18f)), dRef, 9300L) { claiming(12f) }
        assertTrue(d.uncorroborated); assertTrue(d.unscaled); assertEquals("none", d.chosen); assertTrue(d.agreed.isEmpty())
        assertNotNull(d.sGround); assertNotNull(d.sModel); assertNotNull(d.sParallax)   // every claim still logged
    }
}
