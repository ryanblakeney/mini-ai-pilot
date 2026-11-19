package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.sqrt

/**
 * p3dc (t_c7b5891c): RANGE-DEPENDENT thin-blob smear margin ramp (PlanConfig.smearRamp,
 * ThinBlobClearance.smearMarginM, default-OFF flag, eval opt-in at plan3dPlanConfig).
 *
 * EVIDENCE (PLAN-3Db finding 3 + FOL-1 attribution 2-3, evidence/plan3db_20261118/
 * PLAN3DB_FINAL.md, evidence/fol1_20261119/VERDICT.md): the flat 1.10 m smear requirement applied
 * per near/fine cell CLOGS corridors — step2b/2c stuck epidemics (fine-as-thin stuck 9->20) and the
 * retained 2d base at 11/32 arrive / 18 stuck, where every stuck candidate died on the flat
 * envelope against mapped thin OCC at 1.13-3.66 m with TRUE clearance >= 1.1 m (legally crossable).
 * The measured 0.34-0.70 m smear is a FAR-field coarse-grid class; near-field displacement is
 * dominated by the 0.10 m fine grid's quantization — so the budget ramps with distance:
 * SmearRamp(nearD=1.5, fullD=5.0, nearM=0.15, fullM=0.45) at eval (required 0.80 -> 1.10).
 *
 * THE PREDICATE IS A FIXED POINT, NOT INTUITION: a point is dirty iff d <= requiredM(d) on the
 * MINIMUM distance d to thin space. Exactness follows from slope < 1 => g(d) = d - smear(d)
 * strictly increasing => the violation set is an initial interval. The crash-class guard below is
 * therefore built from the predicate definition (e.g. a point 1.05 m from a thin blob is CLEAR
 * under the ramp: required(1.05) = 0.65 + 0.15 = 0.80 < 1.05, and DIRTY under the flat rule) —
 * verified against a brute-force per-cell scan, not against gut feel.
 */
class Plan3dSmearRampTest {

    private companion object {
        const val CONTACT_M = 0.65f
        /** The exact eval ramp (Plan3dSanity.plan3dPlanConfig constants). */
        val EVAL_RAMP = SmearRamp(nearD = 1.5f, fullD = 5.0f, nearM = 0.15f, fullM = 0.45f)
        const val EPS = 1e-5f   // the rule's inclusive-boundary convention (ThinBlobClearance)

        /** Flat-rule required clearance (frozen): 0.65 + 0.45 = 1.10. */
        fun flatReq(): Float = ThinBlobClearance.requiredM(CONTACT_M)

        /** Brute-force dirty predicates, mirroring the implementation conventions exactly:
         *  flat: minSq <= flatReq^2 + EPS (frozen inclusive-boundary-dirty);
         *  ramp: minSq <= requiredM(sqrt(minSq))^2 - EPS (fixed point, move-favorable EPS,
         *  see ThinBlobClearance.pointClear KDoc). */
        fun flatDirty(minSq: Float): Boolean = minSq <= flatReq() * flatReq() + EPS
        fun rampDirty(minSq: Float, ramp: SmearRamp): Boolean {
            if (minSq == Float.MAX_VALUE) return false
            val req = ThinBlobClearance.requiredM(CONTACT_M, sqrt(minSq), ramp)
            return minSq <= req * req - EPS
        }

        /** Squared point -> cell-VOLUME distance (same gap yardstick as CrashEnvelope/ThinBlobClearance). */
        fun volDistSq(n: Float, e: Float, d: Float, cn: Float, ce: Float, cd: Float, half: Float): Float {
            val gn = maxOf(maxOf(cn - half - n, n - (cn + half)), 0f)
            val ge = maxOf(maxOf(ce - half - e, e - (ce + half)), 0f)
            val gd = maxOf(maxOf(cd - half - d, d - (cd + half)), 0f)
            return gn * gn + ge * ge + gd * gd
        }
    }

    private val envCfg = PlanConfig(crashContactM = CONTACT_M)

    // ==================== 1) pure-function battery ====================

    @Test fun rampClampsBelowNearDAndAboveFullD() {
        assertEquals(0.15f, ThinBlobClearance.smearMarginM(-5f, EVAL_RAMP), 1e-6f)
        assertEquals(0.15f, ThinBlobClearance.smearMarginM(1.0f, EVAL_RAMP), 1e-6f)
        assertEquals(0.15f, ThinBlobClearance.smearMarginM(1.5f, EVAL_RAMP), 1e-6f)   // breakpoint
        assertEquals(0.45f, ThinBlobClearance.smearMarginM(5.0f, EVAL_RAMP), 1e-6f)   // breakpoint
        assertEquals(0.45f, ThinBlobClearance.smearMarginM(99f, EVAL_RAMP), 1e-6f)
        // midpoint of the ramp: 0.15 + 0.30 * (3.25-1.5)/3.5 = 0.30
        assertEquals(0.30f, ThinBlobClearance.smearMarginM(3.25f, EVAL_RAMP), 1e-6f)
        // the far end keeps the FULL flat SMEAR budget byte-identically:
        assertEquals(ThinBlobClearance.SMEAR_MARGIN_M, ThinBlobClearance.smearMarginM(5.0f, EVAL_RAMP), 0f)
        assertEquals(0.085714f, EVAL_RAMP.slope, 1e-5f)   // 0.30/3.50 << 1 (predicate exactness)
    }

    @Test fun rampIsMonotoneAndSlopeKeepsGStrictlyIncreasing() {
        var d = -5f
        var prevD = d - 0.01f
        var prevM = ThinBlobClearance.smearMarginM(prevD, EVAL_RAMP)
        var prevG = prevD - prevM
        var prevViolates = prevD <= ThinBlobClearance.requiredM(CONTACT_M, prevD, EVAL_RAMP)   // true: d <= 0
        while (d <= 8.0001f) {
            val m = ThinBlobClearance.smearMarginM(d, EVAL_RAMP)
            assertTrue("smear margin must be non-decreasing at d=$d", m >= prevM - 1e-6f)
            val g = d - m
            assertTrue("g(d) = d - smear(d) must be STRICTLY increasing (d=$d)", g > prevG)
            // monotone-predicate identity: the violation set V(d) := d <= requiredM(d) is an
            // INITIAL INTERVAL (g increasing), so once clean it can never become dirty again:
            val v = d <= ThinBlobClearance.requiredM(CONTACT_M, d, EVAL_RAMP)
            assertTrue("V(d) must be an initial interval (dirty again at d=$d after clean)", prevViolates || !v)
            prevViolates = v
            prevM = m; prevG = g
            d += 0.01f
        }
        // the eval fixed points: V = [0, 0.80] (mathematically). In FLOAT, required at the near
        // floor is 0.65f + 0.15f = 0.79999995, so the literal 0.80 sits 5e-8 BELOW the boundary —
        // the rule's EPS band (inclusive-dirty) covers exactly this: verdict at 0.80 is dirty within
        // EPS; 0.79 dirty outright; 0.81 clean outright.
        assertTrue(0.79f <= ThinBlobClearance.requiredM(CONTACT_M, 0.79f, EVAL_RAMP))
        assertTrue(0.80f <= ThinBlobClearance.requiredM(CONTACT_M, 0.80f, EVAL_RAMP) + EPS)
        assertFalse(0.81f <= ThinBlobClearance.requiredM(CONTACT_M, 0.81f, EVAL_RAMP))
    }

    @Test fun requiredMContinuousAtBreakpoints() {
        for (bp in floatArrayOf(EVAL_RAMP.nearD, EVAL_RAMP.fullD)) {
            val lo = ThinBlobClearance.requiredM(CONTACT_M, bp - 1e-4f, EVAL_RAMP)
            val at = ThinBlobClearance.requiredM(CONTACT_M, bp, EVAL_RAMP)
            val hi = ThinBlobClearance.requiredM(CONTACT_M, bp + 1e-4f, EVAL_RAMP)
            assertTrue("requiredM continuous at breakpoint $bp", abs(lo - at) < 1e-3f && abs(hi - at) < 1e-3f)
        }
        assertEquals(CONTACT_M + EVAL_RAMP.nearM, ThinBlobClearance.requiredM(CONTACT_M, 0f, EVAL_RAMP), 1e-6f)
        assertEquals(flatReq(), ThinBlobClearance.requiredM(CONTACT_M, 5f, EVAL_RAMP), 1e-6f)  // far end == flat rule
        // near floor stays strictly above crashContactM (crash-class margin, never within EPS of it):
        assertTrue(ThinBlobClearance.requiredM(CONTACT_M, 0f, EVAL_RAMP) > CONTACT_M + 0.1f)
    }

    @Test fun smearRampConstructorRejectsBadConfigs() {
        SmearRamp(1.5f, 5.0f, 0.15f, 0.45f)   // the eval config must construct
        assertTrue("nearM >= fullM must be rejected", runCatching { SmearRamp(1f, 2f, 0.5f, 0.4f) }.isFailure)
        assertTrue("nearM == fullM must be rejected", runCatching { SmearRamp(1f, 2f, 0.5f, 0.5f) }.isFailure)
        assertTrue("slope 5 >= 1 must be rejected", runCatching { SmearRamp(1f, 1.1f, 0f, 0.5f) }.isFailure)
        assertTrue("slope exactly 1 must be rejected", runCatching { SmearRamp(0f, 2f, 0f, 2f) }.isFailure)
        assertTrue("fullD == nearD must be rejected", runCatching { SmearRamp(5f, 5f, 0.1f, 0.4f) }.isFailure)
        assertTrue("fullD < nearD must be rejected", runCatching { SmearRamp(5f, 1f, 0.1f, 0.4f) }.isFailure)
        assertTrue("negative nearD must be rejected", runCatching { SmearRamp(-1f, 5f, 0.1f, 0.4f) }.isFailure)
        assertTrue("negative nearM must be rejected", runCatching { SmearRamp(1f, 5f, -0.1f, 0.4f) }.isFailure)
    }

    // ==================== 2) corridor regression (reproduces the 2b clog) ====================

    /**
     * Two THIN single-cell OCC columns with the midline INSIDE the ramp-release band (flat-dirty,
     * ramp-clear) — the 2b corridor clog reproduced on a synthetic scene. Column faces sit on the
     * 0.25 m lattice, so the tested separations are the cell-aligned 1.75 m (midline 0.875 m off
     * each face) and 2.0 m (midline 1.0 m) — the same class as the evidence-corridor 1.6 m case
     * (midline 0.8 m = the required(0.8) fixed point): required = 1.10 > d, so the FLAT rule calls
     * the midline DIRTY (the retained-2d-base stuck epidemic), while required(d) = 0.80 < d makes
     * the EVAL ramp call it CLEAR.
     */
    @Test fun corridorMidlineDirtyUnderFlatRuleClearUnderRamp() {
        val g = TestGrid()
        fun wall(nlo: Float, e0: Float) = g.box(nlo, nlo + 4f, e0, e0 + 0.25f, -1.25f, -0.75f, CellState.OCCUPIED)
        wall(-2f, -0.25f)  // pair 1: inner faces 0 and 1.75 -> midline 0.875 off each
        wall(-2f, 1.75f)
        wall(-2f, 10.0f)   // pair 2 (far, no interference): faces 10.25 and 12.25 -> midline 1.0
        wall(-2f, 12.25f)
        val now = 0L
        for ((n, mid) in listOf(-1.5f to 0.875f, 0f to 0.875f, 0.5f to 0.875f, 0f to 11.25f, 1.5f to 11.25f)) {
            assertFalse("flat rule: corridor midline ($mid) must be DIRTY (the 2b clog: required 1.10 > $mid)",
                ThinBlobClearance.pointClear(g, n, mid, -1f, CONTACT_M, now, 0.25f))
            assertTrue("eval ramp: the same midline point ($mid) must be CLEAR (required = 0.80 < $mid, fixed point passes)",
                ThinBlobClearance.pointClear(g, n, mid, -1f, CONTACT_M, now, 0.25f, EVAL_RAMP))
        }
        // a point clearly inside the near floor stays dirty under BOTH (crash-class closure):
        assertFalse(ThinBlobClearance.pointClear(g, 0f, 0.05f, -1f, CONTACT_M, now, 0.25f))
        assertFalse(ThinBlobClearance.pointClear(g, 0f, 0.05f, -1f, CONTACT_M, now, 0.25f, EVAL_RAMP))
    }

    // ==================== 3) crash-class guard: brute-force predicate agreement ====================

    /**
     * The predicate is a FIXED POINT, verified against a brute-force per-cell scan, not intuition:
     * a point 1.05 m from a thin blob is DIRTY under the flat rule (1.05 <= 1.10) and CLEAR under
     * the ramp (required(1.05) = 0.65 + smear(1.05) = 0.80 < 1.05) — the ramp's designed release.
     * Everything within crashContactM = 0.65 of a thin blob stays dirty under BOTH (crash class
     * closed), and ramp-dirty is always a SUBSET of flat-dirty (nearM < fullM = SMEAR): the ramp
     * only ever RELAXES, never tightens. Far-field parity: at blob range >= fullD the ramp requires
     * exactly the flat 1.10 (smear(>=5) = 0.45 = SMEAR_MARGIN_M), so far-field blob verdicts are
     * byte-equal to the flat rule (asserted via the brute-force agreement below).
     */
    @Test fun crashClassGuardAgreesWithBruteForcePredicateScan() {
        val g = TestGrid()
        // isolated single-cell thin blobs at several ranges (isolated cells: thickness 1 -> THIN).
        val blobs = listOf(
            Triple(0f, 0f, -1.125f), Triple(2f, 0.75f, -1.125f), Triple(1f, -1.25f, -1.125f),
            Triple(4f, 1.5f, -1.125f), Triple(7.5f, 0f, -1.125f),
        )
        for ((n0, e0, d0) in blobs) g.box(n0, n0 + 0.25f, e0, e0 + 0.25f, -1.25f, -1f, CellState.OCCUPIED)
        val now = 0L
        val half = 0.25f / 2
        var n = -1.4f
        var dirtyFlat = 0; var dirtyRamp = 0; var probes = 0
        while (n <= 5.4f) {
            var e = -1.9f
            while (e <= 2.6f) {
                var minSq = Float.MAX_VALUE
                for ((bn, be, bd) in blobs) minSq = minOf(minSq, volDistSq(n, e, -1f, bn + half, be + half, bd, half))
                val legacy = ThinBlobClearance.pointClear(g, n, e, -1f, CONTACT_M, now, 0.25f)
                val ramped = ThinBlobClearance.pointClear(g, n, e, -1f, CONTACT_M, now, 0.25f, EVAL_RAMP)
                assertEquals("flat pointClear vs brute force at ($n,$e)", !flatDirty(minSq), legacy)
                assertEquals("ramp pointClear vs brute force at ($n,$e)", !rampDirty(minSq, EVAL_RAMP), ramped)
                if (!legacy) dirtyFlat++
                if (!ramped) dirtyRamp++
                assertFalse("ramp must only RELAX: ramp-dirty implies flat-dirty at ($n,$e)", !ramped && legacy)
                // crash-class closure: within crashContactM of a thin cell VOLUME, ALWAYS dirty both ways.
                if (minSq <= CONTACT_M * CONTACT_M) {
                    assertFalse("crash class: ($n,$e) is within crashContactM of thin space — flat must veto", legacy)
                    assertFalse("crash class: ($n,$e) is within crashContactM of thin space — ramp must veto", ramped)
                }
                probes++
                e += 0.11f
            }
            n += 0.13f
        }
        assertTrue("scene must actually exercise vetoes (flat dirty probes > 0)", dirtyFlat > 0)
        assertTrue("ramp must actually relax something (dirtyRamp < dirtyFlat, probes=$probes)", dirtyRamp < dirtyFlat)
        // the designed fixed-point demo: blob (0,0) face e=0.25 -> probe e=1.30 sits exactly 1.05 m
        // off the cell VOLUME: flat DIRTY (1.05 <= 1.10), ramp CLEAR (required(1.05) = 0.80 < 1.05).
        assertTrue("fixed point: 1.05 m from a thin blob must be CLEAR under the ramp",
            ThinBlobClearance.pointClear(g, 0.125f, 1.30f, -1f, CONTACT_M, 0L, 0.25f, EVAL_RAMP))
        assertFalse("...and DIRTY under the flat rule (1.05 <= 1.10)",
            ThinBlobClearance.pointClear(g, 0.125f, 1.30f, -1f, CONTACT_M, 0L, 0.25f))
    }

    // ==================== 4) off-flag byte identity ====================

    /**
     * ramp == null keeps EVERYTHING byte-identical: pointClear(null) equals the frozen legacy
     * formula `minSq > r*r + EPS` on every probe, and at the EVAL ramp constants even
     * minThinDistanceSqToThin RETURNS IDENTICAL VALUES (rMax == 0.65 + 0.45 == 1.10 == flat r —
     * the scan window is unchanged; only the comparison moved to the fixed point). The pre-existing
     * frozen suites (Plan3dThinBlobSmearTest, Plan3dFix17ThinPoseEscapeTest,
     * Plan3dMultiResClearanceTest) run unchanged as the wall's own byte-identity pins.
     */
    @Test fun offFlagIsByteIdenticalAndEvalRampKeepsRawValueSemantics() {
        val g = TestGrid()
        g.box(2.25f, 2.75f, 1.0f, 1.5f, -1.5f, -0.5f, CellState.OCCUPIED)   // the frozen FIX 7b smear column shape
        val now = 0L
        for ((n, e) in listOf(1.45f to 1.24f, 2.0f to 2.0f, 3.0f to 2.0f, 6.0f to 6.0f, 0.30f to 1.24f)) {
            val r = flatReq()
            val minSq = ThinBlobClearance.minThinDistanceSqToThin(g, n, e, -1f, CONTACT_M, now, 0.25f)
            assertEquals("legacy formula identity at ($n,$e)", minSq > r * r + EPS,
                ThinBlobClearance.pointClear(g, n, e, -1f, CONTACT_M, now, 0.25f))
            assertEquals("explicit ramp=null must behave as OFF at ($n,$e)",
                ThinBlobClearance.pointClear(g, n, e, -1f, CONTACT_M, now, 0.25f),
                ThinBlobClearance.pointClear(g, n, e, -1f, CONTACT_M, now, 0.25f, null))
            assertEquals("eval-ramp scan bound == flat rMax (1.10): RAW minThinDistanceSqToThin value unchanged at ($n,$e)",
                minSq, ThinBlobClearance.minThinDistanceSqToThin(g, n, e, -1f, CONTACT_M, now, 0.25f, EVAL_RAMP), 0f)
        }
        // envelope-off stays vacuous-true with a ramp too (frozen degeneracy preserved):
        assertTrue(ThinBlobClearance.pointClear(g, 2.5f, 1.25f, -1f, 0f, now, 0.25f, EVAL_RAMP))
        assertEquals(Float.MAX_VALUE, ThinBlobClearance.minThinDistanceSqToThin(g, 2.5f, 1.25f, -1f, 0f, now, 0.25f, EVAL_RAMP), 0f)
    }

    // ==================== 5) RyanAstar thin ring: ramp opens the corridor ====================

    /**
     * Two THIN (3-cell) walls along north; the coarse midline centres e_c = +/-0.25 sit 1.125 m of
     * CENTRE distance from the inner OCC columns (inner column centres +/-1.375): INSIDE the flat
     * thin ring (0.65 + 0.45 + cell/2 = 1.225) but OUTSIDE the ramp ring (0.65 + 0.15 + cell/2 =
     * 0.925). FLAT: every between-wall coarse cell is ring- or base-blocked -> no route across the
     * padded search box. RAMP: the midline columns are traversable -> route exists. Walls span
     * +/-16 m > the padded box (bbox(start,goal) + 8 m), so no around-the-end escape exists.
     */
    @Test fun astarRing_rampOpensThinCorridor_flatBlocksIt() {
        val g = TestGrid()
        fun wall(e0: Float) = g.box(-16f, 16f, e0, e0 + 0.75f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        wall(-2.0f)    // thin (3 cells), inner column e [-1.5,-1.25), centre -1.375
        wall(1.25f)    // thin (3 cells), inner column e [1.25,1.5), centre +1.375
        val start = robotAt(-7.5f, 0f, -1f)
        val flat = RyanAstar(envCfg).route(g, start, 7.5f, 0f, -1f, 0L)
        val ramped = RyanAstar(envCfg.copy(smearRamp = EVAL_RAMP)).route(g, start, 7.5f, 0f, -1f, 0L)
        assertTrue("flat thin ring (1.225) blocks the corridor: midline centre distance 1.125 <= 1.225 -> empty route",
            flat.isEmpty())
        assertTrue("eval ramp ring (0.925) must leave the corridor midline (centre distance 1.125 > 0.925) traversable",
            ramped.isNotEmpty())
        val last = ramped.last()
        assertTrue("ramp route must actually reach the goal",
            hypot((last.north - 7.5f).toDouble(), last.east.toDouble()) <= 1.0 + 1e-3)
    }

    /**
     * THICK blobs unchanged: the same corridor with 6-cell-thick walls (never THIN, so neither ring
     * fires — the base margin alone governs) must yield the SAME non-empty route with ramp ON and
     * OFF (the ramp only ever touches THIN-classification consumers).
     */
    @Test fun astarRing_thickBlobsUnchangedByRamp() {
        val g = TestGrid()
        fun wall(e0: Float) = g.box(-16f, 16f, e0, e0 + 1.5f, FixtureGrids.WALL_D0, FixtureGrids.WALL_D1, CellState.OCCUPIED)
        wall(-2.75f)   // 6 cells thick, inner column centre -1.375
        wall(1.25f)    // 6 cells thick, inner column centre +1.375
        val start = robotAt(-7.5f, 0f, -1f)
        val flat = RyanAstar(envCfg).route(g, start, 7.5f, 0f, -1f, 0L)
        val ramped = RyanAstar(envCfg.copy(smearRamp = EVAL_RAMP)).route(g, start, 7.5f, 0f, -1f, 0L)
        assertTrue("thick walls at this spacing leave a base-margin-clear midline (inner column centres +/-1.375 -> 1.125 > margin 0.65 from e_c=+/-0.25) — route must exist",
            flat.isNotEmpty())
        assertEquals("thick-blob behaviour must be BYTE-IDENTICAL under the ramp (ring fires on THIN cells only)",
            flat.map { listOf(it.north, it.east, it.down) }, ramped.map { listOf(it.north, it.east, it.down) })
    }
}
