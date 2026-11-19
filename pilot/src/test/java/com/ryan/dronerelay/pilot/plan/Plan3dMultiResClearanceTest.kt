package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * PLAN-3Db step2c (t_2875e54f): the FUSED read path is SPLIT per arm. The fine (0.10 m) cells
 * participate in the CrashEnvelope crash-arm veto ONLY (cfg.fineInCrashArm, DEFAULT TRUE — the
 * eval-proved pole-crash preventer); the ThinBlobClearance thin arm is COARSE-ONLY by default
 * (cfg.fineInThinArm, DEFAULT FALSE — the 32-seed sim eval proved the thin-arm fusion clogs
 * corridors: stuck 9 -> 20 with >1 m true clearance everywhere). Each test asserts the veto comes
 * from the arm whose flag is ON, and that the disabled arm's verdict equals the coarse-only base.
 * The A* lattice stays coarse-only (RyanAstar untouched).
 *
 * Scene: the coarse store holds NOTHING near the pole (its free walks alone leave the coarse cell
 * at 3.07 m non-occupied), while the fine near-field grid holds the 0.10 m pole image there
 * (fed through the public store API — exactly what the fine grid's own near-field DDA writes).
 */
class Plan3dMultiResClearanceTest {

    private val contactM = 0.65f          // live crashContactM (runner default)
    private val cell = 0.25f

    private fun seg(): List<RoutePoint> = (0..12).map { i ->
        RoutePoint(2.3f + 0.14f * i, 0f, -4.7f)     // straight cut through (3.07, 0, -4.7)
    }

    private fun markFinePole(f: RollingGrid, t: Long) {
        for (j in -1..1)
            f.updateCell(VoxelKeys.keyOf(f.cfg, 3.07f, 0f, -4.7f + 0.1f * j), f.cfg.lHit, t)
    }

    @Test fun fineOnlyCubeVetoesSegmentViaCrashArmAlone() {
        val base = RollingGrid(GridConfig(raysX = 8, raysY = 8, multiResNearM = 0.0, multiResCellM = 0.0))
        val fused = RollingGrid(GridConfig(raysX = 8, raysY = 8))                 // multi-res ON: crash arm on, thin arm OFF (step2c defaults)
        val tBase = 100_000L; val tFused = 100_500L                                 // distinct clocks per grid cache

        // coarse occupancy alone: empty coarse store => every coarse check passes (UNKNOWN is not
        // an OCC obstacle for these gates), proving the veto below comes from the FINE cells only.
        assertEquals(CellState.UNKNOWN, base.query(3.07f, 0f, -4.7f, tBase))
        assertTrue("coarse-only: crash envelope clear", CrashEnvelope.polylineClear(base, seg(), contactM, tBase, cell))
        assertTrue("coarse-only: thin-blob envelope clear", ThinBlobClearance.polylineClear(base, seg(), contactM, tBase, cell))

        // same scene with the fine near-field grid holding the pole image at 3.07 m:
        markFinePole(fused.fine!!, tFused)
        val f = fused.fine!!
        assertEquals("fine cell at the pole image is OCCUPIED (store-level: the fine grid's ring origin is unset in this synthetic scene)",
            CellState.OCCUPIED, f.queryCell(VoxelKeys.keyOf(f.cfg, 3.07f, 0f, -4.7f), tFused))
        assertEquals("the coarse cell itself stays NOT occupied (fine-only scene)",
            CellState.UNKNOWN, fused.query(3.07f, 0f, -4.7f, tFused))
        assertFalse("crash envelope (fineInCrashArm default ON) must reject the segment through the fine-only cube",
            CrashEnvelope.polylineClear(fused, seg(), contactM, tFused, cell))
        assertTrue("thin-blob envelope (fineInThinArm default OFF) must PASS: the step2b thin-arm fusion is gone — the veto above is the CRASH ARM alone",
            ThinBlobClearance.polylineClear(fused, seg(), contactM, tFused, cell))
    }

    @Test fun fineInThinArmOffLeavesThinArmCoarseOnlyEvenWithFineGridPresent() {
        // A segment the coarse-only baseline passes still passes with the fine grid holding the pole
        // image: fineInThinArm=false means a fine-only cube raises NO thin-arm requirement at all.
        val base = RollingGrid(GridConfig(raysX = 8, raysY = 8, multiResNearM = 0.0, multiResCellM = 0.0))
        val fine = RollingGrid(GridConfig(raysX = 8, raysY = 8))                    // fine grid present, thin arm OFF (default)
        val tBase = 103_000L; val tFine = 103_500L
        markFinePole(fine.fine!!, tFine)

        assertTrue("coarse-only baseline passes the segment", ThinBlobClearance.polylineClear(base, seg(), contactM, tBase, cell))
        assertTrue("same segment passes with the fine grid present but thin arm disabled (parity)",
            ThinBlobClearance.polylineClear(fine, seg(), contactM, tFine, cell))
        // ...and the SAME grid with the flag explicitly OFF behaves identically to the default OFF above.
        val explicit = RollingGrid(GridConfig(raysX = 8, raysY = 8, fineInThinArm = false))
        markFinePole(explicit.fine!!, 103_800L)
        assertTrue(ThinBlobClearance.polylineClear(explicit, seg(), contactM, 103_800L, cell))
    }

    @Test fun fineInThinArmOnRestoresTheThinArmFusion() {
        // Opt-in parity with step2b: with fineInThinArm=true the fine-only cube again counts as a
        // THIN obstacle carrying the full requiredM = 0.65 + 0.45 smear requirement.
        val g = RollingGrid(GridConfig(raysX = 8, raysY = 8, fineInThinArm = true))
        val t = 104_000L
        markFinePole(g.fine!!, t)
        assertFalse("thin arm fused: segment through the fine-only cube violates requiredM(0.65) = 1.10",
            ThinBlobClearance.polylineClear(g, seg(), contactM, t, cell))
    }

    @Test fun fineFusedDistanceUsesOwnCellVolumeAndRespectsTheCrashMargin() {
        val g = RollingGrid(GridConfig(raysX = 8, raysY = 8))                        // crash arm on, thin arm off (defaults)
        val t = 101_000L
        markFinePole(g.fine!!, t)
        // a point 0.65 + a clear slice away from the fine cube volume: the crash arm passes but the
        // point sits right at the boundary — the fine cube is measured as its OWN 0.10 m volume,
        // not the coarse 0.25 one. The thin arm (requiredM = 1.10) does NOT veto anymore: its flag
        // is off, so the fine cube raises no thin requirement even inside 1.10 m of it.
        val n = 3.07f + 0.05f + 0.70f                    // 0.70 m from the fine cube face
        assertTrue("crash arm: outside the 0.65 envelope of the fine cube",
            CrashEnvelope.pointClear(g, n, 0f, -4.7f, contactM, t, cell))
        assertTrue("thin arm disabled: inside the old 1.10 margin of a fine cube but the coarse grid knows nothing — passes",
            ThinBlobClearance.pointClear(g, n, 0f, -4.7f, contactM, t, cell))
        // well clear of the fine cells both arms pass (frozen behaviour when nothing is near)
        assertTrue(CrashEnvelope.pointClear(g, 6.5f, 0f, -4.7f, contactM, t, cell))
        assertTrue(ThinBlobClearance.pointClear(g, 6.5f, 0f, -4.7f, contactM, t, cell))
    }

    @Test fun bothFlagsOffParityWithMultiResDisabled() {
        // Disabled-flags parity: multi-res ON but BOTH arm flags off must answer exactly like a
        // multi-res-OFF grid on the same scene (zero fine consumption, zero disabled cost).
        val off = RollingGrid(GridConfig(raysX = 8, raysY = 8, multiResNearM = 0.0, multiResCellM = 0.0))
        val flagsOff = RollingGrid(GridConfig(raysX = 8, raysY = 8, fineInThinArm = false, fineInCrashArm = false))
        val tOff = 105_000L; val tFlags = 105_500L
        markFinePole(flagsOff.fine!!, tFlags)                                           // same fine scene the other tests veto on
        assertTrue(CrashEnvelope.polylineClear(off, seg(), contactM, tOff, cell))
        assertTrue(ThinBlobClearance.polylineClear(off, seg(), contactM, tOff, cell))
        assertTrue("flags-off crash envelope == coarse-only verdict", CrashEnvelope.polylineClear(flagsOff, seg(), contactM, tFlags, cell))
        assertTrue("flags-off thin envelope == coarse-only verdict", ThinBlobClearance.polylineClear(flagsOff, seg(), contactM, tFlags, cell))
    }

    @Test fun envelopeOffKeepsTheFineGridOutOfTheVerdict() {
        val g = RollingGrid(GridConfig(raysX = 8, raysY = 8))
        markFinePole(g.fine!!, 102_000L)
        // crashContactM <= 0 = envelope OFF (frozen convention): BOTH objects answer "clear"
        // without consulting the fine grid — byte-identical envelope-off semantics.
        assertTrue(CrashEnvelope.polylineClear(g, seg(), 0f, 102_000L, cell))
        assertTrue(ThinBlobClearance.polylineClear(g, seg(), 0f, 102_000L, cell))
    }
}
