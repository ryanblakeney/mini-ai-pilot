package com.ryan.dronerelay

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.hypot

/**
 * JVM unit tests for the Option D drift-guard (card t_a23f7608): deadband exactness, P-law exactness,
 * direction, cap, body/world rotation correctness, hover-pivot, stop_v override + priority, determinism.
 * No Android imports — DriftGuard is pure Kotlin by contract.
 */
class DriftGuardTest {

    private fun tele(yaw: Double = 0.0, vn: Double = 0.0, ve: Double = 0.0, tMs: Long = 0L) =
        Telemetry(tMs, "test", 0.0, 0.0, yaw, 0.0, 0.0, 5.0, vn, ve, 0.0, 100, 0.0, true, 12)

    private fun mag(n: Float, e: Float) = hypot(n, e)

    // --- deadband exactness: just below -> no correction; just above -> correction present -------------
    @Test fun deadbandJustBelowNoCorrection() {
        val cmd = VelCmd(0.5f, 0f, 0f, 0f)
        val r = DriftGuard.correct(cmd, tele(vn = 0.5999), 0f, 0f)   // residual 0.0999 < 0.10
        assertEquals(0f, r.corrN, 1e-9f); assertEquals(0f, r.corrE, 1e-9f)
        assertEquals(cmd, r.cmd); assertFalse(r.stopV); assertTrue(r.reasons.isEmpty())
    }

    @Test fun deadbandAtExactValueStillNoCorrection() {
        val r = DriftGuard.correct(VelCmd(0.5f, 0f, 0f, 0f), tele(vn = 0.6), 0f, 0f)  // residual == DEADBAND is not > it
        assertEquals(0f, r.corrN, 1e-6f)
    }

    @Test fun deadbandJustAboveCorrects() {
        val r = DriftGuard.correct(VelCmd(0.5f, 0f, 0f, 0f), tele(vn = 0.601), 0f, 0f) // residual 0.001 above db
        assertTrue("correction must start just above the deadband", abs(r.corrN) > 1e-5f)
        assertTrue(r.corrN < 0f)   // opposes the northward residual
    }

    // --- P-law exactness: |corr| == KP*(|res|-DEADBAND) -----------------------------------------------
    @Test fun correctionMagnitudeMatchesPLaw() {
        // cmd north 0.5 (yaw 0), meas north 0.7 -> residual 0.2 -> expect 0.8*(0.2-0.1) = 0.08 south
        val r = DriftGuard.correct(VelCmd(0.5f, 0f, 0f, 0f), tele(vn = 0.7), 0f, 0f)
        assertEquals(0.08f, mag(r.corrN, r.corrE), 1e-5f)
        assertEquals(-0.08f, r.corrN, 1e-5f); assertEquals(0f, r.corrE, 1e-5f)
    }

    @Test fun correctionOpposesResidualDiagonal() {
        // cmd = 0 north (stationary? no: use a real cmd), residual NE -> correction SW
        val cmd = VelCmd(0.3f, 0.4f, 0f, 0f)                    // yaw 0 -> world (0.3, 0.4)
        val r = DriftGuard.correct(cmd, tele(vn = 0.8, ve = 0.9), 0f, 0f)  // residual (0.5, 0.5)
        assertTrue(r.corrN < 0f && r.corrE < 0f)
        assertEquals(0.8f * (kotlin.math.hypot(0.5, 0.5).toFloat() - 0.10f), mag(r.corrN, r.corrE), 1e-5f)
        // residual (0.5,0.5) -> correction at brg 225, i.e. corrN==corrE
        assertEquals(r.corrN, r.corrE, 1e-6f)
        // the rewritten cmd must have moved the other way: cmd decreased in both axes
        assertTrue(r.cmd.fwd < cmd.fwd && r.cmd.right < cmd.right)
    }

    // --- cap at MAX_CORRECTION_MPS ---------------------------------------------------------------------
    @Test fun correctionIsCapped() {
        val r = DriftGuard.correct(VelCmd(0.5f, 0f, 0f, 0f), tele(vn = 3.0), 0f, 0f)   // residual 2.5 -> raw 1.92
        assertEquals(0.6f, mag(r.corrN, r.corrE), 1e-5f)   // = MAX_CORRECTION_MPS
        assertTrue(r.reasons.isNotEmpty())
    }

    // --- world-frame rotation: command fwd at yaw 90, extra drift EAST -> correction on the BODY axis --
    @Test fun rotationLandsOnCorrectBodyAxis() {
        // yaw=90 (nose EAST): cmd fwd=1 -> world (0,1). Drifting faster east (1.2) -> residual +0.2 east.
        // Correction must be world-west => on a nose-east aircraft that is body -forward, ~zero right.
        val r = DriftGuard.correct(VelCmd(1f, 0f, 0f, 0f), tele(yaw = 90.0, ve = 1.2), 0f, 0f)
        assertEquals(0.92f, r.cmd.fwd, 1e-4f)     // 1 - 0.08 along body fwd (i.e. pushed aft)
        assertEquals(0f, r.cmd.right, 1e-4f)       // no strafe invented by the guard
        assertEquals(0f, r.cmd.down, 0f); assertEquals(0f, r.cmd.yawRate, 0f)
    }

    // --- hover-pivot: stationary cmd + nonzero yawRate + drifting ground velocity ------------------------
    @Test fun hoverPivotHoldsGroundZeroKeepsYawAndDown() {
        val cmd = VelCmd(0f, 0f, -0.1f, 20f)       // pivot in place: descend -0.1 (up), yaw +20 deg/s
        val r = DriftGuard.correct(cmd, tele(yaw = 45.0, vn = 0.4, ve = 0.3), 0f, 0f)
        // meas 0.5 m/s > HOLD_DEADBAND -> corr = -1.2*meas = (-0.48,-0.36), |corr| = 0.6 exactly at the cap
        assertEquals(0.6f, mag(r.corrN, r.corrE), 1e-5f)
        assertTrue(r.reasons.any { it.contains("hold") })
        assertEquals(-0.1f, r.cmd.down, 0f)        // vertical UNTOUCHED
        assertEquals(20f, r.cmd.yawRate, 0f)       // yaw UNTOUCHED (pivot keeps turning)
        assertEquals(0.6f, hypot(r.cmd.fwd, r.cmd.right), 1e-4f)   // magnitude preserved through the frame change
    }

    @Test fun hoverWithinHoldDeadbandUntouched() {
        val cmd = VelCmd(0f, 0f, 0f, 10f)
        val r = DriftGuard.correct(cmd, tele(vn = 0.03, ve = 0.03), 0f, 0f)  // |meas| = 0.0424 < 0.05
        assertEquals(0f, r.corrN, 0f); assertEquals(0f, r.corrE, 0f); assertEquals(cmd, r.cmd)
    }

    // --- boundary stop_v override ------------------------------------------------------------------------
    /** Wall at east > 2 m (home-relative). Free-corridor query samples the lookahead ray. */
    private val eastWall = object : BoundaryMap {
        override fun freeAlong(originNorthM: Float, originEastM: Float, dirN: Float, dirE: Float, distM: Float): Boolean {
            for (i in 1..10) {
                if (originEastM + dirE * distM * i / 10f > 2f) return false
            }
            return true
        }
    }

    @Test fun stopVOverridesGuardWhenDriftingIntoWall() {
        // at east 1.6, drifting EAST (0.5 m/s) into the wall at 2 m: lookahead max(1.0, 0.25)=1.0 reaches 2.6 -> blocked
        val cmd = VelCmd(0f, 0f, -0.2f, 5f)                              // hold cmd -> guard correction exists
        val r = DriftGuard.correct(cmd, tele(vn = 0.0, ve = 0.5), 0f, 1.6f, eastWall)
        assertTrue(r.stopV)
        assertEquals(0f, r.cmd.fwd, 0f); assertEquals(0f, r.cmd.right, 0f)  // horizontal ground-stop
        assertEquals(-0.2f, r.cmd.down, 0f); assertEquals(5f, r.cmd.yawRate, 0f)  // attitude commands KEPT
        assertTrue(r.reasons.any { it.startsWith("stop-v") })
        assertTrue(mag(r.corrN, r.corrE) > 0f)   // a guard correction existed AND was overridden
        // same situation, no boundary: correction is applied normally instead
        val r2 = DriftGuard.correct(cmd, tele(vn = 0.0, ve = 0.5), 0f, 1.6f)
        assertFalse(r2.stopV); assertTrue(mag(r2.corrN, r2.corrE) > 0.5f); assertEquals(0f, r2.cmd.fwd, 1e-4f)
        assertTrue(hypot(r2.cmd.fwd, r2.cmd.right) > 0.5f)
    }

    @Test fun stopVTriggersOnFinalCorrectedHeadingToo() {
        // measured velocity small (below deadband: no drift-based trigger) but the FINAL corrected heading
        // is toward the wall: hold cmd, meas = 0.09 east (under DEADBAND 0.10 but over HOLD deadband 0.05)
        // -> hold corr = -1.2*0.09 = -0.108 WEST... pick the mirrored case instead: wall WEST at east < -2 m.
        val westWall = object : BoundaryMap {
            override fun freeAlong(oN: Float, oE: Float, dN: Float, dE: Float, dM: Float): Boolean {
                for (i in 1..10) if (oE + dE * dM * i / 10f < -2f) return false
                return true
            }
        }
        // hold cmd, meas 0.09 east: drift 0.09 < DEADBAND -> no drift trigger; corr = -0.108 west; final -0.108 < -0.01
        // final heading WEST toward the western wall; at east -1.5 the 1.0 m lookahead reaches -2.5 -> blocked
        val r = DriftGuard.correct(VelCmd(0f, 0f, 0f, 0f), tele(ve = 0.09), 0f, -1.5f, westWall)
        assertTrue("final corrected heading toward a wall must stop_v", r.stopV)
    }

    // --- stop_v priority when both would act -------------------------------------------------------------
    @Test fun stopVPriorityOverDriftCorrection() {
        // drifting mode: cmd north 0.5, meas east-drift 0.8 at east 1.5 -> drift-mode corr AND east-bound trigger
        val cmd = VelCmd(0.5f, 0f, -0.1f, 3f)
        val r = DriftGuard.correct(cmd, tele(vn = 0.5, ve = 0.8), 0f, 1.5f, eastWall)
        assertTrue(r.stopV)                                  // stop_v WINS
        assertEquals(0f, r.cmd.fwd, 0f); assertEquals(0f, r.cmd.right, 0f)
        assertTrue(r.reasons.any { it.startsWith("stop-v") })
        assertTrue(r.reasons.any { it.startsWith("drift-guard corr") })   // both reasons logged, stop_v acted
        assertEquals(-0.1f, r.cmd.down, 0f); assertEquals(3f, r.cmd.yawRate, 0f)
    }

    // --- determinism -------------------------------------------------------------------------------------
    @Test fun identicalInputsIdenticalOutputs() {
        val cmd = VelCmd(0.42f, -0.31f, 0.07f, 12f)
        val t = tele(yaw = 313.7, vn = 0.61, ve = -0.44, tMs = 1234567L)
        val a = DriftGuard.correct(cmd, t, 3f, -2f, NoBoundary)
        val b = DriftGuard.correct(cmd, t, 3f, -2f, NoBoundary)
        assertEquals(a.cmd, b.cmd)
        assertEquals(a.corrN, b.corrN, 0f); assertEquals(a.corrE, b.corrE, 0f)
        assertEquals(a.stopV, b.stopV)
        assertEquals(a.reasons, b.reasons)
    }

    // --- envelope: guard never emits horizontal > 1 m/s and never touches down/yaw ------------------------
    @Test fun horizontalEnvelopeAndUntouchedAxes() {
        val cfg = DriftGuardConfig(MAX_CORRECTION_MPS = 5f)   // temporarily remove the cap to probe the hard envelope
        val r = DriftGuard.correct(VelCmd(0.5f, 0f, 0.3f, -7f), tele(vn = 4.0, ve = 3.0), 0f, 0f, cfg = cfg)
        assertTrue(hypot(r.cmd.fwd, r.cmd.right) <= 1.0001f)
        assertEquals(0.3f, r.cmd.down, 0f); assertEquals(-7f, r.cmd.yawRate, 0f)
    }
}
