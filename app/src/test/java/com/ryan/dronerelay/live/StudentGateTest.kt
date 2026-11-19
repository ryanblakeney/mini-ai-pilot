package com.ryan.dronerelay.live

import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.map.DepthFrame
import com.ryan.dronerelay.pilot.map.GridConfig
import com.ryan.dronerelay.pilot.map.GridPose
import com.ryan.dronerelay.pilot.map.RollingGrid
import com.ryan.dronerelay.pilot.map.VoxelKeys
import com.ryan.dronerelay.pilot.ports.RobotState
import org.junit.Assert.*
import org.junit.Test

/** Each veto reason once, stop always wins, accept on an open grid, fallback == plannerCmd on every veto. */
class StudentGateTest {
    private val planner = VelCmd(0.5f, 0.1f, 0f, 3f)                        // distinct fallback (lateral on purpose)
    private fun state(v: Float = 0f, yawDeg: Float = 0f) = RobotState(1000L, 0f, 0f, -3f, v, 0f, 0f, yawDeg)

    /** RollingGrid with ring origin at the test pose + a FREE-painted safe braking corridor + optional wall pair at n=wallN. */
    private fun grid(freeN: Float = 12f, wallN: Float? = null): RollingGrid {
        val g = RollingGrid(GridConfig.live())
        var n = -1f
        while (n <= freeN) {
            var e = -1f
            while (e <= 1f) { g.updateCell(VoxelKeys.keyOf(g.cfg, n, e, -3f), -2f, 1000L); e += 0.25f }
            n += 0.25f
        }
        if (wallN != null) for (e in -2..2) {
            g.updateCell(VoxelKeys.keyOf(g.cfg, wallN, e * 0.25f, -3f), 3f, 1000L)
            g.updateCell(VoxelKeys.keyOf(g.cfg, wallN + 0.25f, e * 0.25f, -3f), 3f, 1000L)
        }
        g.update(GridPose(1000L, 0f, 0f, -3f, 0f, 0f), DepthFrame(1000L, 4, 4, 4f, 4f, 2f, 2f, FloatArray(16) { Float.NaN }))
        return g
    }

    @Test fun stopAlwaysWins_evenWhenEverythingElseIsSafe() {
        val r = StudentGate().decide(VelCmd(0.5f, 0f, 0f, 0f), state(), grid(), 1000L, true, true, planner)
        assertFalse(r.accepted); assertEquals("stop-active", r.reason); assertEquals(planner, r.cmd)
    }

    @Test fun plannerWithoutSafeBackup_vetoes() {
        val r = StudentGate().decide(VelCmd(0.5f, 0f, 0f, 0f), state(), grid(), 1000L, false, false, planner)
        assertFalse(r.accepted); assertEquals("planner-no-safe-backup", r.reason); assertEquals(planner, r.cmd)
    }

    @Test fun unknownCellsOnTheStudentStopLine_veto() {
        // empty grid: nothing painted FREE -> UNKNOWN is unsafe (SAFE-1 contract)
        val g = RollingGrid(GridConfig.live())
        g.update(GridPose(1000L, 0f, 0f, -3f, 0f, 0f), DepthFrame(1000L, 4, 4, 4f, 4f, 2f, 2f, FloatArray(16) { Float.NaN }))
        val r = StudentGate().decide(VelCmd(1f, 0f, 0f, 0f), state(), g, 1000L, true, false, planner)
        assertFalse(r.accepted); assertEquals("student-stop-line", r.reason); assertEquals(planner, r.cmd)
    }

    @Test fun occupiedCorridorInsideStopDistancePlusMargin_vetoes() {
        // student fwd 1 m/s, standing still -> stop distance 0.65 m; wall at 1.4 m <= 0.65 + 1.0.
        // The RYAN-SAFE braking line (0.65 m) stays inside the FREE band, so this isolates veto 4.
        val g = grid(freeN = 1.25f, wallN = 1.5f)
        val r = StudentGate().decide(VelCmd(1f, 0f, 0f, 0f), state(), g, 1000L, true, false, planner)
        assertFalse("expected clearance veto, got ${r.reason}", r.accepted); assertEquals("clearance", r.reason); assertEquals(planner, r.cmd)
    }

    @Test fun acceptedOnOpenGrid_clampsToBounds() {
        val r = StudentGate().decide(VelCmd(2f, 0f, 0f, 45f), state(0.3f), grid(), 1000L, true, false, planner)
        assertTrue("expected accept, got ${r.reason}", r.accepted); assertEquals("ok", r.reason)
        assertEquals(1f, r.cmd.fwd, 0f); assertEquals(0f, r.cmd.right); assertEquals(0f, r.cmd.down); assertEquals(30f, r.cmd.yawRate, 0f)
    }

    @Test fun studentActionMapping_matchesTwinSemantics() {
        val c = studentActionToCmd(floatArrayOf(1f, 1f))
        assertEquals(1.0f, c.fwd, 1e-6f); assertEquals(28.6f, c.yawRate, 0.05f)   // 0.5 rad/s in deg/s
        val z = studentActionToCmd(floatArrayOf(0f, 0f))
        assertEquals(0.35f, z.fwd, 1e-6f); assertEquals(0f, z.yawRate, 1e-6f)
        val clamped = studentActionToCmd(floatArrayOf(-2f, 3f))                    // action clamp happens here too
        assertEquals(-0.3f, clamped.fwd, 1e-6f); assertEquals(28.6f, clamped.yawRate, 0.05f)
        assertTrue(studentActionToCmd(floatArrayOf(0.4f, 0.2f)).right == 0f && studentActionToCmd(floatArrayOf(0.4f, 0.2f)).down == 0f)
    }
}
