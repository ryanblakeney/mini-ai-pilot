package com.ryan.dronerelay.pilot.ports

import com.ryan.dronerelay.pilot.core.VelCmd
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class PortsTest {
    private val good = RobotState(1000, 1f, 2f, -5f, 0.5f, -0.5f, 0f, 90f)

    @Test fun validRejectsAnyNonFiniteField() {
        assertTrue(good.valid)
        assertFalse(good.copy(north = Float.NaN).valid)
        assertFalse(good.copy(down = Float.POSITIVE_INFINITY).valid)
        assertFalse(good.copy(velE = Float.NaN).valid)
        assertFalse(good.copy(yawDeg = Float.NaN).valid)
    }

    @Test fun portsAreImplementableHeadlessly() {
        // the seams compile and work with trivial in-memory impls (the runner does the same over a socket)
        val pose = object : PoseSource { override fun latest(): RobotState? = good }
        val depth = object : DepthSource { override fun latest() = null }
        val sent = ArrayList<VelCmd>()
        val sink = object : CommandSink {
            override fun sendVel(cmd: VelCmd) = sent.add(cmd)
            override fun takeoff(done: (Boolean, String) -> Unit) = done(true, "ok")
            override fun land(done: (Boolean, String) -> Unit) = done(true, "ok")
        }
        val planner = object : Planner {
            override val name = "toward-goal"
            override fun plan(state: RobotState, goalNorth: Float, goalEast: Float, goalDown: Float) =
                VelCmd(goalNorth - state.north, goalEast - state.east, 0f, 0f)
        }
        assertEquals(good, pose.latest())
        assertNull(depth.latest())
        assertTrue(sink.sendVel(VelCmd(1f, 0f, 0f, 0f)))
        assertEquals(1, sent.size)
        var took = false; sink.takeoff { ok, _ -> took = ok && took }
        sink.land { _, _ -> }
        assertEquals(VelCmd(10f, 9f, 0f, 0f), planner.plan(RobotState(0, 0f, 0f, 0f, 0f, 0f, 0f, 0f), 10f, 9f, -5f))
        assertEquals("toward-goal", planner.name)
    }
}
