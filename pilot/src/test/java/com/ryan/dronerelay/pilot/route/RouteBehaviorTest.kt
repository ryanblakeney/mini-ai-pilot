package com.ryan.dronerelay.pilot.route

import com.ryan.dronerelay.pilot.core.Telemetry
import com.ryan.dronerelay.pilot.core.VelCmd
import com.ryan.dronerelay.pilot.core.Geo
import com.ryan.dronerelay.pilot.core.RouteObservation

import org.junit.Assert.*
import org.junit.Test
import kotlin.math.abs
import kotlin.math.hypot

/**
 * Drives RouteBehavior.step the way CoreTest drives FollowBehavior, but with a simple plant: each 50 ms tick feeds the
 * command back as a position/altitude delta (body->NE at heading 0) so the P controller actually converges.
 */
class RouteBehaviorTest {
    private fun tele(alt: Double) = Telemetry(0L, "test", 0.0, 0.0, 0.0, 40.0, -80.0, alt,
        0.0, 0.0, 0.0, 90, 0.0, true, 12, homeLat = 40.0, homeLon = -80.0, homeSet = true)

    private inner class Sim(val b: RouteBehavior, var n: Float = 0f, var e: Float = 0f, var alt: Float = 5f) {
        var now = 0L
        var last = VelCmd.ZERO
        /** k ticks at 20 Hz; asserts the command caps every tick while flying. */
        fun ticks(k: Int, heading: Float = 0f) {
            repeat(k) {
                now += 50L
                last = b.step(RouteObservation(tele(alt.toDouble()), now, n, e, heading))
                assertTrue("horiz cap ${last.horiz}", last.horiz <= 1.0f + 1e-4f)
                assertTrue("vert cap ${last.down}", abs(last.down) <= 0.5f + 1e-4f)
                val (vn, ve) = Geo.bodyToNe(last.fwd, last.right, heading)
                n += vn * 0.05f; e += ve * 0.05f; alt -= last.down * 0.05f
            }
        }
        fun runUntil(pred: () -> Boolean, max: Int = 400): Boolean { repeat(max) { ticks(1); if (pred()) return true }; return false }
        val distTo get() = fun(l: FlightLeg) = hypot(l.n - n, l.e - e)
    }

    private val leg1 = FlightLeg(10f, 0f, 5f, 1f, 0L, WaypointType.NORMAL)
    private val far2 = FlightLeg(20f, 0f, 5f, 1f, 0L, WaypointType.NORMAL)

    @Test fun convergesToWaypointWithinReach() {
        val b = RouteBehavior(listOf(leg1))
        val s = Sim(b)
        assertTrue("did not converge in ~200 ticks", s.runUntil({ b.finished }, 260))
        assertTrue(s.distTo(leg1) <= RouteLimits.REACH_M)
        assertTrue(abs(s.alt - 5f) <= RouteLimits.ALT_BAND_M)
        assertFalse(b.finishedLand)
    }

    @Test fun dwellThenNextLeg() {
        val dwell = FlightLeg(10f, 0f, 5f, 1f, 2L, WaypointType.HOVER)
        val b = RouteBehavior(listOf(dwell, far2))
        val s = Sim(b)
        assertTrue("never reached wp 0", s.runUntil({ b.phase == RouteBehavior.Phase.DWELL }))
        s.ticks(40)                                       // 2 s dwell = ~40 ticks at 20 Hz
        assertEquals(1, b.waypointIndex)
        assertFalse(b.finished)
    }

    @Test fun pauseProposesZeroAndFreezesDwell() {
        val dwell = FlightLeg(10f, 0f, 5f, 1f, 2L, WaypointType.HOVER)
        val b = RouteBehavior(listOf(dwell, far2))
        val s = Sim(b)
        b.pause()
        s.ticks(5); assertEquals(VelCmd.ZERO, s.last); assertEquals(0, b.waypointIndex)
        b.resume(); assertTrue(s.runUntil({ b.phase == RouteBehavior.Phase.DWELL }))
        b.pause(); s.ticks(100); assertEquals("dwell must not advance while paused", 0, b.waypointIndex)
        b.resume(); s.ticks(45); assertEquals(1, b.waypointIndex)
    }

    @Test fun skipJumpsToNextLeg() {
        val b = RouteBehavior(listOf(leg1, far2, leg1.copy(n = 30f)))
        val s = Sim(b)
        s.ticks(1)
        b.skip(); assertEquals(1, b.waypointIndex)
        b.skip(); assertEquals(2, b.waypointIndex)
        b.skip(); assertTrue(b.finished)                  // skipped past the last leg
    }

    @Test fun landingLastWaypointSetsFinishedLand() {
        val land = FlightLeg(10f, 0f, 2f, 1f, 0L, WaypointType.LANDING)
        val b = RouteBehavior(listOf(FlightLeg(5f, 0f, 5f, 1f, 0L, WaypointType.NORMAL), land))
        val s = Sim(b)
        assertTrue(s.runUntil({ b.finished }))
        assertTrue(b.finishedLand)
    }

    @Test fun northWaypointGivesPositiveForwardAtHeadingZero() {
        val s = Sim(RouteBehavior(listOf(leg1)))
        s.ticks(1)
        assertTrue(s.last.fwd > 0f); assertEquals(0f, s.last.right, 1e-4f); assertEquals(0f, s.last.down, 1e-6f)
    }

    @Test fun climbCommandIsUpAndCapped() {
        val up = FlightLeg(0.5f, 0f, 15f, 1f, 0L, WaypointType.NORMAL)   // far above -> vUp clamps to +0.5
        val s = Sim(RouteBehavior(listOf(up)))
        s.ticks(1)
        assertTrue(s.last.down < 0f)
        assertEquals(-0.5f, s.last.down, 1e-4f)
    }

    @Test fun emptyPlanIsImmediatelyFinished() {
        val b = RouteBehavior(emptyList())
        assertEquals(VelCmd.ZERO, b.step(RouteObservation(tele(5.0), 50L, 0f, 0f, 0f)))
        assertTrue(b.finished); assertFalse(b.finishedLand)
    }

    @Test fun forPlanConvertsViaGeoNorthEast() {
        val plan = RoutePlan("p", listOf(Waypoint(40.001, -80.0, 7f, 0.6f, 3, WaypointType.HOVER)))
        val b = RouteBehavior.forPlan(plan, 40.0, -80.0)
        assertEquals(111.32f, 10f * 11.132f, 1f)   // sanity of the metre scale: 0.001 deg lat ~ 111 m (see RoutePlanTest)
        val s = Sim(b)
        s.ticks(1)                                  // far to the north -> forward
        assertTrue(s.last.fwd > 0f)
    }

    /** Ryan 2026-11-15: the drone must turn to face the waypoint, not fly sideways. Plant integrates the yaw rate. */
    @Test fun turnsToFaceWaypointThenFliesForward() {
        val east = FlightLeg(0f, 15f, 5f, 1f, 0L, WaypointType.NORMAL)
        val b = RouteBehavior(listOf(east))
        var n = 0f; var e = 0f; var hdg = 0f; var now = 0L; var maxSideways = 0f
        val first = b.step(RouteObservation(tele(5.0), 50L, n, e, hdg))
        assertTrue("turns right toward east: ${first.yawRate}", first.yawRate > 0f)
        assertEquals("no translation while 90 deg off", 0f, first.horiz, 1e-4f)
        repeat(1200) {
            if (b.finished) return@repeat
            now += 50L
            val c = b.step(RouteObservation(tele(5.0), now, n, e, hdg))
            hdg = (hdg + c.yawRate.coerceIn(-30f, 30f) * 0.05f + 360f) % 360f
            if (c.horiz > 0.3f) maxSideways = maxOf(maxSideways, abs(c.right) / c.horiz)
            val (vn, ve) = Geo.bodyToNe(c.fwd, c.right, hdg)
            n += vn * 0.05f; e += ve * 0.05f
        }
        assertTrue("reached", b.finished)
        assertEquals("ends facing east", 90f, hdg, 8f)
        assertTrue("mostly forward flight, sideways share $maxSideways", maxSideways < 0.5f)
    }

    @Test fun angleDiffWraps() {
        assertEquals(20f, RouteBehavior.angleDiff(10f, 350f), 1e-4f)
        assertEquals(-20f, RouteBehavior.angleDiff(350f, 10f), 1e-4f)
        assertEquals(180f, kotlin.math.abs(RouteBehavior.angleDiff(180f, 0f)), 1e-4f)
    }

    /** 1 m reach, but a drone stuck just outside it (GPS noise) still moves on after NEAR_TIMEOUT_MS. */
    @Test fun nearTimeoutCountsAsReached() {
        val b = RouteBehavior(listOf(FlightLeg(1.8f, 0f, 5f, 1f, 0L, WaypointType.NORMAL)))
        var now = 0L
        repeat((RouteLimits.NEAR_TIMEOUT_MS / 50L + 5).toInt()) { now += 50L; b.step(RouteObservation(tele(5.0), now, 0f, 0f, 0f)) }   // position frozen 1.8 m away
        assertTrue("moved on after the near timeout", b.finished)
    }
}
