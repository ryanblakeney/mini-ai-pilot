package com.ryan.dronerelay.pilot.plan

import org.junit.Assert.assertEquals
import org.junit.Test

/** followCarrot (FOL1 design contract D) — pure carrot geometry, pinned numerically. */
class FollowGoalTest {

    private val cruise = -4.7f
    private val drone = RoutePoint(0f, 0f, cruise)

    @Test fun straightWalkNorthLeadsOneSecondThenStandsOffFive() {
        val t = FollowTarget(10f, 0f, -0.875f, 1f, 0f)
        val c = followCarrot(t, drone, 5f, cruise, leadS = 1f, speedScale = 1f)
        // pred = target + 1 m north; carrot = 5 m SOUTH of pred => 4 m south of the target
        assertEquals(6.0, c.north.toDouble(), 1e-5)
        assertEquals(0.0, c.east.toDouble(), 1e-5)
        assertEquals(-4.7, c.down.toDouble(), 1e-5)
    }

    @Test fun stationaryTargetUsesDroneToTargetLine() {
        val t = FollowTarget(10f, 0f, -0.875f, 0f, 0f)
        val c = followCarrot(t, drone, 5f, cruise)
        assertEquals(5.0, c.north.toDouble(), 1e-5)   // target minus 5 m toward the drone
        assertEquals(0.0, c.east.toDouble(), 1e-5)
    }

    @Test fun diagonalWalkIsBandCorrect() {
        val t = FollowTarget(10f, 10f, -0.875f, 0.6f, 0.8f)   // speed exactly 1
        val c = followCarrot(t, drone, 5f, cruise, leadS = 1f, speedScale = 1f)
        // pred = (10.6, 10.8); dir = (0.6, 0.8); carrot = pred - 5*dir = (7.6, 6.8)
        assertEquals(7.6, c.north.toDouble(), 1e-5)
        assertEquals(6.8, c.east.toDouble(), 1e-5)
    }

    @Test fun speedScaleScalesOnlyTheLead() {
        val t = FollowTarget(10f, 0f, -0.875f, 1f, 0f)
        val c = followCarrot(t, drone, 5f, cruise, leadS = 1f, speedScale = 0.6f)
        // pred = target + 0.6 m; carrot = pred - 5 = target - 4.4
        assertEquals(5.6, c.north.toDouble(), 1e-5)
    }

    @Test fun standoffIsBandedToFourSix() {
        val t = FollowTarget(10f, 0f, -0.875f, 1f, 0f)
        val near = followCarrot(t, drone, 2f, cruise, leadS = 1f, speedScale = 1f)
        assertEquals(7.0, near.north.toDouble(), 1e-5)     // standoff banded up to 4
        val far = followCarrot(t, drone, 9f, cruise, leadS = 1f, speedScale = 1f)
        assertEquals(5.0, far.north.toDouble(), 1e-5)      // standoff banded down to 6
        assertEquals(4f, standoffBand(0f), 0f)
        assertEquals(6f, standoffBand(100f), 0f)
        assertEquals(5f, standoffBand(5f), 0f)
    }

    @Test fun degenerateCoincidentStationaryTargetIsTheCarrot() {
        val t = FollowTarget(0.0001f, 0f, -0.875f, 0f, 0f)
        val c = followCarrot(t, drone, 5f, cruise)
        assertEquals(0.0001, c.north.toDouble(), 1e-9)     // no division blowup, carrot = target
        assertEquals(-4.7, c.down.toDouble(), 1e-5)
    }
}
