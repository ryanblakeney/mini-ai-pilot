package com.ryan.dronerelay.pilot.plan

import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * followCarrotHysteresis (FOL-1b, seed-5014 oscillation class): anchor / hold / release+re-anchor
 * transitions of the issued carrot, pinned numerically.
 */
class FollowCarrotHysteresisTest {

    private val a = RoutePoint(0f, 0f, -4.7f)

    @Test fun firstTickAnchorsImmediately() {
        val b = RoutePoint(2f, 0f, -4.7f)
        val (issued, frozen) = followCarrotHysteresis(null, b, 1f)
        assertEquals(b, issued)
        assertEquals(b, frozen)
    }

    @Test fun holdsFrozenWhileTargetSlowEvenIfCarrotFar() {
        val b = RoutePoint(3f, 0f, -4.7f)                    // 3 m away — far
        val (issued, frozen) = followCarrotHysteresis(a, b, 0.1f)   // below the 0.15 stall speed
        assertEquals(a, issued)
        assertEquals(a, frozen)
    }

    @Test fun holdsFrozenWhileCarrotCloseEvenIfTargetFast() {
        val b = RoutePoint(1f, 0f, -4.7f)                    // 1 m < 1.5 m release
        val (issued, frozen) = followCarrotHysteresis(a, b, 1.5f)   // fast
        assertEquals(a, issued)
        assertEquals(a, frozen)
    }

    @Test fun releasesAndReanchorsWhenFastAndFar() {
        val b = RoutePoint(2f, 0f, -4.7f)                    // 2 m >= 1.5 m release
        val (issued, frozen) = followCarrotHysteresis(a, b, 0.5f)   // >= 0.15 stall speed
        assertEquals(b, issued)
        assertEquals(b, frozen)                              // frozen UPDATES to the new anchor
    }

    @Test fun boundaryInclusiveOnBothConditions() {
        val edge = RoutePoint(1.5f, 0f, -4.7f)               // exactly releaseM
        assertEquals(edge, followCarrotHysteresis(a, edge, 0.15f).first)   // speed == stall -> release
        assertEquals(a, followCarrotHysteresis(a, edge, 0.149f).first)     // just under -> hold
    }

    @Test fun reAnchorChainHoldsTheNewFrozen() {
        val b = RoutePoint(2f, 0f, -4.7f)
        val (_, frozen1) = followCarrotHysteresis(a, b, 0.5f)          // release: frozen = b
        val c = RoutePoint(2.4f, 0f, -4.7f)                             // only 0.4 m from b
        val (issued2, frozen2) = followCarrotHysteresis(frozen1, c, 1f) // far from a, NEAR b -> hold b
        assertEquals(b, issued2)
        assertEquals(b, frozen2)
    }
}
