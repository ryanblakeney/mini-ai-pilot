package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

class MapHitTest {
    private val pts = listOf(MapHit.P(100f, 100f), MapHit.P(300f, 100f), MapHit.P(300f, 300f))

    @Test fun aWaypointIsGrabbedFromWellOutsideItsDrawnCircle() {
        assertEquals(0, MapHit.nearest(pts, 100f, 100f, 34f))
        assertEquals(0, MapHit.nearest(pts, 100f + 30f, 100f, 34f))       // 30 px off centre, drawn radius is 16: still a hit
        assertEquals(-1, MapHit.nearest(pts, 100f + 40f, 100f, 34f))
        assertTrue("68 dp target >= the 48 dp minimum", MapHit.WP_GRAB_DP * 2 >= 48f)
        assertTrue(MapHit.WP_GRAB_DP > MapHit.WP_DRAW_DP / 2f * 2f)      // bigger than the drawing
    }

    @Test fun twoCloseWaypointsPickTheNearerOne() {
        val two = listOf(MapHit.P(100f, 100f), MapHit.P(130f, 100f))
        assertEquals(1, MapHit.nearest(two, 124f, 100f, 34f))
        assertEquals(0, MapHit.nearest(two, 108f, 100f, 34f))
    }

    @Test fun midpointHandlesAppearOnlyOnLongEnoughSegments() {
        val m = MapHit.midpoints(pts, 76f)
        assertEquals(2, m.size)
        assertEquals(0, m[0].first); assertEquals(200f, m[0].second.x, 1e-3f); assertEquals(100f, m[0].second.y, 1e-3f)
        assertEquals(1, m[1].first); assertEquals(300f, m[1].second.x, 1e-3f); assertEquals(200f, m[1].second.y, 1e-3f)
        assertTrue(MapHit.midpoints(listOf(MapHit.P(0f, 0f), MapHit.P(50f, 0f)), 76f).isEmpty())
    }

    @Test fun aTapNearTheRouteLineFindsTheSegmentAndTheNearestPointOnIt() {
        val h = MapHit.nearestOnSegments(pts, 250f, 112f, 22f)!!
        assertEquals(0, h.segment); assertEquals(250f, h.x, 1e-3f); assertEquals(100f, h.y, 1e-3f); assertEquals(12f, h.dist, 1e-3f)
        assertEquals(0.75f, h.t, 1e-4f)
        assertNull(MapHit.nearestOnSegments(pts, 250f, 140f, 22f))        // 40 px away: empty map
        val past = MapHit.nearestOnSegments(pts, 60f, 100f, 50f)!!         // beyond the first end: clamps to the waypoint
        assertEquals(0f, past.t, 1e-6f); assertEquals(100f, past.x, 1e-3f)
    }

    @Test fun thePinLiftsSmoothlyAndNeverPastTheLimit() {
        assertEquals(0f, MapHit.lift(0f, 56f), 0f)
        assertEquals(16f, MapHit.lift(10f, 56f), 1e-4f)
        assertEquals(56f, MapHit.lift(100f, 56f), 0f)
    }

    @Test fun edgePanIsZeroInTheMiddleAndFullAtTheEdge() {
        assertEquals(0f, MapHit.edgePan(400f, 800f, 40f), 0f)
        assertEquals(1f, MapHit.edgePan(800f, 800f, 40f), 1e-4f)
        assertEquals(-1f, MapHit.edgePan(0f, 800f, 40f), 1e-4f)
        assertEquals(0.5f, MapHit.edgePan(780f, 800f, 40f), 1e-4f)
        assertEquals(-0.5f, MapHit.edgePan(45f, 800f, 40f, topBand = 90f), 1e-4f)   // the top band is wider: the remote covers the top edge
    }

    @Test fun insertingBetweenTwoWaypointsAveragesTheirHeightAndSpeed() {
        val a = Waypoint(30.0, -90.0, 4f, 0.5f); val b = Waypoint(30.001, -90.0, 10f, 1.0f)
        val r = RouteEditor.inserted(listOf(a, b), 0, 30.0005, -90.0)!!
        assertEquals(3, r.size)
        assertEquals(30.0005, r[1].lat, 1e-9); assertEquals(7f, r[1].heightM, 1e-4f); assertEquals(0.75f, r[1].speedMps, 1e-4f)
        assertEquals(a, r[0]); assertEquals(b, r[2])
        assertNull(RouteEditor.inserted(listOf(a, b), 1, 0.0, 0.0))        // no segment after the last waypoint
        val full = List(RouteLimits.MAX_WAYPOINTS) { a }
        assertNull(RouteEditor.inserted(full, 0, 0.0, 0.0))
    }
}
