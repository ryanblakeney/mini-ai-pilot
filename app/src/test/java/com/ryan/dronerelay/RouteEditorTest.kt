package com.ryan.dronerelay

import org.junit.Assert.*
import org.junit.Test

/** The pure part of the NAV1 C editor: undo snapshots + the RouteLimits clamps the +/- buttons walk. */
class RouteEditorTest {
    private val base = listOf(Waypoint(40.0, -80.0, 5f), Waypoint(40.0002, -80.0002, 8f, 0.7f, 10))

    @Test fun addedInheritsHeightAndSpeedFromPreviousPoint() {
        // 0.13.22-field (Ryan): new points adopt the PREVIOUS waypoint's height/speed.
        val out = RouteEditor.added(base, 40.1, -80.1)!!
        assertEquals(3, out.size)
        val w = out.last()
        assertEquals(40.1, w.lat, 1e-9); assertEquals(-80.1, w.lon, 1e-9)
        assertEquals(8.0, w.heightM.toDouble(), 1e-6)          // previous point's 8 m
        assertEquals(0.7, w.speedMps.toDouble(), 1e-6)          // previous point's 0.7 m/s
        assertEquals(WaypointType.NORMAL, w.type)
    }

    @Test fun addedOnEmptyRouteUsesCalmDefaults() {
        val w = RouteEditor.added(emptyList(), 40.1, -80.1)!!.last()
        assertEquals(RouteLimits.HEIGHT_DEFAULT.toDouble(), w.heightM.toDouble(), 1e-6)
        assertEquals(RouteEditor.NEW_WP_SPEED.toDouble(), w.speedMps.toDouble(), 1e-6)
    }

    @Test fun addedRespectsMaxWaypoints() {
        val many = List(RouteLimits.MAX_WAYPOINTS) { Waypoint(40.0, -80.0) }
        assertNull(RouteEditor.added(many, 40.1, -80.1))
    }

    @Test fun heightStepsClampToEnvelope() {
        assertEquals(9.0, RouteEditor.heightStep(base, 1, 1)[1].heightM.toDouble(), 1e-6)      // 8 -> 9
        assertEquals(7.0, RouteEditor.heightStep(base, 1, -1)[1].heightM.toDouble(), 1e-6)     // 8 -> 7
        assertEquals(RouteLimits.HEIGHT_MAX.toDouble(), RouteEditor.heightStep(base, 1, 100)[1].heightM.toDouble(), 1e-6)  // -> 30
        assertEquals(RouteLimits.HEIGHT_MIN.toDouble(), RouteEditor.heightStep(base, 1, -100)[1].heightM.toDouble(), 1e-6) // -> 1
    }

    @Test fun speedStepsClampAndRound() {
        assertEquals(0.8, RouteEditor.speedStep(base, 1, 1)[1].speedMps.toDouble(), 1e-4)     // 0.7 +0.1
        assertEquals(0.6, RouteEditor.speedStep(base, 1, -1)[1].speedMps.toDouble(), 1e-4)
        assertEquals(RouteLimits.SPEED_MAX.toDouble(), RouteEditor.speedStep(base, 1, 5)[1].speedMps.toDouble(), 1e-4)     // -> 1.0
        assertEquals(RouteLimits.SPEED_MIN.toDouble(), RouteEditor.speedStep(base, 1, -50)[1].speedMps.toDouble(), 1e-4)   // -> 0.3
    }

    @Test fun hoverStepsClamp() {
        assertEquals(15, RouteEditor.hoverStep(base, 1, 5)[1].hoverSec)
        assertEquals(5, RouteEditor.hoverStep(base, 1, -5)[1].hoverSec)
        assertEquals(0, RouteEditor.hoverStep(base, 1, -100)[1].hoverSec)
        assertEquals(RouteLimits.HOVER_MAX, RouteEditor.hoverStep(base, 1, 1000)[1].hoverSec)
    }

    @Test fun typeCyclesNormalHoverLanding() {
        val a = RouteEditor.cycledType(base, 0)
        assertEquals(WaypointType.HOVER, a[0].type)
        assertEquals(WaypointType.LANDING, RouteEditor.cycledType(a, 0)[0].type)
        assertEquals(WaypointType.NORMAL, RouteEditor.cycledType(RouteEditor.cycledType(a, 0), 0)[0].type)
        assertEquals(5.0, a[0].heightM.toDouble(), 1e-6)   // cycle touches type only
    }

    @Test fun removesAndMovesOnlyTheTarget() {
        assertEquals(listOf(base[0]), RouteEditor.removed(base, 1))
        assertEquals(base, RouteEditor.removed(base, 7))                       // out of range = no-op
        val m = RouteEditor.moved(base, 0, 41.0, -81.0)
        assertEquals(41.0, m[0].lat, 1e-9); assertEquals(-81.0, m[0].lon, 1e-9)
        assertEquals(base[1], m[1])
        assertEquals(base[0].heightM.toDouble(), m[0].heightM.toDouble(), 1e-6)
    }

    @Test fun undoStackSnapshotsTheOldList() {
        val undo = UndoStack<List<Waypoint>>()
        undo.push(base)
        val edited = RouteEditor.heightStep(base, 0, -3)
        assertNotEquals(base, edited)
        assertEquals(base, undo.pop())          // pop restores exactly what the edit replaced
        assertNull(undo.pop())
    }

    @Test fun timeLabelFormats() {
        assertEquals("0 ft ~ 0:00", RouteEditor.timeLabel(null))
        assertEquals("0 ft ~ 0:00", RouteEditor.timeLabel(RoutePlan("e", emptyList())))
        assertEquals("0 ft ~ 0:05", RouteEditor.timeLabel(RoutePlan("h", listOf(Waypoint(40.0, -80.0, hoverSec = 5)))))
        val twoSec = RoutePlan("t", listOf(Waypoint(40.0, -80.0), Waypoint(40.0, -80.0)))
        assertTrue(RouteEditor.timeLabel(twoSec).endsWith(" ft ~ 0:00"))
    }
}
