package com.ryan.dronerelay.pilot.route


import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import kotlin.math.abs

class RoutePlanTest {
    private val a = Waypoint(40.0, -80.0, 5f, 1.0f, 0, WaypointType.NORMAL)
    private val b = Waypoint(40.001, -80.0, 8f, 0.5f, 5, WaypointType.HOVER)
    private val c = Waypoint(40.002, -80.001, 3f, 0.8f, 0, WaypointType.LANDING)

    @Test fun jsonRoundTripsLossless() {
        val p = RoutePlan("Field Lap ✓ ʘ", listOf(a, b, c))
        val r = RoutePlan.fromJson(p.toJson())
        assertEquals(p, r)   // doubles/floats survive JSON at full precision
    }

    @Test fun lengthNorthIsFlatEarthLikeGeo() {
        // 0.001 deg north = 111.32 m by Geo.northEast's own convention
        assertEquals(111.32, RoutePlan("two", listOf(a, b)).lengthM(), 0.5)
    }

    @Test fun estTimeUsesDestinationSpeedPlusHovers() {
        // leg a->b: 111.32 m at b.speedMps 0.5 = 222.64 s; hovers sum = 5 s
        assertEquals(222.64 + 5.0, RoutePlan("two", listOf(a, b)).estTimeS(), 1.0)
        assertEquals(5.0, RoutePlan("one", listOf(b)).estTimeS(), 0.001)   // single waypoint: hovers only
    }

    @Test fun clampKeepsWaypointsInEnvelope() {
        val wild = Waypoint(40.0, -80.0, 99f, 5f, 9999)
        val x = RouteLimits.clamp(wild)
        assertEquals(30f, x.heightM, 1e-6f); assertEquals(1.0f, x.speedMps, 1e-6f); assertEquals(120, x.hoverSec)
        val low = RouteLimits.clamp(Waypoint(40.0, -80.0, 0f, 0f, -3))
        assertEquals(1f, low.heightM, 1e-6f); assertEquals(0.3f, low.speedMps, 1e-6f); assertEquals(0, low.hoverSec)
    }

    @Test fun undoStackCapsAndPops() {
        val u = UndoStack<List<Waypoint>>(3)
        u.push(listOf(a)); u.push(listOf(b)); u.push(listOf(c)); u.push(listOf(a, b))   // 4 pushes > cap 3
        assertEquals(3, u.size)
        assertEquals(listOf(a, b), u.pop()); assertEquals(listOf(c), u.pop()); assertEquals(listOf(b), u.pop())
        assertNull(u.pop())
    }
}

class PlanStoreTest {
    @get:Rule val tmp = TemporaryFolder()
    private val plan = RoutePlan("Home Field", listOf(
        Waypoint(40.0, -80.0), Waypoint(40.001, -80.001, 6f, 0.8f, 3, WaypointType.LANDING)))

    @Test fun saveLoadNamesDelete() {
        val s = PlanStore(tmp.root)
        val f = s.save(plan)
        assertTrue(f.exists() && f.name == "Home_Field.json")   // spaces collapse to _ on disk
        assertEquals(plan, s.load("Home Field"))
        assertEquals(listOf("Home_Field"), s.names())
        assertTrue(s.delete("Home Field"))
        assertFalse(f.exists()); assertEquals(emptyList<String>(), s.names())
    }

    @Test fun unicodeNameIsSanitizedButStoredLossless() {
        val s = PlanStore(tmp.root)
        val p = RoutePlan("Zürich ✈ hop", listOf(Waypoint(40.0, -80.0)))
        val f = s.save(p)
        assertEquals("Z_rich_hop.json", f.name)                       // safe on disk ...
        assertEquals(listOf("Z_rich_hop"), s.names())
        assertEquals("Zürich ✈ hop", s.load("Z_rich_hop").name)       // ... original inside the JSON
    }

    @Test fun badNamesRejected() {
        val s = PlanStore(tmp.root)
        for (bad in listOf("", "   ", "..", "../evil", "a/b", "a\\b", "✈")) assertThrows(IllegalArgumentException::class.java) { s.save(RoutePlan(bad, listOf(Waypoint(40.0, -80.0)))) }
    }

    @Test fun loadMissingThrows() { assertThrows(IllegalArgumentException::class.java) { PlanStore(tmp.root).load("ghost") } }
}
