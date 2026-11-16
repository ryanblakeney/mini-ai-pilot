package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.DepthFrame
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

/** carrotAlong: walks the polyline ITSELF (start = route[0]), interpolates, clamps overshoot. */
class CarrotAlongTest {
    @Test fun straightRouteCarrotIsInterpolated() {
        val route = listOf(RoutePoint(0f, 0f, 0f), RoutePoint(10f, 0f, 0f))
        val c = carrotAlong(route, RoutePoint(0f, 0f, 0f), 5f)
        assertEquals(5f, c.north, 1e-4f)
        assertEquals(0f, c.east, 1e-4f)
    }

    @Test fun diagonalLegInterpolatesBothAxes() {
        val route = listOf(RoutePoint(0f, 0f, 0f), RoutePoint(3f, 4f, 0f))
        val c = carrotAlong(route, RoutePoint(0f, 0f, 0f), 2.5f)
        assertEquals(1.5f, c.north, 1e-4f)
        assertEquals(2f, c.east, 1e-4f)
    }

    @Test fun bentRouteWalksBothLegs() {
        val route = listOf(RoutePoint(0f, 0f, -1f), RoutePoint(10f, 0f, -1f), RoutePoint(10f, 10f, -1f))
        val c = carrotAlong(route, RoutePoint(0f, 0f, -1f), 15f)
        assertEquals(10f, c.north, 1e-4f)
        assertEquals(5f, c.east, 1e-4f)
    }

    @Test fun overshootClampsToRouteEnd() {
        val route = listOf(RoutePoint(0f, 0f, 0f), RoutePoint(10f, 0f, 0f), RoutePoint(10f, 10f, 0f))
        val c = carrotAlong(route, RoutePoint(0f, 0f, 0f), 25f)
        assertEquals(10f, c.north, 1e-4f)
        assertEquals(10f, c.east, 1e-4f)
    }

    @Test fun emptyRouteReturnsFrom() {
        val from = RoutePoint(1f, 2f, 3f)
        assertEquals(from, carrotAlong(emptyList(), from, 5f))
    }
}

/** The placeholder planner is exactly "point at the goal" — nothing more. */
class StraightLineRouteTest {
    @Test fun returnsExactlyTheGoalPoint() {
        val route = StraightLineRoute().route(FixtureGrids.freeRoom(), robotAt(0f, 0f, -1f), 6f, 3f, -1f, 0L)
        assertEquals(listOf(RoutePoint(6f, 3f, -1f)), route)
    }
}

/** The placeholder checker is deliberately the dumb SAFE behaviour: never safe, zero speed. */
class AlwaysBrakeBackupTest {
    @Test fun neverSafeEvenInAFreeRoom() {
        assertFalse(AlwaysBrakeBackup().backupSafe(FixtureGrids.freeRoom(), 0f, 0f, -1f, 0.1f, 0f, 0f, 0L))
    }

    @Test fun maxSpeedIsAlwaysZero() {
        assertEquals(0f, AlwaysBrakeBackup().maxSafeSpeed(FixtureGrids.freeRoom(), 0f, 0f, -1f, 0f, 0L), 0f)
    }
}

/** TestGrid: hand-painted three-state store, stored state wins, absent = UNKNOWN. */
class TestGridStateTest {
    @Test fun absentCellsAreUnknown() {
        assertEquals(CellState.UNKNOWN, TestGrid().query(1.1f, 2.2f, -1.1f, 0L))
    }

    @Test fun setMakesWholeCellThatState() {
        val g = TestGrid()
        g.set(1.05f, 2.05f, -1.05f, CellState.OCCUPIED)
        assertEquals(CellState.OCCUPIED, g.query(1.05f, 2.05f, -1.05f, 0L))
        assertEquals(CellState.OCCUPIED, g.query(1.24f, 2.10f, -1.24f, 0L))   // same cell corners
        assertEquals(CellState.UNKNOWN, g.query(1.25f, 2.05f, -1.05f, 0L))    // next cell north
    }

    @Test fun storedStateWinsOnOverwrite() {
        val g = TestGrid()
        g.set(0f, 0f, 0f, CellState.FREE)
        g.set(0.1f, 0.1f, 0.1f, CellState.OCCUPIED)
        assertEquals(CellState.OCCUPIED, g.query(0f, 0f, 0f, 0L))
        g.set(0.2f, 0.2f, 0.2f, CellState.UNKNOWN)
        assertEquals(CellState.UNKNOWN, g.query(0f, 0f, 0f, 0L))
    }

    @Test fun linePaintsEveryCellBetweenEndpoints() {
        val g = TestGrid()
        g.line(RoutePoint(0.125f, 0f, -1f), RoutePoint(1.875f, 0f, -1f), CellState.FREE)
        var n = 0.125f
        while (n <= 1.9f) {
            assertEquals("cell at n=$n", CellState.FREE, g.query(n, 0f, -1f, 0L))
            n += 0.25f
        }
        assertEquals(CellState.UNKNOWN, g.query(2.125f, 0f, -1f, 0L))
        assertEquals(CellState.UNKNOWN, g.query(1.125f, 1f, -1f, 0L))
    }

    @Test fun updateCellMapsSignToState() {
        val g = TestGrid()
        val key = g.keyOf(1.1f, 1.1f, -1.1f)
        g.updateCell(key, 0.85f, 0L)
        assertEquals(CellState.OCCUPIED, g.query(1.1f, 1.1f, -1.1f, 0L))
        g.updateCell(key, -0.4f, 0L)
        assertEquals(CellState.FREE, g.queryCell(key, 0L))
    }

    @Test fun updateIsANoOp() {
        val g = TestGrid()
        g.update(robotPose(), DepthFrame(0L, 2, 2, 1f, 1f, 1f, 1f, FloatArray(4) { 5f }))
        assertEquals(CellState.UNKNOWN, g.query(0f, 0f, 0f, 0L))
    }

    @Test fun pruneIsZeroAndOccupiedCountTracksOccupiedOnly() {
        val g = TestGrid()
        g.set(0f, 0f, 0f, CellState.OCCUPIED)
        g.set(1f, 0f, 0f, CellState.OCCUPIED)
        g.set(2f, 0f, 0f, CellState.FREE)
        assertEquals(0, g.prune(robotPose()))
        assertEquals(2, g.occupiedCount(0L))
    }

    @Test fun toPlyWritesAnAsciiPlyFile() {
        val g = TestGrid()
        g.set(0f, 0f, 0f, CellState.OCCUPIED)
        g.set(1f, 1f, 1f, CellState.FREE)
        val f = File.createTempFile("testgrid", ".ply")
        try {
            g.toPly(f.absolutePath, 0L)
            val text = f.readText()
            assertTrue(text.startsWith("ply"))
            assertTrue(text.contains("element vertex 1"))
            assertNotEquals("", text)
        } finally {
            f.delete()
        }
    }

    private fun robotPose() = com.ryan.dronerelay.pilot.map.GridPose(0L, 0f, 0f, -1f, 0f, 0f)
}

/** PlanConfig carries the locked constants — a small tripwire so renames get caught. */
class PlanConfigDefaultsTest {
    @Test fun lockedDefaultsMatchTheDecisionsDoc() {
        val c = PlanConfig()
        assertEquals(0.25f, c.cell, 0f)
        assertEquals(0.30f, c.droneRadius, 0f)
        assertEquals(0.20f, c.inflationMargin, 0f)
        assertEquals(0.50f, c.pathMargin, 0f)
        assertEquals(2.0f, c.brakeAccel, 0f)
        assertEquals(0.4f, c.latencyS, 0f)
        assertEquals(5.0f, c.carrotM, 0f)
        assertEquals(0.5f, c.commitSliceS, 0f)
        assertEquals(4.0f, c.horizonS, 0f)
        assertEquals(0.1f, c.dtS, 0f)
        assertEquals(1.5f, c.speedCap, 0f)
        assertEquals(1.0f, c.arriveGateM, 0f)
        assertEquals(135, c.fwdSpeeds.size * c.rightSpeeds.size * c.downRates.size * c.yawRates.size)
    }
}
