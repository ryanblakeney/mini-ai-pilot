package com.ryan.dronerelay.pilot.plan

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** Each scoring term in isolation (locked semantics from PLAN3DA_DECISIONS). */
class ScoringTest {
    private val free = FixtureGrids.freeRoom()
    private val corridor = FixtureGrids.corridor()

    @Test fun progressHigherForCloserToCarrot() {
        val from = RoutePoint(0f, 0f, -1f)
        val carrot = RoutePoint(10f, 0f, -1f)
        val far = listOf(from, RoutePoint(3f, 0f, -1f))
        val close = listOf(from, RoutePoint(6f, 0f, -1f))
        val pFar = progress(far, from, carrot)
        val pClose = progress(close, from, carrot)
        assertTrue("close ($pClose) must beat far ($pFar)", pClose > pFar)
        assertTrue("closing is positive", pClose > 0f)
        assertTrue("backing off is negative", progress(listOf(from, RoutePoint(-2f, 0f, -1f)), from, carrot) < 0f)
    }

    @Test fun clearanceLowerNextToWallThanCentred() {
        val centred = listOf(RoutePoint(0f, 0f, -1f), RoutePoint(1f, 0f, -1f))       // corridor middle
        val beside = listOf(RoutePoint(0f, 0.75f, -1f), RoutePoint(1f, 0.75f, -1f))  // hugging east wall
        val cCentred = clearance(corridor, centred, 0f, 0L)
        val cBeside = clearance(corridor, beside, 0f, 0L)
        assertEquals("centred corridor: every side probe FREE", 1f, cCentred, 1e-4f)
        assertTrue("beside-wall ($cBeside) must score below centred ($cCentred)", cBeside < cCentred)
    }

    @Test fun lookWhereYouFlyPenalisesSlidingIntoNotFree() {
        val sideSpec = PrimitiveSpec(0.8f, 0.4f, 0f, 0f)   // slides body-right
        val centred = lookWhereYouFly(sideSpec, corridor, RoutePoint(0f, 0f, -1f), 0f, 0L)
        val hugging = lookWhereYouFly(sideSpec, corridor, RoutePoint(0f, 0.75f, -1f), 0f, 0L)
        assertEquals("right probe lands FREE when centred", 1f, centred, 0f)
        assertEquals("right probe lands on the OCCUPIED wall when hugging", 0f, hugging, 0f)
        // no lateral/back body motion -> never penalised, even next to a wall
        assertEquals(1f, lookWhereYouFly(PrimitiveSpec(0.8f, 0f, 0f, 0f), corridor, RoutePoint(0f, 0.75f, -1f), 0f, 0L), 0f)
    }

    @Test fun smoothnessHighestForIdenticalSpec() {
        val a = PrimitiveSpec(1.2f, 0f, 0f, 0f)
        val b = PrimitiveSpec(0f, 0.4f, 0.4f, 15f)
        assertEquals(1f, smoothness(a, a), 1e-6f)
        assertEquals("no previous choice is neutral-best", 1f, smoothness(a, null), 0f)
        val ab = smoothness(a, b)
        assertTrue("identical (${smoothness(a, a)}) must beat different ($ab)", ab < smoothness(a, a))
    }

    @Test fun informationAndVisibilityHooksReturnZero() {
        val pose = RoutePoint(0f, 0f, -1f)
        val goal = RoutePoint(5f, 5f, -1f)
        assertEquals(0.0f, information(free, pose, 0f, goal, 0L), 0f)
        assertEquals(0.0f, visibility(free, pose, 0f, goal, 0L), 0f)
    }
}
