package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import kotlin.math.floor

/**
 * Fixture builders (PLAN3DA_DECISIONS: each room ~60x60x20 cells of 0.25 m).
 * Convention reminder: z = DOWN positive, so the floor is down=0..0.25 and altitudes are
 * NEGATIVE down. Shared geometry:
 *   flight band  down in [-1.5, -0.5)  (4 cells, drone centre ~ -1 m = 1 m altitude)
 *   wall height  down in [-3.0, 0.25)  (floor included, blocks over/under any test path)
 *   room         north/east in [-7.5, 7.5)  (60 x 60 cells)
 */
object FixtureGrids {
    const val BAND_N0 = -1.5f
    const val BAND_N1 = -0.5f
    const val WALL_D0 = -3.0f
    const val WALL_D1 = 0.25f
    const val ROOM = 7.5f

    /** Paint FREE: floor slab + flight band across the whole room (walls added on top by callers). */
    private fun base(g: TestGrid): TestGrid {
        g.box(-ROOM, ROOM, -ROOM, ROOM, 0f, 0.25f, CellState.FREE)
        g.box(-ROOM, ROOM, -ROOM, ROOM, BAND_N0, BAND_N1, CellState.FREE)
        return g
    }

    /** Free room: floor + flight band known-free everywhere, rest UNKNOWN. */
    fun freeRoom(): TestGrid = base(TestGrid())

    /**
     * Wall-with-gap: free room crossed by a wall at north [4.0, 4.25) spanning east -5..5,
     * gap at east [1.0, 2.5) (decision doc orientation: wall across the NORTH axis).
     * Natural run: start (0, 0) -> goal (6, 1.75) threads the gap.
     */
    fun wallWithGap(): TestGrid {
        val g = base(TestGrid())
        g.box(4.0f, 4.25f, -5.0f, 5.0f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        g.box(4.0f, 4.25f, 1.0f, 2.5f, WALL_D0, WALL_D1, CellState.FREE)   // gap (stored wins)
        return g
    }

    /** Straight corridor along north: free floor strip + free band east [-1, 1), walls both sides. */
    fun corridor(): TestGrid {
        val g = TestGrid()
        g.box(-6f, 6f, -1f, 1f, 0f, 0.25f, CellState.FREE)
        g.box(-6f, 6f, -1f, 1f, BAND_N0, BAND_N1, CellState.FREE)
        g.box(-6f, 6f, -1.5f, -1f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        g.box(-6f, 6f, 1f, 1.5f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        return g
    }

    /**
     * Dead end: east-west corridor (free band n [-1,1), occluders n [-1.5,-1) and [1,1.5),
     * end caps at east +-6) with a stub going NORTH at east [3,5): free floor/band n [1,4),
     * end wall at n [4,4.25), side occluders e [2,3) and [5,6). A* start sits at the stub end
     * (3.5, 4) with the goal at (-3, -4): straight greed walks into the stub's end wall.
     */
    fun deadEnd(): TestGrid {
        val g = TestGrid()
        // corridor floor + band
        g.box(-6f, 6f, -1f, 1f, 0f, 0.25f, CellState.FREE)
        g.box(-6f, 6f, -1f, 1f, BAND_N0, BAND_N1, CellState.FREE)
        // corridor walls
        g.box(-6f, 6f, -1.5f, -1f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        g.box(-6f, 6f, 1f, 1.5f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        g.box(-1.5f, 1.5f, -6.5f, -6f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        g.box(-1.5f, 1.5f, 6f, 6.5f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        // stub floor + band
        g.box(1f, 4f, 3f, 5f, 0f, 0.25f, CellState.FREE)
        g.box(1f, 4f, 3f, 5f, BAND_N0, BAND_N1, CellState.FREE)
        // stub walls: end wall + sides
        g.box(4f, 4.25f, 2f, 6f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        g.box(1f, 4f, 2f, 3f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        g.box(1f, 4f, 5f, 6f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        return g
    }

    /**
     * Fog block: free room with an UNKNOWN volume 2 m thick at north [3, 5) across the full
     * east width (the free paint is punched back out — stored state wins), and OCCUPIED caps
     * at both fog edges so no known-free way around exists — every route to north >= 6 must
     * cross UNKNOWN. Run (0,0) -> (6.5, 0).
     */
    fun fogBlock(): TestGrid {
        val g = base(TestGrid())
        g.box(3f, 5f, -ROOM, ROOM, -1.5f, 0.25f, CellState.UNKNOWN)   // punch the fog volume out
        g.box(3f, 5f, -ROOM, -7f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        g.box(3f, 5f, 7f, ROOM, WALL_D0, WALL_D1, CellState.OCCUPIED)
        return g
    }

    /**
     * Fog lane (equal-length known-free preferred): free room with a full-height UNKNOWN wall
     * 2 m thick at north [3, 5) covering east [-7.5, 0); the lane at east >= 0 stays known-free.
     * Run (0,0) -> (6,0): straight THROUGH the fog and around via the free lane cost the same
     * length, so a planner that prices UNKNOWN at ~3x must pick the known-free lane.
     */
    fun fogLane(): TestGrid {
        val g = base(TestGrid())
        // punch UNKNOWN out of the previously-free fog volume (stored state wins)
        g.box(3f, 5f, -ROOM, 0f, -1.5f, 0.25f, CellState.UNKNOWN)
        return g
    }

    /**
     * Wall-front stall repro (live seed 5000, /tmp/plan3d_exp1): free room with an OCC wall
     * strip 1.0 m ahead at north [1.0, 1.25) spanning east [-3.0, 3.0); the goal (6.0, 1.0)
     * lies BEHIND the wall, 2 m inside its east edge — the only way is to sidestep east past
     * east ~3.5 m, then forward. Pose (0, 0, -1) yaw 0.
     */
    fun wallFront(): TestGrid {
        val g = base(TestGrid())
        g.box(1.0f, 1.25f, -3.0f, 3.0f, WALL_D0, WALL_D1, CellState.OCCUPIED)
        return g
    }

    /**
     * Fog-drift repro (live seeds 5001/5002/5004): an 8 x 8 m field (north [-1, 7), east
     * [-4, 4)) scattered with 1 m x 1 m OCC pillars in the flight band, everything else
     * UNKNOWN fog (nothing painted free except a 1.5 m disc around the start pose — the map
     * the camera would have after a couple of LOOK frames). Run (0, 0) -> (10, 0) due north;
     * a straight free corridor along e=0 exists between the pillars.
     */
    fun fogPoleField(): TestGrid {
        val g = TestGrid()
        // initial known-free disc around the start pose (r = 1.5 m), floor slab under the field
        var i = -6
        while (i <= 6) {
            var j = -16
            while (j <= 16) {
                val n = i * 0.25f + 0.125f
                val e = j * 0.25f + 0.125f
                if (n * n + e * e <= 1.5f * 1.5f) {
                    g.set(n, e, -1f, CellState.FREE)
                    g.set(n, e, 0.125f, CellState.FREE)
                }
                j++
            }
            i++
        }
        // scattered pillars inside the fog (painted OCC in the flight band + floor)
        val poles = listOf(
            floatArrayOf(1.5f, -2.5f), floatArrayOf(1.5f, 2.0f), floatArrayOf(3.0f, -1.5f),
            floatArrayOf(3.0f, 3.0f), floatArrayOf(3.5f, -3.5f), floatArrayOf(4.5f, 1.5f),
            floatArrayOf(5.0f, -2.5f), floatArrayOf(6.0f, 3.0f), floatArrayOf(6.5f, 0.5f),
        )
        for (pn in poles) g.box(pn[0], pn[0] + 1f, pn[1], pn[1] + 1f, -1.5f, 0.25f, CellState.OCCUPIED)
        return g
    }

    /**
     * Perf fixture: 100 x 100 m mostly-free field (north/east [-50, 50), flight band + floor),
     * plus sparse 2 m x 2 m pillars every 12 m, floor + flight band fully painted known-free
     * (~330k stored cells). Run corner to corner, (-45, -45) -> (45, 45).
     */
    fun perfField100(): TestGrid {
        val g = TestGrid()
        g.box(-50f, 50f, -50f, 50f, 0f, 0.25f, CellState.FREE)
        g.box(-50f, 50f, -50f, 50f, BAND_N0, BAND_N1, CellState.FREE)
        var n = -48f
        while (n < 48f) {
            var e = -48f
            while (e < 48f) {
                if (floor((n + 48f) / 12f).toInt() % 2 == floor((e + 48f) / 12f).toInt() % 2) {
                    g.box(n, n + 2f, e, e + 2f, WALL_D0, WALL_D1, CellState.OCCUPIED)
                }
                e += 12f
            }
            n += 12f
        }
        return g
    }
}
