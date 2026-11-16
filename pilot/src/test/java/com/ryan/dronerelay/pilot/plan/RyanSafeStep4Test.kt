package com.ryan.dronerelay.pilot.plan

import com.ryan.dronerelay.pilot.map.CellState
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.random.Random

/**
 * RYAN-SAFE step 4 — the contract, hammered: over 1000 seeded random obstacle fields,
 * EVERY time backupSafe says true, every cell whose centre is within 0.3 m of the straight
 * braking line (length v*0.4 + v^2/(2*2.0), sampled every <= 0.1 m) must really be FREE.
 * If it says false, that is allowed to be conservative — false alarms are cheap here.
 * Red until backupSafe() stops TODO-ing: work SAFE_GUIDE.md step 4.
 */
class RyanSafeStep4Test {
    @Test fun wheneverSafeTheWholeSweptBrakingLineIsFree() {
        val checker = RyanSafeCheck()
        var safeCases = 0
        var unsafeCases = 0
        for (seed in 0 until 1000) {
            val rnd = Random(seed)
            val grid = FixtureGrids.freeRoom()
            repeat(60) {
                grid.set(-6f + rnd.nextInt(48) * 0.25f, -6f + rnd.nextInt(48) * 0.25f, -1f, CellState.OCCUPIED)
            }
            val cn = -6f + rnd.nextInt(48) * 0.25f + 0.125f
            val ce = -6f + rnd.nextInt(48) * 0.25f + 0.125f
            val heading = rnd.nextFloat() * 360f
            val speed = 0.2f + rnd.nextFloat() * 1.3f
            val (velN, velE) = headingVel(speed, heading)
            val safe = checker.backupSafe(grid, cn, ce, -1f, velN, velE, 0f, seed.toLong())
            if (safe) {
                safeCases++
                val violation = brakingContractViolation(grid, cn, ce, velN, velE)
                assertNull("seed $seed: backupSafe(true) but $violation", violation)
            } else {
                unsafeCases++
            }
        }
        assertTrue("sanity: need both outcomes, got safe=$safeCases unsafe=$unsafeCases", safeCases > 50 && unsafeCases > 50)
    }
}
