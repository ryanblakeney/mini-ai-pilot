package com.ryan.dronerelay.pilot.plan

import org.junit.Assert.assertTrue
import org.junit.Test

/** Asserted perf bar: >= 200 replan cycles on the corridor fixture, mean <= 30 ms/cycle. */
class PerfTest {
    @Test fun replanCyclesFitTheThirtyMillisecondBar() {
        val g = FixtureGrids.corridor()
        var t = 0L
        val p = PilotPlanner(g, PlanConfig(), StraightLineRoute(), AllClearBackup()) { t }
        val s = robotAt(-3f, 0f, -1f)

        repeat(50) { p.planDetailed(s, 5f, 0f, -1f, t); t += 100L }   // warmup (JIT + library build)

        val n = 200
        val t0 = System.nanoTime()
        repeat(n) { p.planDetailed(s, 5f, 0f, -1f, t); t += 100L }
        val meanMs = (System.nanoTime() - t0) / 1_000_000.0 / n
        println("PerfTest: mean replan = %.3f ms over $n cycles".format(meanMs))
        assertTrue("mean replan ${"%.2f".format(meanMs)} ms exceeds the 30 ms bar", meanMs <= 30.0)
    }
}
