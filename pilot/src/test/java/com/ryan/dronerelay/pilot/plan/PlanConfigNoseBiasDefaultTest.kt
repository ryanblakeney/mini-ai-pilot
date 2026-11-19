package com.ryan.dronerelay.pilot.plan

import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * FOL-1b frozen wall (same contract style as the FOL-1 follow fields): the new wNoseBias field
 * MUST default to 0f so PlanConfig() construction sites and data-class equality are untouched
 * and the PilotPlanner call site skips the nose term entirely (the frozen PLAN-3Da wall sees
 * none of it). Pinning every FOL follow default here too, mirroring the FOL1 design contract.
 */
class PlanConfigNoseBiasDefaultTest {

    @Test fun wNoseBiasDefaultsZeroKeepsConfigEquality() {
        val cfg = PlanConfig()
        assertEquals(0f, cfg.wNoseBias, 0f)
        assertEquals(PlanConfig(), cfg)                       // data-class equality unchanged
        assertEquals(cfg, cfg.copy(wNoseBias = 0f))           // explicit 0 copy == default
        assertEquals(0.5f, cfg.copy(wNoseBias = 0.5f).wNoseBias, 0f)   // opt-in only via copy
    }

    @Test fun folFollowDefaultsAreFrozen() {
        val cfg = PlanConfig()
        assertEquals(0f, cfg.wVisibility, 0f)
        assertEquals(67f, cfg.hfovDeg, 0f)
        assertEquals(-15f, cfg.camPitchDeg, 0f)
        assertEquals(6.5f, cfg.followLosRangeM, 0f)
        assertEquals(5f, cfg.followStandoffM, 0f)
        assertEquals(0.6f, cfg.followSpeedScale, 0f)
        assertEquals(0f, cfg.wNoseBias, 0f)
    }
}
