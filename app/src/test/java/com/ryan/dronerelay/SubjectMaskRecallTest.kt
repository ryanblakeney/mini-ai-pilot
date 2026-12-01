package com.ryan.dronerelay

import com.ryan.dronerelay.SubjectMaskScenes.Cylinder
import com.ryan.dronerelay.SubjectMaskScenes.cylVisibleOnGrid
import com.ryan.dronerelay.SubjectMaskScenes.run
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.atan2
import kotlin.math.hypot

/**
 * ENV-2-R2 RECALL: the subject mask must not blanket-remove the scene. A 0.25 m trunk stands BEHIND
 * (depth inside the estimate's [0.6r-0.3, 1.4r+0.5] window) and BESIDE the person in the same frame;
 * its points must still reach OccMap and ray_clear toward the trunk must report the true trunk distance
 * within +-0.6 m — with the mask ON.
 *
 * Fixture: person true 4.3 m (own pixels carry the drifted 3.3 m), estimate rw 3.3 (mask u box covers
 * +-0.8 m at 3.3 m -> about +-75 px), trunk axis at east 1.45 m (about u 300..347 — outside the box)
 * with near surface 4.65 m: INSIDE the depth window, so only the box geometry saves it. Grid sampling
 * of the trunk (stride 16, lower 2/3 rows) is asserted independently, so a "survived" point is a real
 * pipeline hit, not a sampling fluke.
 */
class SubjectMaskRecallTest {

    private val trunk = Cylinder(northM = 4.9, eastM = 1.45, radiusM = 0.25, upLoM = 0.5, upHiM = 2.0)

    @Test
    fun trunkBehindAndBesidePersonSurvivesTheMask() {
        assertTrue("fixture: trunk must actually be visible to the sampled grid", cylVisibleOnGrid(trunk))
        val r = run(nFrames = 1, mask = true, rStart = 4.3, rStep = 0.0, extra = listOf(trunk))
        assertTrue("mask must still fire (person pixels zeroed)", r.maskedPerFrame[0] > 0)
        // >= 1 point within 0.6 m of the trunk axis (3D, ignoring height outside its span)
        val nearAxis = r.points.filter {
            val u = it.upM.toDouble()
            val up = when { u < trunk.upLoM -> trunk.upLoM - u
                           u > trunk.upHiM -> u - trunk.upHiM
                           else -> 0.0 }
            hypot(hypot(it.northM.toDouble() - trunk.northM, it.eastM.toDouble() - trunk.eastM), up) < 0.6
        }
        assertTrue("trunk points must reach OccMap with the mask ON, got ${r.points.size} pts: ${r.points.take(8)}",
            nearAxis.isNotEmpty())
        // ray_clear toward the trunk == true trunk distance +-0.6 m (true surface range: |(4.9,1.45)| - 0.25 ~ 4.86 m)
        val bearing = atan2(trunk.eastM, trunk.northM)
        val clear = r.occ.rayClear(0f, 0f, bearing)
        assertTrue("rayClear $clear within +-0.6 of true trunk distance 4.65", clear in 4.05..5.25)
    }
}
