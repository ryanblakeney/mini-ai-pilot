package com.ryan.dronerelay

import kotlin.math.abs

/**
 * 3D local detour & parallax-probe assistant for `FollowV2Behavior` when straight-ahead clearance
 * is blocked by a tree limb, bush, or house corner.
 *
 * Pure Kotlin, JVM-unit-tested:
 *  1. Only activates when the target is far enough to follow (`rangeM > 4.2 m`), forward clearance
 *     is tight (`fwdClear < 2.2 m`), and the policy itself stalled (`rawFwd < 0.15 m/s`).
 *  2. Checks 3D vertical corridors in [RollingVoxelMap]:
 *     - **Duck under** a limb (`zAgl - 0.55 m >= MIN_DUCK_ALT`) if lower clearance is markedly better.
 *     - **Climb over** a bush (`zAgl + 0.55 m <= MAX_CLIMB_ALT`) if upper clearance is markedly better.
 *  3. Checks curved **lateral corridors** (`±35°, ±65°`) with side-commitment hysteresis so the drone
 *     smoothly arcs around a limb instead of oscillating left-right.
 *  4. If both sides are tight/uncertain, performs a gentle **parallax sidestep probe** (`±0.28 m/s`)
 *     into whichever side has more clearance so the camera builds baseline parallax to resolve depth.
 */
class LocalDetourPlanner {
    private var committedSide = 0          // -1 = left, +1 = right, 0 = none
    private var probePhase = 0
    @Volatile var lastAction: String = "none"; private set

    fun reset() { committedSide = 0; probePhase = 0; lastAction = "none" }

    data class Detour(val cmd: VelCmd, val reason: String)

    fun assist(
        baseCmd: VelCmd,
        voxels: RollingVoxelMap,
        posN: Float, posE: Float, headingRad: Double, zAgl: Float,
        rangeM: Float, seen: Boolean,
    ): Detour? {
        if (!seen || rangeM < 4.2f || baseCmd.fwd >= 0.15f) {
            if (baseCmd.fwd >= 0.25f) committedSide = 0
            lastAction = "none"
            return null
        }
        val fwdClr = voxels.rayClearAtZ(posN, posE, headingRad, zAgl)
        if (fwdClr >= 2.2) {
            lastAction = "none"
            return null
        }

        // 1. Vertical 3D check: can we duck under a limb or climb over a bush?
        val downClr = if (zAgl - 0.60f >= MIN_DUCK_ALT)
            voxels.rayClearAtZ(posN, posE, headingRad, zAgl - 0.60f, bandHalfZ = 0.35f) else 0.0
        val upClr = if (zAgl + 0.60f <= MAX_CLIMB_ALT)
            voxels.rayClearAtZ(posN, posE, headingRad, zAgl + 0.60f, bandHalfZ = 0.35f) else 0.0

        if (downClr >= 2.2 && downClr >= fwdClr + 0.7) {
            lastAction = "duck-under"
            return Detour(VelCmd(0.22f, baseCmd.right, +0.25f, baseCmd.yawRate), "detour: duck-under (clr ${"%.1f".format(downClr)}m)")
        }
        if (upClr >= 2.2 && upClr >= fwdClr + 0.7) {
            lastAction = "climb-over"
            return Detour(VelCmd(0.22f, baseCmd.right, -0.25f, baseCmd.yawRate), "detour: climb-over (clr ${"%.1f".format(upClr)}m)")
        }

        // 2. Curved lateral corridor check (±35° and ±65° from nose)
        val left35 = voxels.rayClearAtZ(posN, posE, OccMap.wrap(headingRad - 0.61), zAgl)
        val right35 = voxels.rayClearAtZ(posN, posE, OccMap.wrap(headingRad + 0.61), zAgl)
        val left65 = voxels.rayClearAtZ(posN, posE, OccMap.wrap(headingRad - 1.13), zAgl)
        val right65 = voxels.rayClearAtZ(posN, posE, OccMap.wrap(headingRad + 1.13), zAgl)
        val leftScore = maxOf(left35, left65)
        val rightScore = maxOf(right35, right65)

        if (maxOf(leftScore, rightScore) >= 1.6) {
            val side = when {
                committedSide == -1 && leftScore >= 1.4 -> -1
                committedSide == 1 && rightScore >= 1.4 -> 1
                leftScore > rightScore + 0.15 -> -1
                rightScore > leftScore + 0.15 -> 1
                committedSide != 0 -> committedSide
                else -> if (leftScore >= rightScore) -1 else 1
            }
            committedSide = side
            val latSpeed = side * 0.42f
            val fwdNudge = if (fwdClr >= 1.2) 0.22f else 0.05f
            val dirName = if (side < 0) "left" else "right"
            lastAction = "curve-$dirName"
            return Detour(VelCmd(fwdNudge, latSpeed, baseCmd.down, baseCmd.yawRate), "detour: curve-$dirName")
        }

        // 3. Tight / uncertain: gentle parallax sidestep probe into the roomier side
        val side = if (abs(leftScore - rightScore) > 0.1) (if (leftScore > rightScore) -1 else 1)
        else if ((probePhase++ / 8) % 2 == 0) 1 else -1
        val dirName = if (side < 0) "left" else "right"
        lastAction = "parallax-$dirName"
        return Detour(VelCmd(0.0f, side * 0.28f, baseCmd.down, baseCmd.yawRate), "detour: parallax-probe-$dirName")
    }

    companion object {
        const val MIN_DUCK_ALT = 1.25f   // stay safely above SafetyConfig.minAltM (1.2 m)
        const val MAX_CLIMB_ALT = 3.6f   // stay safely below typical yard canopy
    }
}
