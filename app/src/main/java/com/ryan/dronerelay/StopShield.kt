package com.ryan.dronerelay

import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sqrt

/**
 * The frozen clone shield on the COMMANDED planar velocity — exact port of the python shield used inside
 * the deployed runtime contract (ppo_follow_v2 twin step / follow_pilot.py `--policy` rollout block):
 *
 *   stop_v(clear) = -0.2275 + 0.35*sqrt(0.4225 + 5.7143*max(0, clear - 0.764))   (follow_pilot.py L121)
 *   if speed > 0.01: clear = ray_clear(map, pos, world bearing of the command); v_ok = stop_v(clear);
 *   if speed > v_ok: scale the command DOWN to v_ok (smooth clip, NEVER scales up).
 *
 * vx >= 0 is guaranteed INSIDE the ONNX graph (export_v2_onnx clamp); [hardForwardOnly] is the
 * belt-and-braces second clamp applied at decode, per the K-18 card (spec requires it outside the graph too).
 */
object StopShield {

    /** The analytic stop-model inverse (EXACT follow_pilot.py L121 constants). */
    fun stopV(clearM: Double, rSafe: Double = OccMap.R_SAFE): Double =
        -0.2275 + 0.35 * sqrt(0.4225 + 5.7143 * max(0.0, clearM - rSafe))

    /** Belt-and-braces forward-only clamp (twin_follow_env_v2 step: vx = max(0, a[0])). */
    fun hardForwardOnly(fwd: Float): Float = max(0f, fwd)

    class Scaled(val cmd: VelCmd, val shielded: Boolean, val clearM: Double)

    /**
     * Scale a BODY-frame [VelCmd] against [occ]: fwd/right -> world (Geo.bodyToNe), bearing = atan2(E,N),
     * v_ok = stop_v(rayClear); scale down iff speed > v_ok. cmd.down and cmd.yawRate are NEVER touched
     * (stop_v is a GROUND stop). Without a known home position the shield cannot run and passes through.
     */
    fun scale(cmd: VelCmd, occ: OccMap, posN: Float, posE: Float, headingRad: Double, homeKnown: Boolean): Scaled {
        if (!homeKnown) return Scaled(cmd, false, OccMap.RMAX)
        val (wN, wE) = Geo.bodyToNe(cmd.fwd, cmd.right, Math.toDegrees(headingRad).toFloat())
        val speed = hypot(wN, wE)
        if (speed <= 0.01f) return Scaled(cmd, false, OccMap.RMAX)
        val clear = occ.rayClear(posN, posE, atan2(wE.toDouble(), wN.toDouble()))
        val vOk = stopV(clear)
        if (speed <= vOk) return Scaled(cmd, false, clear)
        val k = (vOk / speed).toFloat()
        val (fF, fR, _) = Geo.nedToBody(wN * k, wE * k, 0f, Math.toDegrees(headingRad).toFloat())
        return Scaled(VelCmd(fF, fR, cmd.down, cmd.yawRate), true, clear)
    }

    /** Overload for [RollingVoxelMap] using 3D flight-band clearance and the real Mavic Mini `rSafe`. */
    fun scale(cmd: VelCmd, voxels: RollingVoxelMap, posN: Float, posE: Float, headingRad: Double, zAgl: Float, homeKnown: Boolean): Scaled {
        if (!homeKnown) return Scaled(cmd, false, OccMap.RMAX)
        val (wN, wE) = Geo.bodyToNe(cmd.fwd, cmd.right, Math.toDegrees(headingRad).toFloat())
        val speed = hypot(wN, wE)
        if (speed <= 0.01f) return Scaled(cmd, false, OccMap.RMAX)
        val clear = voxels.rayClearAtZ(posN, posE, atan2(wE.toDouble(), wN.toDouble()), zAgl)
        val vOk = stopV(clear, voxels.rSafe)
        if (speed <= vOk) return Scaled(cmd, false, clear)
        val k = (vOk / speed).toFloat()
        val (fF, fR, _) = Geo.nedToBody(wN * k, wE * k, 0f, Math.toDegrees(headingRad).toFloat())
        return Scaled(VelCmd(fF, fR, cmd.down, cmd.yawRate), true, clear)
    }
}
