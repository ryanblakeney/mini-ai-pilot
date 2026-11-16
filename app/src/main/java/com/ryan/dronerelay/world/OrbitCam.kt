package com.ryan.dronerelay.world

import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/** Result of projecting a world point: NDC x,y + clip depth + usable flag. */
class Projection(val xNdc: Double, val yNdc: Double, val depthClip: Double, val valid: Boolean)

/**
 * Orbit camera around a focus point in NED world (z DOWN). Matrices are 16-element
 * column-major (`m[col*4 + row]`, the GL/GLUtil convention), right-handed lookAt with
 * world up = (0,0,-1) and a standard GL perspective.
 *
 * Chase mode (design decision 6): [snapBehind] puts the cam yaw behind the body heading
 * and turns follow on; [focusOn] then keeps focus on the latest drone pose; any manual
 * [orbit] clears follow. Zoom radius clamps to 3..40 m.
 */
class OrbitCam {

    companion object {
        const val MIN_DIST_M = 3.0
        const val MAX_DIST_M = 40.0
        const val DEFAULT_FOVY_DEG = 60.0
        const val NEAR = 0.1
        const val FAR = 120.0

        /** body yaw (deg, NED: 0 = north/+x) from a [w,x,y,z] quaternion. */
        fun yawDegFromQuatWxyz(q: DoubleArray): Double {
            val w = q[0]; val x = q[1]; val y = q[2]; val z = q[3]
            return Math.toDegrees(Math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
        }

        /** column-major 4x4 multiply: out = a * b. */
        fun mul4(a: DoubleArray, b: DoubleArray): DoubleArray {
            val out = DoubleArray(16)
            for (col in 0 until 4) for (row in 0 until 4) {
                var s = 0.0
                for (k in 0 until 4) s += a[k * 4 + row] * b[col * 4 + k]
                out[col * 4 + row] = s
            }
            return out
        }
    }

    var yawDeg = 0.0; private set
    var pitchDeg = 30.0; private set
    var distM = 14.0
        set(v) { field = v.coerceIn(MIN_DIST_M, MAX_DIST_M) }
    var focus = doubleArrayOf(0.0, 0.0, 0.0); private set
    var follow = false; private set

    /** manual drag: yaw/pitch orbit; clears chase-follow (locked behaviour). */
    fun orbit(dYawDeg: Double, dPitchDeg: Double) {
        yawDeg += dYawDeg
        pitchDeg = (pitchDeg + dPitchDeg).coerceIn(-85.0, 85.0)
        follow = false
    }

    /** pinch zoom in metres (+ = out); setter clamps 3..40. */
    fun zoomBy(dMeters: Double) { distM += dMeters }

    /** Explicit focus placement (test/emulator hook; does not touch chase-follow). */
    fun setFocus(pos: DoubleArray) { focus = pos.copyOf() }

    /** double-tap: snap behind the drone and follow it until the next manual orbit. */
    fun snapBehind(bodyYawDeg: Double) {
        yawDeg = bodyYawDeg
        follow = true
    }

    /** while following, focus stays glued to the latest drone position (no-op otherwise). */
    fun focusOn(pos: DoubleArray) { if (follow) focus = pos.copyOf() }

    /** camera eye = behind (yaw) and above (pitch) the focus at distM. */
    fun eyePos(): DoubleArray {
        val p = Math.toRadians(pitchDeg); val y = Math.toRadians(yawDeg)
        return doubleArrayOf(
            focus[0] - distM * cos(p) * cos(y),
            focus[1] - distM * cos(p) * sin(y),
            focus[2] - distM * sin(p)
        )
    }

    /** GL lookAt(eye, focus, up=(0,0,-1)) column-major. */
    fun view(): DoubleArray {
        val eye = eyePos()
        var fx = focus[0] - eye[0]; var fy = focus[1] - eye[1]; var fz = focus[2] - eye[2]
        val fl = sqrt(fx * fx + fy * fy + fz * fz)
        if (fl < 1e-9) return DoubleArray(16).also { it[0] = 1.0; it[5] = 1.0; it[10] = 1.0; it[15] = 1.0 }
        fx /= fl; fy /= fl; fz /= fl
        // s = normalize(f x up), up = (0,0,-1)
        var sx = -fy; var sy = fx; var sz = 0.0
        var sl = sqrt(sx * sx + sy * sy + sz * sz)
        if (sl < 1e-9) { sx = 1.0; sy = 0.0; sz = 0.0; sl = 1.0 } // straight up/down: arbitrary right
        sx /= sl; sy /= sl; sz /= sl
        // u = s x f
        val ux = sy * fz - sz * fy
        val uy = sz * fx - sx * fz
        val uz = sx * fy - sy * fx
        // column-major (m[col*4 + row]): row 0 = s, row 1 = u, row 2 = -f (stored by COLUMNS below)
        return doubleArrayOf(
            sx, ux, -fx, 0.0,
            sy, uy, -fy, 0.0,
            sz, uz, -fz, 0.0,
            -(sx * eye[0] + sy * eye[1] + sz * eye[2]),
            -(ux * eye[0] + uy * eye[1] + uz * eye[2]),
            fx * eye[0] + fy * eye[1] + fz * eye[2],
            1.0
        )
    }

    /** right-handed GL perspective, column-major. */
    fun perspective(
        aspect: Double,
        fovyDeg: Double = DEFAULT_FOVY_DEG,
        near: Double = NEAR,
        far: Double = FAR
    ): DoubleArray {
        val f = 1.0 / Math.tan(Math.toRadians(fovyDeg) / 2.0)
        val m = DoubleArray(16)
        m[0] = f / aspect; m[5] = f
        m[10] = (far + near) / (near - far); m[11] = -1.0
        m[14] = (2.0 * far * near) / (near - far)
        return m
    }

    fun viewProjection(aspect: Double): DoubleArray = mul4(perspective(aspect), view())

    /**
     * Project a world point through viewProjection. valid = in front of the camera and
     * inside the depth range (screen clipping is the raster's job; check |xNdc|,|yNdc|).
     */
    fun project(p: DoubleArray, aspect: Double = 1.0): Projection {
        val vp = viewProjection(aspect)
        val x = vp[0] * p[0] + vp[4] * p[1] + vp[8] * p[2] + vp[12]
        val y = vp[1] * p[0] + vp[5] * p[1] + vp[9] * p[2] + vp[13]
        val z = vp[2] * p[0] + vp[6] * p[1] + vp[10] * p[2] + vp[14]
        val w = vp[3] * p[0] + vp[7] * p[1] + vp[11] * p[2] + vp[15]
        if (w <= 1e-9) return Projection(0.0, 0.0, 0.0, false)
        val ndcX = x / w; val ndcY = y / w; val d = z / w
        return Projection(ndcX, ndcY, d, d >= -1.0 && d <= 1.0)
    }
}
