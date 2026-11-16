package com.ryan.dronerelay.world

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.view.View
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.tan

/**
 * Canvas raster renderer for [SceneFrame] batches (APPVIZ_DESIGN decision 3) — the JVM/
 * Robolectric render path and the look-parity reference for the GL view: near-black
 * background, painter's-algorithm far-to-near cube faces with backface culling and simple
 * lambert (camera-relative light, top face +15 %), unknown-frontier wireframes depth-sorted
 * in the same pass, polylines on top (thin grey candidates, bright-green chosen, orange
 * backup), white drone cube + fading trail, muted-red target ring, faint ground grid.
 *
 * Minimum-visible-size pass (visual QC fix): any projected face whose bbox is < 3 px in
 * both dims is drawn as a solid 3 px square of its face colour, and a far wireframe box
 * collapses to a 3 px grey outline square — the voxel mass must read as SOLID massing
 * (VIZ-1 laptop parity), not sub-pixel dust. The trail is a >= 3 px round-capped stroke and
 * the drone marker keeps a >= 14 px on-screen floor; the ground grid fades out linearly
 * below 30 deg camera depression (near-horizontal views would degenerate into flat bands).
 *
 * Allocation discipline: every scratch buffer is sized once at the [WorldScene] caps
 * (4000 cubes + 1500 wireframes); a full-capacity frame allocates no per-cube objects —
 * quads go through one reused [Path], shaded colours through a bounded cache.
 */
class WorldRasterView(context: Context) : View(context) {

    var cam = OrbitCam()
    var frame: SceneFrame? = null
    var showGrid = true

    /** Duration of the most recent render in ns (watchdog input / test evidence). */
    var lastRenderNanos = 0L; private set

    private val renderer = RasterRenderer()

    /** Draw the current (or supplied) frame onto [target] at this view's size. */
    fun renderScene(target: Canvas, f: SceneFrame? = frame) {
        val t0 = System.nanoTime()
        if (f == null || width == 0 || height == 0) target.drawColor(VizColors.BACKGROUND)
        else renderer.render(f, cam, width.toFloat(), height.toFloat(), target, showGrid)
        lastRenderNanos = System.nanoTime() - t0
    }

    override fun onDraw(canvas: Canvas) = renderScene(canvas)
}

/**
 * Stateless-between-frames renderer with persistent scratch (same buffers every render).
 * NED world, camera up = (0,0,-1); column-major matrices per [OrbitCam] convention.
 */
class RasterRenderer {

    companion object {
        // unit-cube corners, index = x*4 + (1-y)*2 + z with y DOWN (NED)
        private val X = floatArrayOf(0f, 1f, 0f, 1f, 0f, 1f, 0f, 1f)
        private val Y = floatArrayOf(0f, 0f, 1f, 1f, 0f, 0f, 1f, 1f)
        private val Z = floatArrayOf(0f, 0f, 0f, 0f, 1f, 1f, 1f, 1f)
        // 6 quad faces as corner-index rings, aligned with FACE_N
        private val FACE = intArrayOf(
            0, 1, 5, 4,   // y-min = TOP (y is down in NED)
            2, 3, 7, 6,   // y-max = bottom
            0, 2, 3, 1,   // x-min
            4, 6, 7, 5,   // x-max
            0, 2, 6, 4,   // z-min
            1, 5, 7, 3    // z-max
        )
        private val FACE_N = floatArrayOf(
            0f, -1f, 0f,
            0f, 1f, 0f,
            -1f, 0f, 0f,
            1f, 0f, 0f,
            0f, 0f, -1f,
            0f, 0f, 1f
        )
        // 12 box edges as corner-index pairs (x-dir, y-dir, z-dir)
        private val EDGE_A = intArrayOf(0, 2, 4, 6, 0, 1, 4, 5, 0, 1, 2, 3)
        private val EDGE_B = intArrayOf(1, 3, 5, 7, 2, 3, 6, 7, 4, 5, 6, 7)

        private const val AMB = 0.55
        private const val DIFF = 0.45
        private const val TOP_BOOST = 1.15
        private const val SHADE_CACHE_CAP = 12288
        private const val GRID_EXTENT_M = 45.0
        private const val GRID_STEP_M = 8.0            // 12 lines/axis = 24 total (<= 25)
        private const val GRID_FADE_FULL_DEP = 30.0    // deg depression: full alpha at/above, 0 at 0
        private const val MIN_FACE_PX = 3f             // sub-pixel faces -> solid 3 px dot
        private const val MIN_FACE_HALF = 1.5f
        private const val TRAIL_MIN_W_PX = 3.5f        // round-capped, visible on phone renders
        private const val DRONE_MIN_PX = 14f           // drone marker on-screen floor
    }

    private val maxPrims = WorldScene.MAX_CUBES + WorldScene.MAX_UNKNOWN
    private val sortKeys = LongArray(maxPrims)
    private val cornerX = FloatArray(maxPrims * 8)
    private val cornerY = FloatArray(maxPrims * 8)
    private val cornerVd = FloatArray(maxPrims * 8)     // view distance per corner (>0 = in front)
    private val cvView = FloatArray(maxPrims * 3)       // view-space centre per prim
    private val shadeCache = HashMap<Int, Int>(1024)
    private var cacheOverflow = false

    private val fillPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val strokePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE; strokeCap = Paint.Cap.ROUND; strokeJoin = Paint.Join.ROUND
    }
    private val quad = Path()
    private val box = Path()
    private val nView = Array(6) { FloatArray(3) }
    private val eyeView = FloatArray(3)
    private val tmp = FloatArray(2)
    // camera-relative light in view space (from upper-left, toward the scene)
    private val L = FloatArray(3).also {
        val lx = -0.35; val ly = 0.55; val lz = 0.75
        val l = hypot(hypot(lx, ly), lz)
        it[0] = (lx / l).toFloat(); it[1] = (ly / l).toFloat(); it[2] = (lz / l).toFloat()
    }

    fun render(f: SceneFrame, cam: OrbitCam, w: Float, h: Float, canvas: Canvas, grid: Boolean = true) {
        if (w <= 0f || h <= 0f) return
        canvas.drawColor(VizColors.BACKGROUND)
        val aspect = w / h
        val vp = cam.viewProjection(aspect.toDouble())
        val vm = cam.view()
        val ex = cam.eyePos()
        eyeView[0] = (vm[0] * ex[0] + vm[4] * ex[1] + vm[8] * ex[2] + vm[12]).toFloat()
        eyeView[1] = (vm[1] * ex[0] + vm[5] * ex[1] + vm[9] * ex[2] + vm[13]).toFloat()
        eyeView[2] = (vm[2] * ex[0] + vm[6] * ex[1] + vm[10] * ex[2] + vm[14]).toFloat()
        for (fi in 0 until 6) {
            val nx = FACE_N[fi * 3]; val ny = FACE_N[fi * 3 + 1]; val nz = FACE_N[fi * 3 + 2]
            nView[fi][0] = (vm[0] * nx + vm[4] * ny + vm[8] * nz).toFloat()
            nView[fi][1] = (vm[1] * nx + vm[5] * ny + vm[9] * nz).toFloat()
            nView[fi][2] = (vm[2] * nx + vm[6] * ny + vm[10] * nz).toFloat()
        }
        if (grid) drawGrid(f, cam, vp, w, h, canvas)

        // ---- project + depth-key all solids and wireframes, then draw far-to-near
        var m = 0
        m = projectBatch(f.cubes.centers, f.cubes.count, f.cubes.sizeM, vp, vm, w, h, 0, m)
        m = projectBatch(f.unknownBoxes.centers, f.unknownBoxes.count, f.unknownBoxes.sizeM, vp, vm, w, h, f.cubes.count, m)
        java.util.Arrays.sort(sortKeys, 0, m)
        if (cacheOverflow) { shadeCache.clear(); cacheOverflow = false }
        for (k in 0 until m) {
            val id = (sortKeys[k] and 0xFFFFFFFFL).toInt()
            val base = id * 8
            val c3 = id * 3
            if (id < f.cubes.count) drawSolid(f.cubes.colors[id], base, c3, canvas)
            else drawWire(f.unknownBoxes.colorArgb, base, c3, canvas)
        }

        // ---- on-top layers
        for (batch in f.paths) {
            strokePaint.color = batch.colorArgb
            strokePaint.strokeWidth = when (batch.kind) {
                PathKind.Chosen -> 5f
                PathKind.Backup -> 4f
                PathKind.Candidate -> 2f
            }
            for (poly in batch.polylines) {
                var have = false
                for (p in poly.indices step 3) {
                    val d = project(vp, poly[p].toDouble(), poly[p + 1].toDouble(), poly[p + 2].toDouble(), aspect, w, h, tmp)
                    if (d > 0.05f && tmp[0] > -2000f && tmp[0] < w + 2000f && tmp[1] > -2000f && tmp[1] < h + 2000f) {
                        if (have) canvas.drawLine(px, py, tmp[0], tmp[1], strokePaint)
                        px = tmp[0]; py = tmp[1]; have = true
                    } else have = false
                }
            }
        }
        drawTrail(f, vp, aspect, w, h, canvas)
        drawDrone(f, vp, vm, aspect, w, h, canvas)
        f.targetPos?.let { t ->
            val d = project(vp, t[0].toDouble(), t[1].toDouble(), t[2].toDouble(), aspect, w, h, tmp)
            if (d > 0.2f) {
                strokePaint.color = f.targetColorArgb
                strokePaint.strokeWidth = 2.5f
                val pxPerM = ((h * 0.5f) / (d * tan(Math.toRadians(OrbitCam.DEFAULT_FOVY_DEG / 2.0)))).toFloat()
                val rad = (0.55f * pxPerM).coerceIn(4f, 0.25f * min(w, h))
                canvas.drawCircle(tmp[0], tmp[1], rad, strokePaint)
                strokePaint.strokeWidth = 1.5f
                canvas.drawCircle(tmp[0], tmp[1], rad * 0.35f, strokePaint)
            }
        }
    }

    private var px = 0f
    private var py = 0f

    /** Project one world point; returns view distance (>0 = in front), writes screen xy to out. */
    private fun project(vp: DoubleArray, x: Double, y: Double, z: Double, aspect: Float, w: Float, h: Float, out: FloatArray): Float {
        val vw = vp[3] * x + vp[7] * y + vp[11] * z + vp[15]
        if (vw <= 1e-9) return -1f
        out[0] = (((vp[0] * x + vp[4] * y + vp[8] * z + vp[12]) / vw) * 0.5 + 0.5) .toFloat() * w
        out[1] = (0.5 - (vp[1] * x + vp[5] * y + vp[9] * z + vp[13]) / vw * 0.5).toFloat() * h
        return vw.toFloat()   // w == view distance in this GL projection
    }

    /** Project one batch of boxes into the scratch buffers, appending sort keys; returns new key count. */
    private fun projectBatch(
        centers: FloatArray, n: Int, size: Float, vp: DoubleArray, vm: DoubleArray,
        w: Float, h: Float, idBase: Int, mIn: Int
    ): Int {
        var m = mIn
        for (c in 0 until n) {
            val cx = centers[c * 3].toDouble(); val cy = centers[c * 3 + 1].toDouble(); val cz = centers[c * 3 + 2].toDouble()
            val vz = vm[2] * cx + vm[6] * cy + vm[10] * cz + vm[14]
            if (vz > -0.05) continue                                   // behind camera
            val id = idBase + c
            val c3 = id * 3
            cvView[c3] = (vm[0] * cx + vm[4] * cy + vm[8] * cz + vm[12]).toFloat()
            cvView[c3 + 1] = (vm[1] * cx + vm[5] * cy + vm[9] * cz + vm[13]).toFloat()
            cvView[c3 + 2] = vz.toFloat()
            val base = id * 8
            for (j in 0 until 8) {
                val x = cx + (X[j] - 0.5f) * size
                val y = cy + (Y[j] - 0.5f) * size
                val z = cz + (Z[j] - 0.5f) * size
                val vw = vp[3] * x + vp[7] * y + vp[11] * z + vp[15]
                if (vw <= 0.05) {
                    cornerX[base + j] = 0f; cornerY[base + j] = 0f; cornerVd[base + j] = -1f
                } else {
                    cornerX[base + j] = ((((vp[0] * x + vp[4] * y + vp[8] * z + vp[12]) / vw) * 0.5 + 0.5) .toFloat()) * w
                    cornerY[base + j] = ((0.5f - ((vp[1] * x + vp[5] * y + vp[9] * z + vp[13]) / vw).toFloat() * 0.5f)) * h
                    cornerVd[base + j] = vw.toFloat()
                }
            }
            sortKeys[m++] = (Math.round(vz * 1024.0) shl 32) or (id.toLong() and 0xFFFFFFFFL)
        }
        return m
    }

    private fun drawSolid(color: Int, base: Int, c3: Int, canvas: Canvas) {
        val cvx = cvView[c3]; val cvy = cvView[c3 + 1]; val cvz = cvView[c3 + 2]
        for (fi in 0 until 6) {
            val nv = nView[fi]
            if (nv[0] * (eyeView[0] - cvx) + nv[1] * (eyeView[1] - cvy) + nv[2] * (eyeView[2] - cvz) <= 0f) continue
            val i0 = FACE[fi * 4]; val i1 = i0 + 1; val i2 = i0 + 2; val i3 = i0 + 3   // quad is stored in order
            if (cornerVd[base + i0] < 0f || cornerVd[base + i1] < 0f || cornerVd[base + i2] < 0f || cornerVd[base + i3] < 0f) continue
            // projected face bbox — under 3 px in both dims it would vanish into sub-pixel
            // dust, so stamp a solid face-coloured square at the face centre instead.
            var minX = cornerX[base + i0]; var maxX = minX
            var minY = cornerY[base + i0]; var maxY = minY
            if (cornerX[base + i1] < minX) minX = cornerX[base + i1] else if (cornerX[base + i1] > maxX) maxX = cornerX[base + i1]
            if (cornerX[base + i2] < minX) minX = cornerX[base + i2] else if (cornerX[base + i2] > maxX) maxX = cornerX[base + i2]
            if (cornerX[base + i3] < minX) minX = cornerX[base + i3] else if (cornerX[base + i3] > maxX) maxX = cornerX[base + i3]
            if (cornerY[base + i1] < minY) minY = cornerY[base + i1] else if (cornerY[base + i1] > maxY) maxY = cornerY[base + i1]
            if (cornerY[base + i2] < minY) minY = cornerY[base + i2] else if (cornerY[base + i2] > maxY) maxY = cornerY[base + i2]
            if (cornerY[base + i3] < minY) minY = cornerY[base + i3] else if (cornerY[base + i3] > maxY) maxY = cornerY[base + i3]
            fillPaint.color = shade(color, fi)
            if (maxX - minX < MIN_FACE_PX && maxY - minY < MIN_FACE_PX) {
                val hx = (minX + maxX) * 0.5f; val hy = (minY + maxY) * 0.5f
                canvas.drawRect(hx - MIN_FACE_HALF, hy - MIN_FACE_HALF, hx + MIN_FACE_HALF, hy + MIN_FACE_HALF, fillPaint)
                continue
            }
            quad.rewind()
            quad.moveTo(cornerX[base + i0], cornerY[base + i0])
            quad.lineTo(cornerX[base + i1], cornerY[base + i1])
            quad.lineTo(cornerX[base + i2], cornerY[base + i2])
            quad.lineTo(cornerX[base + i3], cornerY[base + i3])
            quad.close()
            canvas.drawPath(quad, fillPaint)
        }
    }

    private fun drawWire(color: Int, base: Int, c3: Int, canvas: Canvas) {
        strokePaint.color = color
        strokePaint.strokeWidth = 1.5f
        // whole-box projected bbox: a far box under 3 px collapses to a grey outline square
        // so the unknown frontier still reads at phone distance (same min-size rule as solids).
        var minX = Float.MAX_VALUE; var maxX = -Float.MAX_VALUE
        var minY = Float.MAX_VALUE; var maxY = -Float.MAX_VALUE
        for (j in 0 until 8) {
            if (cornerVd[base + j] < 0f) continue
            val x = cornerX[base + j]; val y = cornerY[base + j]
            if (x < minX) minX = x; if (x > maxX) maxX = x
            if (y < minY) minY = y; if (y > maxY) maxY = y
        }
        if (maxX < minX) return   // no visible corners
        if (maxX - minX < MIN_FACE_PX && maxY - minY < MIN_FACE_PX) {
            val hx = (minX + maxX) * 0.5f; val hy = (minY + maxY) * 0.5f
            canvas.drawRect(hx - MIN_FACE_HALF, hy - MIN_FACE_HALF, hx + MIN_FACE_HALF, hy + MIN_FACE_HALF, strokePaint)
            return
        }
        box.rewind()
        var any = false
        for (e in EDGE_A.indices) {
            val a = EDGE_A[e]; val b = EDGE_B[e]
            if (cornerVd[base + a] < 0f || cornerVd[base + b] < 0f) continue
            box.moveTo(cornerX[base + a], cornerY[base + a])
            box.lineTo(cornerX[base + b], cornerY[base + b])
            any = true
        }
        if (any) canvas.drawPath(box, strokePaint)
    }

    /** Lambert face colour with top-face +15 % boost, memoised per (colour, face). */
    private fun shade(color: Int, faceIdx: Int): Int {
        val key = color * 7 + faceIdx
        val cached = shadeCache[key]
        if (cached != null) return cached
        val nv = nView[faceIdx]
        var s = AMB + DIFF * max(0f, nv[0] * L[0] + nv[1] * L[1] + nv[2] * L[2])
        if (faceIdx == 0) s *= TOP_BOOST          // y-min face = top in NED
        s = s.coerceIn(0.0, 1.3)
        val out = Color.argb(
            255,
            (Color.red(color) * s).toInt().coerceIn(0, 255),
            (Color.green(color) * s).toInt().coerceIn(0, 255),
            (Color.blue(color) * s).toInt().coerceIn(0, 255)
        )
        if (shadeCache.size < SHADE_CACHE_CAP) shadeCache[key] = out else cacheOverflow = true
        return out
    }

    private fun drawTrail(f: SceneFrame, vp: DoubleArray, aspect: Float, w: Float, h: Float, canvas: Canvas) {
        val t = f.trail
        if (t.count < 2) return
        strokePaint.strokeWidth = TRAIL_MIN_W_PX   // >= 3 px round-cap so the trail reads on phone
        val pos = t.positions
        for (i in 1 until t.count) {
            val ax = pos[(i - 1) * 3].toDouble(); val ay = pos[(i - 1) * 3 + 1].toDouble(); val az = pos[(i - 1) * 3 + 2].toDouble()
            val bx = pos[i * 3].toDouble(); val by = pos[i * 3 + 1].toDouble(); val bz = pos[i * 3 + 2].toDouble()
            val da = project(vp, ax, ay, az, aspect, w, h, trailA)
            val x1p = trailA[0]; val y1p = trailA[1]
            val db = project(vp, bx, by, bz, aspect, w, h, tmp)
            var x1 = x1p; var y1 = y1p; var x2 = tmp[0]; var y2 = tmp[1]
            if (da <= 0.05f && db <= 0.05f) continue   // skip only if BOTH ends project behind the camera
            if (da <= 0.05f) { clipNearToCamera(ax, ay, az, bx, by, bz, vp, aspect, w, h, trailB); x1 = trailB[0]; y1 = trailB[1] }
            else if (db <= 0.05f) { clipNearToCamera(bx, by, bz, ax, ay, az, vp, aspect, w, h, trailB); x2 = trailB[0]; y2 = trailB[1] }
            strokePaint.color = VizColors.trailArgb(t.fade[i])
            canvas.drawLine(x1, y1, x2, y2, strokePaint)
        }
    }

    /**
     * Segment a(behind camera)->b(in front): bisect toward a and write the projected point
     * closest to a that still lands in front of the camera near-limit into [out].
     */
    private fun clipNearToCamera(
        ax: Double, ay: Double, az: Double, bx: Double, by: Double, bz: Double,
        vp: DoubleArray, aspect: Float, w: Float, h: Float, out: FloatArray
    ) {
        var lo = 0.0; var hi = 1.0                      // lo (b side) is in front, hi (a side) is not
        repeat(12) {
            val mid = (lo + hi) * 0.5
            val d = project(vp, bx + (ax - bx) * mid, by + (ay - by) * mid, bz + (az - bz) * mid, aspect, w, h, clipOut)
            if (d > 0.05f) lo = mid else hi = mid
        }
        project(vp, bx + (ax - bx) * lo, by + (ay - by) * lo, bz + (az - bz) * lo, aspect, w, h, out)
    }

    private val trailA = FloatArray(2)
    private val trailB = FloatArray(2)
    private val clipOut = FloatArray(2)

    /** White drone cube (bigger than a voxel cell so it reads at chase distance). */
    private fun drawDrone(f: SceneFrame, vp: DoubleArray, vm: DoubleArray, aspect: Float, w: Float, h: Float, canvas: Canvas) {
        val p = f.dronePos
        val size = max(0.35f, f.cubes.sizeM * 1.8f)
        val cx = p[0].toDouble(); val cy = p[1].toDouble(); val cz = p[2].toDouble()
        val vz = vm[2] * cx + vm[6] * cy + vm[10] * cz + vm[14]
        if (vz > -0.05) return
        // on-screen size floor: at chase/cover distance the cube form would be a few px and
        // antialias smears it away, so under 14 px projected edge stamp a solid 14 px square.
        val pxPerM = (h * 0.5f) / ((-vz).toFloat() * tan(Math.toRadians(OrbitCam.DEFAULT_FOVY_DEG / 2.0)).toFloat())
        if (size * pxPerM < DRONE_MIN_PX) {
            val d = project(vp, cx, cy, cz, aspect, w, h, tmp)
            if (d > 0.05f) {
                fillPaint.color = f.droneColorArgb
                canvas.drawRect(tmp[0] - DRONE_MIN_PX / 2f, tmp[1] - DRONE_MIN_PX / 2f,
                    tmp[0] + DRONE_MIN_PX / 2f, tmp[1] + DRONE_MIN_PX / 2f, fillPaint)
            }
            return
        }
        val cvx = (vm[0] * cx + vm[4] * cy + vm[8] * cz + vm[12]).toFloat()
        val cvy = (vm[1] * cx + vm[5] * cy + vm[9] * cz + vm[13]).toFloat()
        for (j in 0 until 8) {
            val x = cx + (X[j] - 0.5f) * size
            val y = cy + (Y[j] - 0.5f) * size
            val z = cz + (Z[j] - 0.5f) * size
            val vw = vp[3] * x + vp[7] * y + vp[11] * z + vp[15]
            if (vw <= 0.05) { tmpCornerVd[j] = -1f; continue }
            tmpCornerX[j] = ((((vp[0] * x + vp[4] * y + vp[8] * z + vp[12]) / vw) * 0.5 + 0.5).toFloat()) * w
            tmpCornerY[j] = ((0.5f - ((vp[1] * x + vp[5] * y + vp[9] * z + vp[13]) / vw).toFloat() * 0.5f)) * h
            tmpCornerVd[j] = vw.toFloat()
        }
        for (fi in 0 until 6) {
            val nv = nView[fi]
            if (nv[0] * (eyeView[0] - cvx) + nv[1] * (eyeView[1] - cvy) + nv[2] * (eyeView[2] - vz.toFloat()) <= 0f) continue
            val i0 = FACE[fi * 4]
            if (tmpCornerVd[i0] < 0f || tmpCornerVd[i0 + 1] < 0f || tmpCornerVd[i0 + 2] < 0f || tmpCornerVd[i0 + 3] < 0f) continue
            quad.rewind()
            quad.moveTo(tmpCornerX[i0], tmpCornerY[i0])
            quad.lineTo(tmpCornerX[i0 + 1], tmpCornerY[i0 + 1])
            quad.lineTo(tmpCornerX[i0 + 2], tmpCornerY[i0 + 2])
            quad.lineTo(tmpCornerX[i0 + 3], tmpCornerY[i0 + 3])
            quad.close()
            // drone marker stays flat-white per the locked palette (it is a marker, not scene geometry)
            fillPaint.color = f.droneColorArgb
            canvas.drawPath(quad, fillPaint)
        }
    }

    private val tmpCornerX = FloatArray(8)
    private val tmpCornerY = FloatArray(8)
    private val tmpCornerVd = FloatArray(8)

    /** Faint ground grid at the drone's altitude, centred on the camera focus; fades out
     * linearly to 0 alpha below 30 deg camera depression (near-horizontal views would
     * degenerate into flat horizontal bands). */
    private fun drawGrid(f: SceneFrame, cam: OrbitCam, vp: DoubleArray, w: Float, h: Float, canvas: Canvas) {
        val fade = (cam.pitchDeg / GRID_FADE_FULL_DEP).coerceIn(0.0, 1.0)
        if (fade <= 0.0) return
        strokePaint.color = (VizColors.GRID and 0x00FFFFFF) or ((255.0 * fade).toInt() shl 24)
        strokePaint.strokeWidth = 1f
        val fx = f.dronePos[0].toDouble(); val fy = f.dronePos[1].toDouble(); val z = f.dronePos[2].toDouble()
        var k = -GRID_EXTENT_M
        while (k <= GRID_EXTENT_M) {
            gridLine(canvas, vp, w, h, fx - GRID_EXTENT_M, fy + k, z, fx + GRID_EXTENT_M, fy + k, z)
            gridLine(canvas, vp, w, h, fx + k, fy - GRID_EXTENT_M, z, fx + k, fy + GRID_EXTENT_M, z)
            k += GRID_STEP_M
        }
    }

    private fun gridLine(canvas: Canvas, vp: DoubleArray, w: Float, h: Float, x1: Double, y1: Double, z1: Double, x2: Double, y2: Double, z2: Double) {
        val d1 = project(vp, x1, y1, z1, 1f, w, h, tmp); val ax = tmp[0]; val ay = tmp[1]
        val d2 = project(vp, x2, y2, z2, 1f, w, h, gridTmp)
        if (d1 > 0.05f && d2 > 0.05f) canvas.drawLine(ax, ay, gridTmp[0], gridTmp[1], strokePaint)
    }

    private val gridTmp = FloatArray(2)
}
