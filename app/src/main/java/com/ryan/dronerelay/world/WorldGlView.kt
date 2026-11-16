package com.ryan.dronerelay.world

import android.content.Context
import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.os.Handler
import android.os.Looper
import android.util.Log
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import java.util.concurrent.atomic.AtomicReference
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

/**
 * GLES 3.0 instanced-cube renderer for the same [SceneFrame] batches the raster view draws
 * (APPVIZ_DESIGN decision 3): ONE static cube VBO + ONE static box-edge VBO, per-instance
 * position/colour/scale buffers uploaded per frame through glVertexAttribDivisor, polylines
 * as LINE_STRIP with uniform colour, trail as LINE_STRIP with per-vertex fade colour.
 * RENDERMODE_WHEN_DIRTY with a Handler tick capped at 20 fps. [WorldView] feeds it the
 * current camera + frame; it allocates nothing per frame beyond the initial buffers.
 *
 * Self-measures every frame, feeds [WorldBudget], and logs at most one
 * `[world] render med X.X ms N cubes` line per 15 s. On a non-GLES3 context it logs
 * `[world] GLES3 unavailable` and stays black — never a crash. Device path; CI only compiles it.
 */
class WorldGlView(context: Context) : GLSurfaceView(context) {

    companion object {
        const val TAG = "WorldViz"
        const val FPS_CAP = 20
        const val LOG_EVERY_MS = 15_000L
    }

    private val budget = WorldBudget()
    private val renderer = GlRenderer(budget)
    private val handler = Handler(Looper.getMainLooper())
    private val tick = object : Runnable {
        override fun run() {
            try { requestRender() } catch (_: RuntimeException) { /* render thread paused */ }
            handler.postDelayed(this, 1000L / FPS_CAP)
        }
    }

    init {
        setEGLContextClientVersion(3)
        setEGLConfigChooser(8, 8, 8, 8, 16, 0)
        setRenderer(renderer)
        renderMode = RENDERMODE_WHEN_DIRTY
    }

    /** The frame to draw (set by WorldView whenever the scene rebuilds; null = black). */
    var frame: SceneFrame?
        get() = renderer.frameA.get()
        set(value) = renderer.frameA.set(value)

    /** Point the renderer at the shared orbit camera. */
    fun setSource(cam: OrbitCam) { renderer.camA.set(cam) }

    /** Feed fresh battery/thermal/pilot-slip readings to the watchdog (app-side wiring). */
    fun noteStatus(batteryPct: Int?, thermal: ThermalLevel?, slipMs: Long?) {
        renderer.statusRef.set(StatusSnap(batteryPct, thermal, slipMs))
    }

    fun budgetRef(): WorldBudget = budget

    override fun onAttachedToWindow() {
        super.onAttachedToWindow()
        handler.postDelayed(tick, 1000L / FPS_CAP)
    }

    override fun onDetachedFromWindow() {
        handler.removeCallbacks(tick)
        super.onDetachedFromWindow()
    }
}

/** Immutable battery/thermal/slip status handed main-thread -> render-thread. */
private class StatusSnap(val batteryPct: Int?, val thermal: ThermalLevel?, val slipMs: Long?)

/**
 * Render-thread half. Draws whatever frame [WorldView] last published; times itself around
 * the whole draw, notes [WorldBudget], and prints one median line per 15 s.
 */
private class GlRenderer(private val budget: WorldBudget) : GLSurfaceView.Renderer {

    val frameA = AtomicReference<SceneFrame?>()
    val camA = AtomicReference<OrbitCam>()
    val statusRef = AtomicReference<StatusSnap?>(null)

    private var aspect = 1.0
    private var gl3 = false

    private var pCube = 0; private var pLine = 0; private var pTrail = 0
    private var uCubeVP = 0; private var uLineVP = 0; private var uLineColor = 0; private var uTrailVP = 0

    private var vaoCube = 0; private var vaoWire = 0; private var vaoTrail = 0; private var vaoLine = 0
    private var vboCubeVerts = 0; private var vboWireEdges = 0
    private var bufCubeInst = 0; private var bufWireInst = 0; private var bufTrail = 0; private var bufLine = 0

    private val cubeInst = FloatArray((WorldScene.MAX_CUBES + 2) * 7)
    private val wireInst = FloatArray(WorldScene.MAX_UNKNOWN * 7)
    private val trailBuf = FloatArray(WorldScene.MAX_TRAIL * 7)
    private val lineBuf = FloatArray(WorldScene.MAX_PATH_POINTS * 3)
    private val cubeBuf: FloatBuffer = direct(cubeInst.size)
    private val wireBuf: FloatBuffer = direct(wireInst.size)
    private val trailFb: FloatBuffer = direct(trailBuf.size)
    private val lineFb: FloatBuffer = direct(lineBuf.size)
    private val vpF = FloatArray(16)
    private val sampleWin = FloatArray(30)
    private var sampleN = 0
    private var lastLogMs = 0L

    private val bg = floatArrayOf(
        ((VizColors.BACKGROUND shr 16) and 0xFF) / 255f,
        ((VizColors.BACKGROUND shr 8) and 0xFF) / 255f,
        (VizColors.BACKGROUND and 0xFF) / 255f
    )

    override fun onSurfaceCreated(gl: GL10, config: EGLConfig?) {
        val v = try { gl.glGetString(GLES30.GL_VERSION) ?: "" } catch (_: Throwable) { "" }
        gl3 = v.contains("3.")
        if (!gl3) {
            Log.i(WorldGlView.TAG, "[world] GLES3 unavailable")
            return
        }
        vboCubeVerts = staticVbo(cubeVerts())
        vboWireEdges = staticVbo(wireEdges())
        val bufs = IntArray(4)
        GLES30.glGenBuffers(4, bufs, 0)
        bufCubeInst = bufs[0]; bufWireInst = bufs[1]; bufTrail = bufs[2]; bufLine = bufs[3]
        allocDynamic(bufCubeInst, cubeBuf.capacity())
        allocDynamic(bufWireInst, wireBuf.capacity())
        allocDynamic(bufTrail, trailFb.capacity())
        allocDynamic(bufLine, lineFb.capacity())
        val vaos = IntArray(4)
        GLES30.glGenVertexArrays(4, vaos, 0)
        vaoCube = vaos[0]; vaoWire = vaos[1]; vaoTrail = vaos[2]; vaoLine = vaos[3]
        pCube = program(CUBE_VS, CUBE_FS)
        pLine = program(LINE_VS, LINE_FS)
        pTrail = program(TRAIL_VS, TRAIL_FS)
        uCubeVP = GLES30.glGetUniformLocation(pCube, "uViewProj")
        uLineVP = GLES30.glGetUniformLocation(pLine, "uViewProj")
        uLineColor = GLES30.glGetUniformLocation(pLine, "uColor")
        uTrailVP = GLES30.glGetUniformLocation(pTrail, "uViewProj")

        // instanced cube: attr0 = static corner, attrs 1/2/3 = instance pos/col/scale (stride 28)
        GLES30.glBindVertexArray(vaoCube)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vboCubeVerts)
        GLES30.glEnableVertexAttribArray(0)
        GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, 0)
        bindInstanceAttrs(bufCubeInst)
        GLES30.glBindVertexArray(vaoWire)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vboWireEdges)
        GLES30.glEnableVertexAttribArray(0)
        GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, 0)
        bindInstanceAttrs(bufWireInst)
        // trail: one interleaved buffer, attr0 pos @0, attr1 col @12, stride 28
        GLES30.glBindVertexArray(vaoTrail)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, bufTrail)
        GLES30.glEnableVertexAttribArray(0)
        GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 28, 0)
        GLES30.glEnableVertexAttribArray(1)
        GLES30.glVertexAttribPointer(1, 3, GLES30.GL_FLOAT, false, 28, 12)
        // plain polyline
        GLES30.glBindVertexArray(vaoLine)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, bufLine)
        GLES30.glEnableVertexAttribArray(0)
        GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, 0)
        GLES30.glBindVertexArray(0)
        GLES30.glEnable(GLES30.GL_DEPTH_TEST)
        GLES30.glDisable(GLES30.GL_CULL_FACE)
    }

    private fun bindInstanceAttrs(instBuf: Int) {
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, instBuf)
        GLES30.glEnableVertexAttribArray(1)
        GLES30.glVertexAttribPointer(1, 3, GLES30.GL_FLOAT, false, 28, 0)
        GLES30.glVertexAttribDivisor(1, 1)
        GLES30.glEnableVertexAttribArray(2)
        GLES30.glVertexAttribPointer(2, 3, GLES30.GL_FLOAT, false, 28, 12)
        GLES30.glVertexAttribDivisor(2, 1)
        GLES30.glEnableVertexAttribArray(3)
        GLES30.glVertexAttribPointer(3, 1, GLES30.GL_FLOAT, false, 28, 24)
        GLES30.glVertexAttribDivisor(3, 1)
    }

    private fun allocDynamic(buf: Int, floats: Int) {
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, buf)
        GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, floats * 4, null, GLES30.GL_DYNAMIC_DRAW)
    }

    override fun onSurfaceChanged(gl: GL10, width: Int, height: Int) {
        aspect = if (height > 0) width.toDouble() / height else 1.0
        GLES30.glViewport(0, 0, width, height)
    }

    override fun onDrawFrame(gl: GL10) {
        val t0 = System.nanoTime()
        GLES30.glClearColor(bg[0], bg[1], bg[2], 1f)
        GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)
        if (!gl3) return
        val cam = camA.get() ?: return
        val f = frameA.get() ?: return
        val vp = cam.viewProjection(aspect)
        for (i in 0 until 16) vpF[i] = vp[i].toFloat()

        // ---- instanced cubes (voxels + drone + target as one batch)
        val cubeN = f.cubes.count
        var j = 0
        for (i in 0 until cubeN) {
            val col = f.cubes.colors[i]
            cubeInst[j++] = f.cubes.centers[i * 3]
            cubeInst[j++] = f.cubes.centers[i * 3 + 1]
            cubeInst[j++] = f.cubes.centers[i * 3 + 2]
            cubeInst[j++] = ((col shr 16) and 0xFF) / 255f
            cubeInst[j++] = ((col shr 8) and 0xFF) / 255f
            cubeInst[j++] = (col and 0xFF) / 255f
            cubeInst[j++] = f.cubes.sizeM
        }
        run {
            val col = f.droneColorArgb
            val d = f.dronePos
            cubeInst[j++] = d[0]; cubeInst[j++] = d[1]; cubeInst[j++] = d[2]
            cubeInst[j++] = ((col shr 16) and 0xFF) / 255f
            cubeInst[j++] = ((col shr 8) and 0xFF) / 255f
            cubeInst[j++] = (col and 0xFF) / 255f
            cubeInst[j++] = maxOf(0.35f, f.cubes.sizeM * 1.8f)
        }
        f.targetPos?.let { t ->
            val col = f.targetColorArgb
            cubeInst[j++] = t[0]; cubeInst[j++] = t[1]; cubeInst[j++] = t[2]
            cubeInst[j++] = ((col shr 16) and 0xFF) / 255f
            cubeInst[j++] = ((col shr 8) and 0xFF) / 255f
            cubeInst[j++] = (col and 0xFF) / 255f
            cubeInst[j++] = 0.5f
        }
        GLES30.glUseProgram(pCube)
        GLES30.glUniformMatrix4fv(uCubeVP, 1, false, vpF, 0)
        GLES30.glBindVertexArray(vaoCube)
        upload(bufCubeInst, cubeBuf, cubeInst, j)
        GLES30.glDrawArraysInstanced(GLES30.GL_TRIANGLES, 0, 36, j / 7)

        // ---- unknown frontier: instanced cube-edge LINES
        val wireN = f.unknownBoxes.count
        if (wireN > 0) {
            val col = f.unknownBoxes.colorArgb
            var w = 0
            for (i in 0 until wireN) {
                wireInst[w++] = f.unknownBoxes.centers[i * 3]
                wireInst[w++] = f.unknownBoxes.centers[i * 3 + 1]
                wireInst[w++] = f.unknownBoxes.centers[i * 3 + 2]
                wireInst[w++] = ((col shr 16) and 0xFF) / 255f
                wireInst[w++] = ((col shr 8) and 0xFF) / 255f
                wireInst[w++] = (col and 0xFF) / 255f
                wireInst[w++] = f.unknownBoxes.sizeM
            }
            GLES30.glBindVertexArray(vaoWire)
            upload(bufWireInst, wireBuf, wireInst, w)
            GLES30.glLineWidth(1f)
            GLES30.glDrawArraysInstanced(GLES30.GL_LINES, 0, 24, wireN)
        }

        // ---- polylines: LINE_STRIP with uniform colour (thin lines are fine on phone)
        GLES30.glUseProgram(pLine)
        GLES30.glUniformMatrix4fv(uLineVP, 1, false, vpF, 0)
        GLES30.glBindVertexArray(vaoLine)
        for (batch in f.paths) {
            GLES30.glUniform4f(
                uLineColor,
                ((batch.colorArgb shr 16) and 0xFF) / 255f,
                ((batch.colorArgb shr 8) and 0xFF) / 255f,
                (batch.colorArgb and 0xFF) / 255f, 1f
            )
            GLES30.glLineWidth(
                when (batch.kind) { PathKind.Chosen -> 5f; PathKind.Backup -> 4f; PathKind.Candidate -> 2f }
            )
            for (poly in batch.polylines) {
                val n = minOf(poly.size, lineBuf.size)
                System.arraycopy(poly, 0, lineBuf, 0, n)
                upload(bufLine, lineFb, lineBuf, n)
                GLES30.glDrawArrays(GLES30.GL_LINE_STRIP, 0, n / 3)
            }
        }

        // ---- trail: LINE_STRIP with per-vertex fade colour
        val tr = f.trail
        if (tr.count >= 2) {
            var t = 0
            for (i in 0 until tr.count) {
                trailBuf[t++] = tr.positions[i * 3]
                trailBuf[t++] = tr.positions[i * 3 + 1]
                trailBuf[t++] = tr.positions[i * 3 + 2]
                val c = VizColors.trailArgb(tr.fade[i])
                trailBuf[t++] = ((c shr 16) and 0xFF) / 255f
                trailBuf[t++] = ((c shr 8) and 0xFF) / 255f
                trailBuf[t++] = (c and 0xFF) / 255f
                trailBuf[t++] = 1f
            }
            GLES30.glUseProgram(pTrail)
            GLES30.glUniformMatrix4fv(uTrailVP, 1, false, vpF, 0)
            GLES30.glBindVertexArray(vaoTrail)
            upload(bufTrail, trailFb, trailBuf, t)
            GLES30.glLineWidth(2.5f)
            GLES30.glDrawArrays(GLES30.GL_LINE_STRIP, 0, tr.count)
        }
        GLES30.glBindVertexArray(0)

        // ---- watchdog + one quiet log line per 15 s
        val frameMs = (System.nanoTime() - t0) / 1_000_000.0
        val st = statusRef.get()
        budget.note(frameMs, st?.batteryPct, st?.thermal, st?.slipMs)
        sampleWin[sampleN % sampleWin.size] = frameMs.toFloat()
        if (sampleN < sampleWin.size) sampleN++
        val now = System.currentTimeMillis()
        if (now - lastLogMs >= WorldGlView.LOG_EVERY_MS) {
            lastLogMs = now
            val s = sampleWin.copyOfRange(0, maxOf(1, sampleN)).sortedArray()
            Log.i(WorldGlView.TAG, "[world] render med %.1f ms %d cubes".format(s[s.size / 2], cubeN))
            budget.shouldTrip()?.let { Log.w(WorldGlView.TAG, "[world] auto-off: ${it.second}") }
        }
    }

    private fun upload(buf: Int, fb: FloatBuffer, src: FloatArray, n: Int) {
        fb.position(0); fb.limit(n); fb.put(src, 0, n); fb.position(0)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, buf)
        GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, n * 4, fb, GLES30.GL_DYNAMIC_DRAW)
    }

    private fun direct(n: Int): FloatBuffer =
        ByteBuffer.allocateDirect(n * 4).order(ByteOrder.nativeOrder()).asFloatBuffer()

    private fun staticVbo(data: FloatArray): Int {
        val b = direct(data.size).put(data)
        b.position(0)
        val ids = IntArray(1)
        GLES30.glGenBuffers(1, ids, 0)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, ids[0])
        GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, data.size * 4, b, GLES30.GL_STATIC_DRAW)
        return ids[0]
    }

    /** unit-cube corners, same index layout as the raster: index = x*4 + (1-y)*2 + z */
    private fun corner(j: Int) = floatArrayOf(
        (((j shr 2) and 1) * 2 - 1).toFloat(),
        (1 - ((j shr 1) and 1) * 2).toFloat(),
        ((j and 1) * 2 - 1).toFloat()
    )

    private fun cubeVerts(): FloatArray {
        val c = Array(8) { corner(it) }
        val face = intArrayOf(0, 1, 5, 4, 2, 3, 7, 6, 0, 2, 3, 1, 4, 6, 7, 5, 0, 2, 6, 4, 1, 5, 7, 3)
        val out = FloatArray(36 * 3)
        var o = 0
        for (f in 0 until 6) {
            val a = face[f * 4]; val b = face[f * 4 + 1]; val cc = face[f * 4 + 2]; val d = face[f * 4 + 3]
            for (t in intArrayOf(a, b, cc, a, cc, d)) { out[o++] = c[t][0]; out[o++] = c[t][1]; out[o++] = c[t][2] }
        }
        return out
    }

    private fun wireEdges(): FloatArray {
        val c = Array(8) { corner(it) }
        val ea = intArrayOf(0, 2, 4, 6, 0, 1, 4, 5, 0, 1, 2, 3)
        val eb = intArrayOf(1, 3, 5, 7, 2, 3, 6, 7, 4, 5, 6, 7)
        val out = FloatArray(24 * 3)
        var o = 0
        for (e in ea.indices) {
            for (t in intArrayOf(ea[e], eb[e])) { out[o++] = c[t][0]; out[o++] = c[t][1]; out[o++] = c[t][2] }
        }
        return out
    }

    private fun program(vs: String, fs: String): Int {
        val status = IntArray(1)
        fun sh(type: Int, src: String): Int {
            val s = GLES30.glCreateShader(type)
            GLES30.glShaderSource(s, src)
            GLES30.glCompileShader(s)
            GLES30.glGetShaderiv(s, GLES30.GL_COMPILE_STATUS, status, 0)
            if (status[0] == 0) {
                Log.e(WorldGlView.TAG, "shader: ${GLES30.glGetShaderInfoLog(s)}")
            }
            return s
        }
        val p = GLES30.glCreateProgram()
        GLES30.glAttachShader(p, sh(GLES30.GL_VERTEX_SHADER, vs))
        GLES30.glAttachShader(p, sh(GLES30.GL_FRAGMENT_SHADER, fs))
        GLES30.glLinkProgram(p)
        GLES30.glGetProgramiv(p, GLES30.GL_LINK_STATUS, status, 0)
        if (status[0] == 0) {
            Log.e(WorldGlView.TAG, "link: ${GLES30.glGetProgramInfoLog(p)}")
        }
        return p
    }

    companion object {
        private val CUBE_VS = """
            #version 300 es
            uniform mat4 uViewProj;
            layout(location = 0) in vec3 aCorner;
            layout(location = 1) in vec3 iPos;
            layout(location = 2) in vec3 iCol;
            layout(location = 3) in float iScale;
            out vec4 vColor;
            void main() {
                gl_Position = uViewProj * vec4(aCorner * iScale + iPos, 1.0);
                vColor = vec4(iCol, 1.0);
            }
        """.trimIndent()
        private val CUBE_FS = """
            #version 300 es
            precision mediump float;
            in vec4 vColor;
            out vec4 frag;
            void main() { frag = vColor; }
        """.trimIndent()
        private val LINE_VS = """
            #version 300 es
            uniform mat4 uViewProj;
            layout(location = 0) in vec3 aPos;
            void main() { gl_Position = uViewProj * vec4(aPos, 1.0); }
        """.trimIndent()
        private val LINE_FS = """
            #version 300 es
            precision mediump float;
            uniform vec4 uColor;
            out vec4 frag;
            void main() { frag = uColor; }
        """.trimIndent()
        private val TRAIL_VS = """
            #version 300 es
            uniform mat4 uViewProj;
            layout(location = 0) in vec3 aPos;
            layout(location = 1) in vec3 aCol;
            out vec4 vColor;
            void main() { gl_Position = uViewProj * vec4(aPos, 1.0); vColor = vec4(aCol, 1.0); }
        """.trimIndent()
        private val TRAIL_FS = CUBE_FS
    }
}
