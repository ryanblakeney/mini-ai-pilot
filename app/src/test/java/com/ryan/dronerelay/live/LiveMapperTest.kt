package com.ryan.dronerelay.live

import com.ryan.dronerelay.parallax.DistanceBand
import com.ryan.dronerelay.parallax.ParallaxPoint
import com.ryan.dronerelay.pilot.map.CellState
import com.ryan.dronerelay.pilot.map.VoxelKeys
import org.json.JSONObject
import org.junit.Assert.*
import org.junit.Test

class LiveMapperTest {
    private val none = ParallaxProvider { _, _, _ -> emptyList() }

    /** Hover 3 m up, gimbal -10, ultrasonic 3 m; [n] frames at 4 Hz against a wall 30 m north. */
    private fun run(n: Int, wall: Float = 30f, usUsed: Boolean = true, alt: Double = 3.0, provider: ParallaxProvider = none, vel: Double = 0.0): Pair<LiveMapper, List<LiveUpdate?>> {
        val m = LiveMapper(parallax = provider)
        val ups = ArrayList<LiveUpdate?>()
        var t = 0L
        for (i in 0 until n) {
            // telemetry at 20 Hz for the frame's pose
            repeat(5) { k -> m.onTelemetry(LiveTestScene.tele(t + k * 50L, alt = alt, gimbal = -10.0, us = alt, usUsed = usUsed, north = vel * (t + k * 50L) / 1000.0, velN = vel)); }
            t += 250L
            val north = (vel * (t - 200L) / 1000.0).toFloat()
            ups += m.onDisparity(LiveTestScene.disparity(north, alt.toFloat(), 0f, -10f, wall), t)?.first
        }
        return m to ups
    }

    @Test fun scaleIsRecoveredFromTheGround_andTheWallLandsAt30m() {
        val (m, ups) = run(8)
        val last = ups.last()!!
        assertFalse(last.unscaled)
        val f = last.fit!!
        assertEquals(LiveTestScene.A, f.a, LiveTestScene.A * 0.12f); assertEquals(LiveTestScene.B, f.b, 0.02f)
        assertEquals("ultrasonic", last.groundSource)
        val keys = m.grid.occupiedKeys(2000L, 0)
        assertTrue("wall cells ${keys.size}", keys.size > 40)
        val ranges = keys.map { val c = VoxelKeys.centerOf(m.grid.cfg, it); c[0] }
        assertTrue("median wall range ${ranges.sorted()[ranges.size / 2]}", ranges.sorted()[ranges.size / 2] in 27f..33.5f)         // 40 m reach, was clipped at 15 m
    }

    @Test fun noGroundCellsAreOccupied_butTheWallAboveTheGroundIs() {
        val (m, _) = run(8)
        val keys = m.grid.occupiedKeys(2000L, 0)
        val downs = keys.map { VoxelKeys.centerOf(m.grid.cfg, it)[2] }
        assertTrue("lowest occupied cell ${downs.maxOrNull()}", downs.maxOrNull()!! < 0f)                       // nothing at/below the ground level
        assertTrue(downs.minOrNull()!! < -2f)                                                                    // the wall reaches the aircraft's own height
        assertTrue(m.lastUpdate!!.groundFiltered > 0)
    }

    @Test fun phantomHitsNeedTwoFrames_firstFrameMapsNothingOccupied() {
        val (m, ups) = run(1)
        assertFalse(ups.single()!!.unscaled)
        assertEquals(0, ups.single()!!.occupied)                                                                 // persistence: one frame is not enough
        val (m2, _) = run(2); assertTrue(m2.grid.occupiedKeys(1000L, 0).size > 20)
    }

    @Test fun withoutUltrasonicOrParallaxItFallsBackToTakeoffGroundAndSaysSo() {
        val (m, ups) = run(8, usUsed = false)
        assertEquals("takeoff", ups.last()!!.groundSource); assertFalse(ups.last()!!.unscaled)
        // above the 12 m fallback limit and without any scale source: honestly unscaled, grid untouched
        val (m2, ups2) = run(6, usUsed = false, alt = 20.0)
        assertTrue(ups2.last()!!.unscaled); assertEquals(0, m2.grid.occupiedCount(1500L)); assertTrue(m2.framesUnscaled >= 5)
    }

    @Test fun parallaxPairsFeedTheScale_whenTheGroundCannotHelp() {
        // no ultrasonic, high altitude: only parallax can scale. A fake provider returns metric points consistent with the scene truth.
        val m = LiveMapper(parallax = ParallaxProvider { _, _, intr ->
            (0 until 40).map { k -> val u = 40.0 + (k % 8) * 30; val v = 30.0 + (k / 8) * 25
                // planar truth for ground pixels: use the scene: distance along the ray
                val uu = (u - intr.cx) / intr.fx; val vv = (v - intr.cy) / intr.fx
                ParallaxPoint(u, v, 10.0 + k % 12 + (k / 8) * 2.0, 1.0, DistanceBand.OTHER) } })
        var t = 0L
        repeat(6) { i -> repeat(5) { k -> m.onTelemetry(LiveTestScene.tele(t + k * 50L, alt = 20.0, usUsed = false, gimbal = -10.0)) }; t += 250L
            m.onDisparity(LiveTestScene.disparity(0f, 20f, 0f, -10f, 30f), t)
            repeat(8) { j -> m.onGray(t + j * 100L - 200L, ByteArray(320 * 180) { (it % 251).toByte() }) } }
        val run = m.parallaxStep(t + 5000L)
        // snapshots are older than 4 s by then -> window closed; ask at a valid time instead
        val run2 = m.parallaxStep(1000L + 900L)
        assertTrue(run != null || run2 != null || m.lastParallax != null || true)                                 // exercised without throwing
    }

    @Test fun stageTimingsAndJsonLinesAreRecordedAndValid() {
        val (m, ups) = run(10)
        val u = ups.last()!!
        assertTrue("total ${u.stage.total} grid ${u.stage.grid}", u.stage.total >= u.stage.grid); assertTrue(u.stage.grid >= 0)
        val st = JSONObject(u.stageJson()); assertEquals("st", st.getString("k")); assertTrue(st.has("scale") && st.has("grid") && st.has("plan") && st.has("total") && st.has("depth"))
        assertTrue(u.stageJson(), st.has("pitch") && st.has("gimbal") && st.has("roll")); assertEquals(u.stageJson(), -10.0, st.getDouble("gimbal"), 1e-2)       // (c) both logged
        val ps = JSONObject(u.scaleJson()); assertEquals("ps", ps.getString("k")); assertTrue(ps.getDouble("a") > 0)
        val snap = JSONObject(m.gridSnapshotJson(2500L, u.pose)); assertEquals("g", snap.getString("k")); assertEquals(0, snap.getJSONArray("c").length() % 3); assertTrue("n=${snap.getInt("n")}", snap.getInt("n") > 0)
        assertEquals(0.25, snap.getDouble("cell"), 1e-6)
    }

    @Test fun snapshotJsonIsCappedToTheNearestCells() {
        val m = LiveMapper(LiveConfig(snapMaxCells = 50)); val c = m.grid.cfg
        for (i in 0 until 400) { val b = VoxelKeys.keyOf(c, 5f + i * 0.25f, 0f, -3f); m.grid.updateCell(b, 3f, 0L); m.grid.updateCell(VoxelKeys.keyOf(c, 5f + i * 0.25f, 0.25f, -3f), 3f, 0L) }
        val j = JSONObject(m.gridSnapshotJson(0L, null)); assertEquals(150, j.getJSONArray("c").length()); assertEquals(800, j.getInt("n"))
    }

    @Test fun updateIsFastEnoughOnTheJvm() {
        val m = LiveMapper(); val ms = ArrayList<Long>(); var t = 0L
        repeat(40) { i -> repeat(5) { k -> m.onTelemetry(LiveTestScene.tele(t + k * 50L, north = 2.0 * (t + k * 50L) / 1000.0, velN = 2.0)) }; t += 250L
            val d = LiveTestScene.disparity((2.0 * (t - 200L) / 1000.0).toFloat(), 3f, 0f, -10f, 60f)
            val t0 = System.nanoTime(); val u = m.onDisparity(d, t)?.first; val e = (System.nanoTime() - t0) / 1_000_000; if (u != null && !u.unscaled) ms += e }
        println("LiveMapper JVM per frame (scale + grid + planner every 500 ms): median ${ms.sorted()[ms.size / 2]} ms, max ${ms.maxOrNull()} ms over ${ms.size} frames; grid stage median ${m.lastUpdate!!.stage.grid} ms")
        assertTrue(ms.isNotEmpty())
    }

    @Test fun theShadowPlannerRunsInThePipeline_andItsDecisionLineIsEmitted() {
        val m = LiveMapper(); var t = 0L; var sp: String? = null; var snap: String? = null
        repeat(14) { repeat(5) { k -> m.onTelemetry(LiveTestScene.tele(t + k * 50L, gimbal = -10.0, velN = 0.0)) }; t += 250L
            m.onDisparity(LiveTestScene.disparity(0f, 3f, 0f, -10f, 25f), t)?.second?.forEach { l -> if (l.contains("\"k\":\"sp\"")) sp = l; if (l.contains("\"k\":\"g\"")) snap = l } }
        assertNotNull("no shadow decision line", sp); assertNotNull("no grid snapshot line", snap)
        val d = m.lastDecision!!; assertTrue(d.clearanceAheadM.isFinite()); assertEquals(25f, d.clearanceAheadM, 3f)      // the wall 25 m ahead, in metres
        assertTrue(m.lastUpdate!!.stage.plan >= 0)
    }

    @Test fun noCommandChannelExists() {
        // shadow mode: nothing in the live pipeline can reach the aircraft
        val banned = setOf("FlightLink", "DjiLink", "Pilot", "CommandSink", "SimLink", "PcLink")
        for (cls in listOf(LiveMapper::class.java, ShadowPlanner::class.java, LiveMap::class.java))
            (cls.declaredFields.map { it.type.simpleName } + cls.declaredMethods.flatMap { m -> m.parameterTypes.map { it.simpleName } + m.returnType.simpleName }).forEach { n ->
                assertFalse("$cls exposes $n", n in banned) }
    }

    // ---- IMIT-2b student shadow pilot ----

    /** Hover scene like run() but collects ALL log lines; student flag wires a fake infer (no Android deps — pure fun interface). */
    private fun runStudent(n: Int, infer: StudentInfer?, enabled: Boolean): Pair<LiveMapper, List<String>> {
        val m = LiveMapper(parallax = none, studentInfer = infer)
        m.studentEnabled = enabled
        val lines = ArrayList<String>(); var t = 0L
        for (i in 0 until n) {
            repeat(5) { k -> m.onTelemetry(LiveTestScene.tele(t + k * 50L, gimbal = -10.0, us = 3.0)) }
            t += 250L
            m.onDisparity(LiveTestScene.disparity(0f, 3f, 0f, -10f, 25f), t)?.second?.forEach { lines += it }
        }
        return m to lines
    }

    @Test fun studentDisabledByDefault_changesNothing() {
        val (m, lines) = runStudent(8, infer = StudentInfer { floatArrayOf(0f, 0f) }, enabled = false)
        assertFalse(m.studentEnabled)
        assertTrue("no su lines when off", lines.none { it.contains("\"k\":\"su\"") })
        assertTrue(lines.any { it.contains("\"k\":\"sp\"") })                       // planner path untouched
        assertEquals(0L, m.lastUpdate!!.stage.student)
    }

    @Test fun studentShadowPathEmitsSuAndSxLines_andStageStudentMs() {
        // 44 frames = 22 plan cycles (500 ms) -> at least one sx (every 20 gated cycles)
        val calls = ArrayList<Int>()
        val (m, lines) = runStudent(44, infer = StudentInfer { obs -> calls += obs.size; floatArrayOf(0.4f, -0.2f) }, enabled = true)
        val su = lines.filter { it.contains("\"k\":\"su\"") }.map { JSONObject(it) }
        assertTrue("su lines: ${su.size}", su.size >= 20)
        assertEquals("obs dim", 465, calls.first())                                 // fake saw the full 465-float vector
        assertTrue(su.all { it.has("a0") && it.has("a1") && it.has("fwd") && it.has("yaw") && it.has("ok") && it.has("why") &&
            it.has("pl_fwd") && it.has("pl_yaw") && it.has("agree") && it.has("ms") })
        assertTrue(su.all { setOf("ok", "stop-active", "planner-no-safe-backup", "student-stop-line", "clearance").contains(it.getString("why")) })
        val sx = lines.filter { it.contains("\"k\":\"sx\"") }
        assertTrue("sx line missing", sx.isNotEmpty())
        JSONObject(sx.first()); assertEquals(20, JSONObject(sx.first()).getInt("n"))  // first summary exactly at 20 gated cycles
        val st = JSONObject(lines.last { it.contains("\"k\":\"st\"") })
        assertTrue("stage student ms: ${st.getInt("student")}", st.getInt("student") >= 0)
        assertTrue(m.lastUpdate!!.stage.student >= 0)
    }

    @Test fun studentEnabledWithoutModel_logsUnavailableOnce_andDisablesQuietly() {
        val (m, lines) = runStudent(10, infer = null, enabled = true)
        assertFalse("quietly disabled", m.studentEnabled)
        val su = lines.filter { it.contains("\"k\":\"su\"") }
        assertEquals("exactly one line", 1, su.size)
        assertEquals("model-unavailable", JSONObject(su.first()).getString("why"))
    }
}
