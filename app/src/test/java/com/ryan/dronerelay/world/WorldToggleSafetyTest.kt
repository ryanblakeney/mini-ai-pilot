package com.ryan.dronerelay.world

import android.app.Application
import android.content.Context
import android.view.View
import com.ryan.dronerelay.FlightLink
import com.ryan.dronerelay.FlyHud
import com.ryan.dronerelay.HudActions
import com.ryan.dronerelay.Mode
import com.ryan.dronerelay.Pilot
import com.ryan.dronerelay.Telemetry
import com.ryan.dronerelay.VelCmd
import com.ryan.dronerelay.WorldCoordinator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.atomic.AtomicInteger

/**
 * SAFETY INVARIANT tests for APP-VIZ V3 (APPVIZ_DESIGN decision 7): toggling the World view, running
 * its replay, or tripping its budget watchdog must NEVER touch the aircraft. The fake link counts every
 * command and records which thread sent it — the world code runs on the main thread and the pilot loop
 * on the "pilot" thread, so a command from anywhere else, or one added by a toggle, fails the test.
 */
private class CountingLink : FlightLink {
    override val name = "counting-fake"
    override var status = "connected"
    override var onTelemetry: ((Telemetry) -> Unit)? = null
    override var onFrame: ((android.graphics.Bitmap) -> Unit)? = null
    override var onLog: ((String) -> Unit)? = null
    override var onSticks: ((Float, Float, Float, Float) -> Unit)? = null

    val commands = AtomicInteger(0)
    val controlOps = AtomicInteger(0)
    val perThread = ConcurrentHashMap<String, Int>()

    private fun countCmd() { commands.incrementAndGet(); perThread.merge(Thread.currentThread().name, 1) { a, b -> a + b } }

    override fun connect() {}
    override fun disconnect() {}
    override fun enableControl(done: (Boolean, String) -> Unit) { controlOps.incrementAndGet(); done(true, "ok") }
    override fun disableControl() { controlOps.incrementAndGet() }
    override fun sendVel(cmd: VelCmd): Boolean { countCmd(); return true }
    override fun sendGroundVel(vn: Float, ve: Float, vd: Float, yawRate: Float): Boolean { countCmd(); return true }
    override fun takeoff(done: (Boolean, String) -> Unit) { countCmd(); done(true, "ok") }
    override fun land(done: (Boolean, String) -> Unit) { countCmd(); done(true, "ok") }
    override fun goHome(done: (Boolean, String) -> Unit) { countCmd(); done(true, "ok") }
    override fun cancelGoHome(done: (Boolean, String) -> Unit) { countCmd(); done(true, "ok") }
}

@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34], application = Application::class)
class WorldToggleSafetyTest {
    private var battery = 100
    private var thermal = 0
    private var slip: Long? = null
    private var fakeNs = 0L
    private val toasts = mutableListOf<String>()
    private lateinit var link: CountingLink
    private lateinit var hud: FlyHud
    private lateinit var coord: WorldCoordinator

    private fun tele() = Telemetry(
        tMs = System.currentTimeMillis(), source = "test", pitch = 0.0, roll = 0.0, yaw = 90.0,
        lat = 30.0, lon = -90.0, altM = 10.0, velN = 0.0, velE = 0.0, velD = 0.0,
        batteryPct = 80, gimbalPitch = 0.0, flying = true, sats = 14,
        homeLat = 30.0, homeLon = -90.0, homeSet = true)

    private fun setup(): Context {
        WorldCoordinator.forceRaster = true
        val ctx = RuntimeEnvironment.getApplication()
        link = CountingLink()
        lateinit var c: WorldCoordinator
        hud = FlyHud(ctx, HudActions(
            engage = {}, takeoff = {}, land = {}, rth = {}, stop = {}, record = {}, track = {},
            follow = {}, scan = {}, mode = {}, avoid = {}, boxes = {}, followMinus = {}, followPlus = {},
            calibrate = {}, fenceMinus = {}, fencePlus = {}, connect = {}, map = {}, legacyLayout = {},
            world = { c.toggle() }))
        hud.setVideo(View(ctx))
        hud.measure(View.MeasureSpec.makeMeasureSpec(832, View.MeasureSpec.EXACTLY), View.MeasureSpec.makeMeasureSpec(750, View.MeasureSpec.EXACTLY))
        hud.layout(0, 0, 832, 750)
        val prefs = ctx.getSharedPreferences("worldsafetytest", Context.MODE_PRIVATE)
        prefs.edit().putBoolean(WorldCoordinator.PREF_REPLAY, true).apply()
        c = WorldCoordinator(ctx, hud, prefs,
            batteryPct = { battery }, thermalStatus = { thermal }, pilotSlipMs = { slip },
            toast = { toasts.add(it) }, nanoTime = { fakeNs })
        coord = c
        return ctx
    }

    /** Engage the real Pilot on the counting link and wait until its loop is actually mid-flight. */
    private fun engagePilotMidFlight(): Pilot {
        val p = Pilot({ }, { })
        p.link = link; p.tele = tele()
        var engaged = false
        p.engage { ok, _ -> engaged = ok }
        assertTrue("fake link engage must succeed", engaged)
        val t0 = System.currentTimeMillis()
        while (link.commands.get() < 5 && System.currentTimeMillis() - t0 < 5000) Thread.sleep(10)
        assertTrue("pilot loop must be mid-flight (commands flowing), got ${link.commands.get()}", link.commands.get() >= 5)
        return p
    }

    @Test fun hundredTogglesMidFlightSendZeroCommands() {
        setup()
        val p = engagePilotMidFlight()
        // quiesce the loop WITHOUT the world code involved (its final STOP/zero commands are pilot's, then the thread ends)
        p.stop("test quiesce")
        while (p.mode != Mode.MANUAL) Thread.sleep(10)
        Thread.sleep(150)
        val baseline = link.commands.get()
        val ctrlBefore = link.controlOps.get()
        repeat(100) { hud.worldBtn.performClick() }
        assertEquals("100 World toggles must send ZERO commands", baseline, link.commands.get())
        assertEquals("World toggles must not touch enable/disableControl either", ctrlBefore, link.controlOps.get())
        assertFalse("an even number of toggles ends OFF", hud.worldOn)
        assertEquals("manual off() never toasts", emptyList<String>(), toasts)
        assertTrue("replay fixture must be loaded by the toggles", (coord.frames?.size ?: 0) >= 30)
    }

    @Test fun worldOnMidFlightAddsNoCommandFromWorldCode() {
        setup()
        val p = engagePilotMidFlight()
        // world ON while the loop keeps flying: every command in this window must come from the pilot thread
        hud.worldBtn.performClick()
        assertTrue(hud.worldOn)
        val before = link.commands.get()
        Thread.sleep(250)
        assertTrue("pilot loop keeps flying while world is ON", link.commands.get() > before)
        hud.worldBtn.performClick()
        assertFalse(hud.worldOn)
        val senders = link.perThread.keys.toSet()
        assertEquals("only the pilot thread may command the link — world code sent nothing", setOf("pilot"), senders)
        p.stop("test end")
    }

    @Test fun budgetAutoOffThermalTurnsOffWithReasonAndToast() {
        setup()
        hud.worldBtn.performClick()
        assertTrue(hud.worldOn)
        thermal = 3   // PowerManager.THERMAL_STATUS_SEVERE (the 0.13.0 thermal source)
        val reason = coord.tickWatchdog()
        assertEquals("thermal severe", reason)
        assertFalse("auto-off must turn the tile OFF", hud.worldOn)
        assertEquals(listOf("World view off: thermal severe"), toasts)
        assertEquals("auto-off must not send a command", 0, link.commands.get())
        assertEquals(0, link.controlOps.get())
    }

    @Test fun budgetAutoOffBatteryAndPilotSlip() {
        setup()
        hud.worldBtn.performClick()
        battery = 10
        assertEquals("battery 10%", coord.tickWatchdog())
        assertFalse(hud.worldOn)

        battery = 100; hud.worldBtn.performClick(); assertTrue(hud.worldOn)
        assertEquals("healthy tick does not trip", null, coord.tickWatchdog())
        slip = 800L   // telemetry age > PILOT_SLIP_TRIP_MS (staleness source: lastTeleWallMs age)
        assertEquals("pilot loop 800ms", coord.tickWatchdog())
        assertFalse(hud.worldOn)
        assertEquals(0, link.commands.get())
    }

    @Test fun thermalLevelMappingFromPowerManagerStatus() {
        assertEquals(ThermalLevel.OFF, WorldCoordinator.thermalLevelOf(0))
        assertEquals(ThermalLevel.SLIGHT, WorldCoordinator.thermalLevelOf(1))
        assertEquals(ThermalLevel.MODERATE, WorldCoordinator.thermalLevelOf(2))
        assertEquals(ThermalLevel.SEVERE, WorldCoordinator.thermalLevelOf(3))
        assertEquals(ThermalLevel.SEVERE, WorldCoordinator.thermalLevelOf(5))
    }

    @Test fun replayDriverNeverTouchesTheLink() {
        setup()
        hud.worldBtn.performClick()
        val frames = coord.frames
        assertNotNull("replay fixture loaded", frames)
        assertTrue(frames!!.isNotEmpty())
        // drive the full log + the loop seam with the fake clock (first step pins the origin at t=0)
        coord.stepReplayForTest()
        fakeNs = (frames.last().tMs + WorldReplayDriver.LOOP_GAP_MS.toLong() + 1) * 1_000_000L
        coord.stepReplayForTest()
        assertNotNull("replay fed the bus", coord.feed.latest())
        assertTrue("the whole log played", (coord.frames?.size ?: 0) >= 30)
        assertEquals("replay code must never command the link", 0, link.commands.get())
        assertEquals(0, link.controlOps.get())
        // watchdog with healthy sources keeps the world ON, still zero commands
        assertEquals(null, coord.tickWatchdog())
        assertTrue(hud.worldOn)
    }
}
