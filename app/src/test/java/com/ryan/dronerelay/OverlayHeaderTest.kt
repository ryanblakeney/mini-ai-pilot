package com.ryan.dronerelay

import android.app.Application
import android.content.Context
import android.content.SharedPreferences
import org.junit.Assert.*
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import java.io.File

/**
 * VID-1b: the overlay checkboxes (Settings, remembered) + the k:'ov' header line.
 *  - OverlayChoices: card defaults (world/info/blur ON, depth OFF), header format, prefs round-trip.
 *  - Recorder.overlayLine: the header is the FIRST line of the flight log, absent when unset,
 *    and a supplier that throws can never break recording (same guarantee as the VID-1a hooks).
 *  - FlyHud Settings panel: the four checkboxes exist with the card's default glyph state.
 */
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34], application = Application::class)
class OverlayHeaderTest {
    @org.junit.Before fun cleanSandbox() { File(RuntimeEnvironment.getApplication().getExternalFilesDir(null), "flights").deleteRecursively() }
    private fun prefs(): SharedPreferences = RuntimeEnvironment.getApplication().getSharedPreferences("relay", Context.MODE_PRIVATE)

    @Test fun defaultsMatchTheCard() {
        assertEquals(OverlayChoices(world = true, info = true, depth = false, blur = true), OverlayChoices.DEFAULT)
        assertEquals(OverlayChoices.DEFAULT, OverlayChoices.from(prefs()))   // fresh prefs -> card defaults
    }

    @Test fun headerLineIsStableJsonWithOneZeroPerBox() {
        assertEquals("""{"k":"ov","t":42,"units":"ft/mph","world":1,"info":1,"depth":0,"blur":1}""", OverlayChoices.DEFAULT.headerLine(42))
        assertEquals("""{"k":"ov","t":42,"units":"ft/mph","world":0,"info":0,"depth":1,"blur":0}""", OverlayChoices(false, false, true, false).headerLine(42))
        assertEquals("ft/mph", Units.DISPLAY)   // 0.16.0: the header states the app's display units for the lab renderer
    }

    @Test fun checkboxChoicesAreRememberedInPrefs() {
        val p = prefs()
        p.edit().putBoolean(OverlayChoices.P_WORLD, false).putBoolean(OverlayChoices.P_DEPTH, true).apply()
        assertEquals(OverlayChoices(world = false, info = true, depth = true, blur = true), OverlayChoices.from(p))
        assertEquals("\u2611 blur people", OverlayChoices.label("blur people", true))
        assertEquals("\u2610 AI depth panel", OverlayChoices.label("AI depth panel", false))
    }

    private class Rig {
        val logs = mutableListOf<String>()
        val recorder = Recorder(RuntimeEnvironment.getApplication(), { logs += it }, uploadFile = { true }).apply {
            networkOk = { true }; syncUploads = true }
        fun jsonl(): File = File(RuntimeEnvironment.getApplication().getExternalFilesDir(null), "flights")
            .listFiles { _, n -> n.endsWith(".jsonl") }!!.single()
        fun flightLines(): List<String> = jsonl().readLines().filter { it.isNotBlank() }
    }

    @Test fun headerLineIsTheFirstLineOfTheRecording() {
        val r = Rig()
        r.recorder.overlayLine = { OverlayChoices.DEFAULT.headerLine(123) }
        r.recorder.framesWanted = true          // frames event would otherwise be the first line
        r.recorder.start()
        r.recorder.telemetry(Telemetry(1000L, "test", 0.0, 0.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 90, 0.0, true, 10))
        r.recorder.stop()
        val lines = r.flightLines()
        assertEquals("""{"k":"ov","t":123,"units":"ft/mph","world":1,"info":1,"depth":0,"blur":1}""", lines.first())
        assertTrue(lines.indexOfFirst { it.contains("\"e\":\"frames\"") } > 0)
        assertTrue(lines.indexOfFirst { it.contains("\"k\":\"t\"") } > 0)
    }

    @Test fun noSupplierMeansNoHeaderLine() {
        val r = Rig()
        r.recorder.start(); r.recorder.stop()
        assertTrue(r.flightLines().none { it.contains("\"k\":\"ov\"") })
    }

    @Test fun throwingSupplierCannotBreakRecording() {
        val r = Rig()
        r.recorder.overlayLine = { throw IllegalStateException("prefs exploded") }
        r.recorder.start()
        assertTrue(r.recorder.recording)
        r.recorder.telemetry(Telemetry(1000L, "test", 0.0, 0.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 90, 0.0, true, 10))
        r.recorder.stop()
        assertTrue(r.flightLines().any { it.contains("\"k\":\"t\"") })   // telemetry still recorded, no ov line
        assertTrue(r.flightLines().none { it.contains("\"k\":\"ov\"") })
    }

    @Test fun headerReflectsPrefsAtStartNotAtWiring() {
        val r = Rig()
        val p = prefs()
        r.recorder.overlayLine = { OverlayChoices.from(p).headerLine(7) }
        p.edit().putBoolean(OverlayChoices.P_BLUR, false).apply()   // unticked between wiring and REC start
        r.recorder.start(); r.recorder.stop()
        assertTrue(r.flightLines().first().contains("\"blur\":0"))
        p.edit().clear().apply()
    }

    @Test fun settingsPanelHasTheFourCheckboxesWithCardDefaults() {
        val hud = FlyHud(RuntimeEnvironment.getApplication(), HudActions(
            engage = {}, takeoff = {}, land = {}, rth = {}, stop = {}, record = {}, track = {},
            follow = {}, scan = {}, mode = {}, avoid = {}, boxes = {}, followMinus = {}, followPlus = {},
            calibrate = {}, fenceMinus = {}, fencePlus = {}, connect = {}, map = {}, legacyLayout = {}))
        assertEquals("\u2611 3-D world overlay", hud.panelOvWorldBtn.text.toString())
        assertEquals("\u2611 flight info (ft/mph)", hud.panelOvInfoBtn.text.toString())
        assertEquals("\u2610 AI depth panel", hud.panelOvDepthBtn.text.toString())
        assertEquals("\u2611 blur people", hud.panelOvBlurBtn.text.toString())
    }
}
