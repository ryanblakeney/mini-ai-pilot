package com.ryan.dronerelay

/**
 * What the HUD must make impossible to miss (UI research 2026-11-12):
 *  1. WHO IS FLYING right now (mode annunciation). Aviation human-factors work finds 30-40 % of mode changes go
 *     unnoticed when they are only a small/transient indicator, so this is ONE persistent, colour-coded pill in the
 *     primary field of view, plus a haptic/tone on every change.
 *  2. The worst current problem (alert banner), worst first, instead of '[batt low]' buried in the status text.
 * Pure Kotlin, no Android types, so both are unit-tested.
 */
enum class Who { NO_LINK, PILOT, APP, PC, RETURNING }

data class Annunciation(val who: Who, val label: String, val sim: Boolean) {
    /** ARGB background; text is always white on these (all >= 4.5:1 against white). */
    val color: Int get() = when (who) {
        Who.NO_LINK -> 0xFF5A5A5A.toInt()
        Who.PILOT -> 0xFF3A3F47.toInt()       // calm: the human has the sticks
        Who.APP -> 0xFF0B6E4F.toInt()         // green: the app is flying
        Who.PC -> 0xFF5B2A86.toInt()          // purple: the laptop is flying
        Who.RETURNING -> 0xFFB35C00.toInt()   // amber: automatic return in progress
    }
}

enum class AlertLevel { WARN, DANGER }
data class HudAlert(val level: AlertLevel, val text: String)

object HudState {
    const val BATT_WARN = 35
    const val BATT_DANGER = 25          // matches the in-flight RTH floor
    const val STALE_MS = 2500L

    fun modeLabel(m: Mode) = when (m) {
        Mode.MANUAL -> "MANUAL"; Mode.HOLD -> "HOVER"; Mode.FOLLOW -> "FOLLOW"
        Mode.POLICY -> "AI PILOT"; Mode.SCAN -> "LOOK AROUND"; Mode.ROUTE -> "ROUTE"
    }

    fun annunciate(linkUp: Boolean, appEngaged: Boolean, mode: Mode, pcEngaged: Boolean, goingHome: Boolean, fcSim: Boolean): Annunciation = when {
        !linkUp -> Annunciation(Who.NO_LINK, "NO AIRCRAFT", fcSim)
        goingHome -> Annunciation(Who.RETURNING, "RETURNING HOME", fcSim)
        pcEngaged -> Annunciation(Who.PC, "PC FLYING", fcSim)
        appEngaged -> Annunciation(Who.APP, "APP FLYING · " + modeLabel(mode), fcSim)
        else -> Annunciation(Who.PILOT, "YOU FLY", fcSim)
    }

    /** Worst first. teleAgeMs = wall time since the last telemetry sample (null = never received). */
    const val PHONE_BATT_WARN = 20
    const val PHONE_BATT_DANGER = 10

    /** [phoneBattPct] = the phone's own battery (null unknown); [thermal] = PowerManager thermal status (0 none .. 3 severe, 4+ critical); rthCancelFailed = last RTH-cancel attempt failed and the aircraft may still be climbing. */
    fun alerts(t: Telemetry?, teleAgeMs: Long?, homeDistM: Double?, fenceM: Float, minSats: Int, phoneBattPct: Int? = null, thermal: Int = 0, rthCancelFailed: Boolean = false): List<HudAlert> {
        val out = mutableListOf<HudAlert>()
        if (thermal >= 4) out += HudAlert(AlertLevel.DANGER, "PHONE OVERHEATING · LAND")
        else if (thermal >= 3) out += HudAlert(AlertLevel.WARN, "PHONE HOT · vision slowed")
        if (phoneBattPct != null) {
            if (phoneBattPct <= PHONE_BATT_DANGER) out += HudAlert(AlertLevel.DANGER, "PHONE BATTERY $phoneBattPct%")
            else if (phoneBattPct <= PHONE_BATT_WARN) out += HudAlert(AlertLevel.WARN, "PHONE BATTERY $phoneBattPct%")
        }
        if (teleAgeMs != null && teleAgeMs > STALE_MS) out += HudAlert(AlertLevel.DANGER, "LINK LOST ${teleAgeMs / 1000}s")
        if (t != null) {
            if (t.batteryPct in 0..BATT_DANGER) out += HudAlert(AlertLevel.DANGER, "BATTERY ${t.batteryPct}% · LAND")
            else if (t.batteryPct in 0..BATT_WARN) out += HudAlert(AlertLevel.WARN, "BATTERY ${t.batteryPct}%")
            if (t.sats < minSats) out += HudAlert(AlertLevel.WARN, "WEAK GPS · ${t.sats} sats")
            if (homeDistM != null && fenceM > 0 && homeDistM > 0.85 * fenceM)
                out += HudAlert(if (homeDistM >= fenceM) AlertLevel.DANGER else AlertLevel.WARN, "FENCE ${homeDistM.toInt()}/${fenceM.toInt()} m")
        }
        // Last push on purpose: aircraft-critical DANGERs (BATTERY, LINK LOST, ...) keep the single rendered
        // banner slot; the RTH warning renders only when nothing worse is active (sortedBy is stable).
        if (rthCancelFailed) out += HudAlert(AlertLevel.DANGER, "RTH CANCEL FAILED · STILL CLIMBING?")
        return out.sortedBy { if (it.level == AlertLevel.DANGER) 0 else 1 }
    }
}
