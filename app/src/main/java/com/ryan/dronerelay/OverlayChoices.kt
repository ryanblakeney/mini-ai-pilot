package com.ryan.dronerelay

import android.content.SharedPreferences

/**
 * VID-1b: the overlay checkboxes in Settings (remembered in prefs), logged as the recording header line
 * so the lab renderer (VID-2) knows what this recording was asked to show.
 * The phone does NOT paint any of these onto the recorded frames — the header states intent for the lab:
 *   world = 3-D world overlay, info = flight info (ft/mph), depth = AI depth panel, blur = blur people.
 * Card defaults: [x] world [x] info [ ] depth [x] blur.
 */
data class OverlayChoices(val world: Boolean, val info: Boolean, val depth: Boolean, val blur: Boolean) {
    /** Header line for the flight log (first line, k:'ov'): 1/0 per checkbox, phone time in t,
     *  and the display units (VID-1: "ft/mph" — the lab renderer draws flight info in these units). */
    fun headerLine(t: Long): String =
        """{"k":"ov","t":$t,"units":"${Units.DISPLAY}","world":${if (world) 1 else 0},"info":${if (info) 1 else 0},"depth":${if (depth) 1 else 0},"blur":${if (blur) 1 else 0}}"""

    companion object {
        /** Checkbox glyph + label for the Settings panel (same wording as the VID-1 card). */
        fun label(name: String, on: Boolean): String = (if (on) "\u2611 " else "\u2610 ") + name

        // prefs keys (same flat style as "camrec" / "recframes"); defaults per the card.
        const val P_WORLD = "ovWorld"
        const val P_INFO = "ovInfo"
        const val P_DEPTH = "ovDepth"
        const val P_BLUR = "ovBlur"

        val DEFAULT = OverlayChoices(true, true, false, true)

        fun from(prefs: SharedPreferences): OverlayChoices = OverlayChoices(
            prefs.getBoolean(P_WORLD, DEFAULT.world),
            prefs.getBoolean(P_INFO, DEFAULT.info),
            prefs.getBoolean(P_DEPTH, DEFAULT.depth),
            prefs.getBoolean(P_BLUR, DEFAULT.blur),
        )
    }
}
