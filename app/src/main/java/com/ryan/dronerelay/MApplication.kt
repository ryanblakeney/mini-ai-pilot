package com.ryan.dronerelay

import android.app.Application
import android.content.Context
import android.os.Build
import com.cySdkyc.clx.Helper

/** DJI SDK v4 requires its helper to load the SDK classes before anything else touches them. */
class MApplication : Application() {
    override fun attachBaseContext(base: Context) {
        super.attachBaseContext(base)
        Diag.init(base)
        // NAV1-R rehearsal only: com.cySdkyc.clx.Helper.install() loads arm64-only DJI
        // anti-tamper natives that SIGSEGV under ARM translation on the x86_64 AVD
        // (proven via tombstone_02). Skip the loader on emulator hardware ONLY; on real
        // devices this path is byte-identical to before. The Simulator link path never
        // touches DJI SDK classes (DjiLink is constructed only when the user taps Aircraft).
        if (isEmulatorHardware()) {
            Diag.d("app", "DJI loader skipped on emulator (rehearsal)")
            return
        }
        try { Helper.install(this); Diag.d("app", "Helper.install OK") } catch (e: Throwable) { Diag.d("app", "Helper.install FAILED: " + android.util.Log.getStackTraceString(e)); throw e }
    }

    /** Standard emulator heuristic: Build.HARDWARE is "ranchu"/"goldfish" on Android
     *  emulators (verified on the strix AVD: ro.hardware=ranchu); Build.FINGERPRINT
     *  contains "generic" on AOSP-style emulator images. Real device values match neither. */
    private fun isEmulatorHardware(): Boolean {
        val markers = listOf("ranchu", "goldfish", "generic")
        val hardware = (Build.HARDWARE ?: "").lowercase()
        val fingerprint = (Build.FINGERPRINT ?: "").lowercase()
        return markers.any { hardware.contains(it) || fingerprint.contains(it) }
    }
}
