package com.ryan.dronerelay

import android.app.Application
import android.content.Context
import com.cySdkyc.clx.Helper

/** DJI SDK v4 requires its helper to load the SDK classes before anything else touches them. */
class MApplication : Application() {
    override fun attachBaseContext(base: Context) {
        super.attachBaseContext(base)
        Diag.init(base)
        try { Helper.install(this); Diag.d("app", "Helper.install OK") } catch (e: Throwable) { Diag.d("app", "Helper.install FAILED: " + android.util.Log.getStackTraceString(e)); throw e }
    }
}
