package com.ryan.dronerelay

import android.app.Application
import android.content.Context
import com.cySdkyc.clx.Helper

/** DJI SDK v4 requires its helper to load the SDK classes before anything else touches them. */
class MApplication : Application() {
    override fun attachBaseContext(base: Context) {
        super.attachBaseContext(base)
        Helper.install(this)
    }
}
