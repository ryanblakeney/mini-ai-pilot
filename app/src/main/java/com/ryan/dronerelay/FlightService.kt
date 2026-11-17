package com.ryan.dronerelay

import com.ryan.dronerelay.live.LiveMap
import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.os.Build
import android.os.Handler
import android.os.IBinder
import android.os.Looper
import android.os.PowerManager

/**
 * Keeps a flight going while the app is NOT on screen (Ryan 2026-11-15: "run in the background").
 * A foreground service (pinned notification) stops Android freezing/killing the process, a partial wake lock keeps the
 * 20 Hz pilot thread running with the screen off, and the notification's STOP button replaces the volume-key STOP that
 * only works on screen. It polls [active] every second and removes itself once nothing is flying.
 */
class FlightService : Service() {
    companion object {
        const val CH = NotifPolicy.CHANNEL; const val ID = NotifPolicy.ID; const val INFO_ID = 4712; const val ACTION_STOP = "com.ryan.dronerelay.STOP"
        /** Set by MainActivity: flight-related state (linked / engaged / recording / armed / taking off). Uploads are added here. */
        @Volatile var active: () -> Boolean = { false }
        @Volatile var flightState: () -> AppLifecycle.State = { AppLifecycle.State(false, false, false) }
        private fun state(): AppLifecycle.State = runCatching { flightState() }.getOrDefault(AppLifecycle.State(false, false, false)).copy(uploading = Uploads.serviceWanted())
        /** Set by MainActivity: one-line status for the notification. */
        @Volatile var status: () -> String = { "" }
        /** Set by MainActivity: the same STOP as the red button. */
        @Volatile var stop: () -> Unit = {}
        /** 0.13.19-field: does the CPU need to stay awake (flying / recording / uploading)? Light otherwise. */
        @Volatile var needsWake: () -> Boolean = { true }
        /** 0.13.19-field: app swiped away / task removed: leave the aircraft safe (zero + release), close the recording. */
        @Volatile var onTaskGone: () -> Unit = {}
        /** True while the service instance exists: uploads/recording kicks must not re-start it (each start would re-post the notification). */
        @Volatile var running = false
        fun start(ctx: Context): Result<Unit> = runCatching {
            if (running) return@runCatching
            val i = Intent(ctx, FlightService::class.java)
            if (Build.VERSION.SDK_INT >= 26) ctx.startForegroundService(i) else ctx.startService(i)
        }.onFailure { Diag.d("bg", "flight service start failed: $it") }
        fun end(ctx: Context) { runCatching { ctx.stopService(Intent(ctx, FlightService::class.java)) } }
        /** 0.13.18-field: a one-off heads-up notification (route done, autopilot holding). Never throws. */
        fun notifyInfo(ctx: Context, title: String, text: String) { runCatching {
            // One-off EVENT notification (route done / autopilot holding): rare, never fired by uploads. Own channel so the service
            // channel can stay LOW; id fixed so repeats replace instead of stacking.
            val nm = ctx.getSystemService(NOTIFICATION_SERVICE) as NotificationManager
            if (Build.VERSION.SDK_INT >= 26 && nm.getNotificationChannel(NotifPolicy.ALERT_CHANNEL) == null)
                nm.createNotificationChannel(NotificationChannel(NotifPolicy.ALERT_CHANNEL, "Flight alerts", NotificationManager.IMPORTANCE_HIGH))
            val open = PendingIntent.getActivity(ctx, 2, Intent(ctx, MainActivity::class.java).addFlags(Intent.FLAG_ACTIVITY_SINGLE_TOP),
                PendingIntent.FLAG_UPDATE_CURRENT or PendingIntent.FLAG_IMMUTABLE)
            val b = if (Build.VERSION.SDK_INT >= 26) Notification.Builder(ctx, NotifPolicy.ALERT_CHANNEL) else @Suppress("DEPRECATION") Notification.Builder(ctx)
            nm.notify(INFO_ID, b.setSmallIcon(android.R.drawable.ic_dialog_alert).setContentTitle(title).setContentText(text)
                .setAutoCancel(true).setContentIntent(open).build())
        }.onFailure { Diag.d("bg", "info notification failed: $it") } }
    }

    private val h = Handler(Looper.getMainLooper())
    private var idlePolls = 0
    private var wake: PowerManager.WakeLock? = null
    private val governor = NotifPolicy.Governor()
    private var fgStarted = false

    override fun onBind(i: Intent?): IBinder? = null

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        if (intent?.action == ACTION_STOP) {
            Diag.d("bg", "STOP from notification")
            runCatching { stop() }; stopSelf(); return START_NOT_STICKY
        }
        ensureChannel()
        running = true
        LiveMap.start()                     // INT-1: the live 3-D map (shadow planner only) runs under the service, so it survives app switches
        if (!fgStarted) startFg()          // a repeat start (every upload kick) must NOT re-post the notification
        updateWake()
        Uploads.kick(this)                  // 0.13.20-field: the upload worker runs inside this foreground service
        Diag.d("bg", "flight continues in the background (notification STOP available)")
        h.removeCallbacks(poll); h.postDelayed(poll, 1000)
        return START_NOT_STICKY
    }

    private var fgTypes: Set<AppLifecycle.FgType> = emptySet()
    private fun text() = AppLifecycle.notificationText(state(), maxOf(0, Uploads.left), runCatching { status() }.getOrDefault(""))
    /** Foreground with the right type: connectedDevice for flight, dataSync for uploads (declared in the manifest). */
    /** LOW importance, no sound, no vibration, no badge. The old HIGH "flight" channel is removed (an app cannot lower an existing channel). */
    private fun ensureChannel() {
        if (Build.VERSION.SDK_INT < 26) return
        val nm = getSystemService(NOTIFICATION_SERVICE) as NotificationManager
        runCatching { if (nm.getNotificationChannel(NotifPolicy.OLD_CHANNEL) != null) nm.deleteNotificationChannel(NotifPolicy.OLD_CHANNEL) }
        if (nm.getNotificationChannel(CH) == null) nm.createNotificationChannel(NotificationChannel(CH, "Flight / uploads (silent)", NotificationManager.IMPORTANCE_LOW).apply {
            setSound(null, null); enableVibration(false); enableLights(false); setShowBadge(false) })
    }

    private fun startFg() {
        val types = AppLifecycle.serviceTypes(state())
        fgTypes = types; fgStarted = true
        val first = governor.tick(state(), text(), System.currentTimeMillis())   // records the first post (startForeground below IS it)
        if (Build.VERSION.SDK_INT >= 29) {
            var t = 0
            if (AppLifecycle.FgType.CONNECTED_DEVICE in types) t = t or android.content.pm.ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE
            if (AppLifecycle.FgType.DATA_SYNC in types) t = t or android.content.pm.ServiceInfo.FOREGROUND_SERVICE_TYPE_DATA_SYNC
            runCatching { startForeground(ID, build(text()), t) }.onFailure { Diag.d("bg", "startForeground(type) failed: $it"); startForeground(ID, build(text())) }
        } else startForeground(ID, build(text()))
    }

    /** Wake lock only while something must run with the screen off (keeps the service light otherwise). */
    private fun updateWake() {
        val need = runCatching { needsWake() }.getOrDefault(true) || Uploads.busyNow()
        if (need && wake == null) wake = (getSystemService(POWER_SERVICE) as PowerManager)
            .newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "dronerelay:flight").apply { setReferenceCounted(false); acquire(60 * 60 * 1000L) }
        else if (!need && wake != null) { runCatching { wake?.release() }; wake = null }
    }

    override fun onTaskRemoved(rootIntent: Intent?) {
        Diag.d("bg", "task removed (swiped away): leaving the aircraft safe")
        runCatching { onTaskGone() }
        super.onTaskRemoved(rootIntent)
    }

    private val poll = object : Runnable { override fun run() {
        if (!runCatching { active() }.getOrDefault(false) && !Uploads.serviceWanted()) { Diag.d("bg", "nothing linked, running or uploading - service off"); stopSelf(); return }
        updateWake()
        if (AppLifecycle.serviceTypes(state()) != fgTypes) startFg()             // flight <-> upload-only: re-declare the type
        if (Uploads.left > 0 && !Uploads.busyNow() && ++idlePolls % 60 == 0) Uploads.kick(this@FlightService)   // queue blocked: retry every ~60 s while we are up
        // ONE notification, updated in place: state changes at once, text-only changes (Uploading n files ticking down) at most every 30 s
        governor.tick(state(), text(), System.currentTimeMillis())?.let { (getSystemService(NOTIFICATION_SERVICE) as NotificationManager).notify(ID, build(it.text)) }
        h.postDelayed(this, 1000)
    } }

    /** The service notification, from [NotifPolicy.spec]: quiet by construction (LOW channel, no sound/vibration, only-alert-once). */
    private fun build(text: String): Notification {
        val sp = NotifPolicy.spec(NotifPolicy.kind(state()), text)
        val flags = PendingIntent.FLAG_UPDATE_CURRENT or PendingIntent.FLAG_IMMUTABLE
        val open = PendingIntent.getActivity(this, 0, Intent(this, MainActivity::class.java).addFlags(Intent.FLAG_ACTIVITY_SINGLE_TOP), flags)
        val stopPi = PendingIntent.getService(this, 1, Intent(this, FlightService::class.java).setAction(ACTION_STOP), flags)
        val b = if (Build.VERSION.SDK_INT >= 26) Notification.Builder(this, CH) else @Suppress("DEPRECATION") Notification.Builder(this)
        return b.setSmallIcon(android.R.drawable.ic_menu_mylocation)
            .setContentTitle(sp.title).setContentText(sp.text)
            .setOnlyAlertOnce(sp.onlyAlertOnce).setOngoing(sp.ongoing).setCategory(Notification.CATEGORY_SERVICE)
            .setContentIntent(open)
            .addAction(Notification.Action.Builder(null, "STOP - give control to remote", stopPi).build())
            .build()
    }

    override fun onDestroy() { LiveMap.stop(); running = false; h.removeCallbacks(poll); runCatching { wake?.release() }; wake = null; super.onDestroy() }
}
