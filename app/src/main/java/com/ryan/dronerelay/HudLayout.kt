package com.ryan.dronerelay

import android.content.Context
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.view.Gravity
import android.view.View
import android.widget.*

/** Button plumbing for the HUD. MainActivity wires each of these to its existing (unchanged) methods. */
class HudActions(
    val engage: () -> Unit,
    val takeoff: () -> Unit,
    val land: () -> Unit,
    val rth: () -> Unit,
    val stop: () -> Unit,
    val record: () -> Unit,
    val track: () -> Unit,
    val follow: (Int) -> Unit,
    val scan: () -> Unit,
    val mode: (Mode) -> Unit,
    val avoid: () -> Unit,
    val boxes: () -> Unit,
    val followMinus: () -> Unit,
    val followPlus: () -> Unit,
    val calibrate: () -> Unit,
    val fenceMinus: () -> Unit,
    val fencePlus: () -> Unit,
    val connect: (Boolean) -> Unit,
    val map: () -> Unit,
    val legacyLayout: () -> Unit,
    val devSim: () -> Unit = {},   // S9b: long-press Aircraft opens the props-off FC-simulator bench dialog
)

/**
 * DJI Fly-style full-screen HUD: video underneath, everything else a translucent overlay on top.
 * Never a ScrollView. Text strips are deliberately NOT clickable so taps fall through to the video and
 * Overlay's tap-to-pick keeps working. The big STOP sits bottom-center in the same spot always and is
 * never inside the settings panel. All controls are >=48dp touch targets; labels are white with a shadow
 * on dark scrims.
 */
class FlyHud(ctx: Context, private val actions: HudActions) : FrameLayout(ctx) {
    private val dens = ctx.resources.displayMetrics.density
    private fun dp(v: Int) = Math.round(v * dens)
    private fun dcpf(v: Int) = v * dens

    // --- top bar ---
    val topBar: LinearLayout
    val statusTv: TextView
    val batteryTv: TextView
    val satsTv: TextView
    val signalTv: TextView
    val recDotTv: TextView
    val verTv: TextView
    // --- bottom-left telemetry strip ---
    val telemTv: TextView
    // --- left column (flight verbs) ---
    val leftCol: LinearLayout
    val engageBtn: Button
    val takeoffBtn: Button
    val landBtn: Button
    val rthBtn: Button
    // --- right column (camera / vision) ---
    val rightCol: LinearLayout
    val recBtn: Button
    val trackBtn: Button
    val followBtn: Button
    val scanBtn: Button
    val gearBtn: Button
    val mapBtn: Button
    // --- follow pop-out ---
    val followPopup: LinearLayout
    // --- always-visible STOP ---
    val stopBtn: Button
    // --- who-is-flying pill + alert banner (UI research 2026-11-12) ---
    val modePill: TextView
    val alertTv: TextView
    /** true = Return home needs a press-and-hold (start); false = single tap (cancel an RTH in progress). */
    var rthNeedsHold = true
    private var lastWho: Who? = null
    // --- settings slide-in panel ---
    val panel: FrameLayout
    val panelAvoidBtn: Button
    val panelBoxesBtn: Button
    val panelDistTv: TextView
    val panelFenceTv: TextView
    val simHost: EditText
    val logTv: TextView
    val diagTv: TextView
    val visionTv: TextView
    val panelTelemTv: TextView
    var followPopupOpen = false; private set
    val isPanelOpen: Boolean get() = panel.visibility == VISIBLE

    init {
        setBackgroundColor(Color.BLACK)

        fun shade(v: TextView, size: Float, color: Int = Color.WHITE): TextView {
            v.textSize = size; v.setTextColor(color)
            v.setShadowLayer(3f, 0f, 1f, Color.BLACK)
            v.setLayerType(LAYER_TYPE_SOFTWARE, null)
            return v
        }
        fun strip(t: String, size: Float = 13f) = shade(TextView(ctx), size).apply { text = t; setPadding(dp(5), 0, dp(5), 0) }
        fun round(label: String, sizeDp: Int, onClick: () -> Unit): Button = Button(ctx).apply {
            text = label; textSize = 11f; isAllCaps = false; setTextColor(Color.WHITE); typeface = Typeface.DEFAULT_BOLD
            minWidth = 0; minHeight = 0; setPadding(0, 0, 0, 0)
            background = GradientDrawable().apply {
                shape = GradientDrawable.OVAL; setColor(Color.argb(205, 18, 18, 24))
                setStroke(dp(2), Color.argb(210, 255, 255, 255))
            }
            setShadowLayer(3f, 0f, 1f, Color.BLACK); setLayerType(LAYER_TYPE_SOFTWARE, null)
            setOnClickListener { onClick() }
        }
        fun inCol(col: LinearLayout, b: Button, sizeDp: Int) {
            val lp = LinearLayout.LayoutParams(dp(sizeDp), dp(sizeDp)); lp.setMargins(0, dp(2), 0, dp(2)); col.addView(b, lp)
        }
        fun panelRow(vararg v: View): LinearLayout = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL
            v.forEach { addView(it, LinearLayout.LayoutParams(0, -2, 1f)) }
        }
        fun flat(t: String, onClick: () -> Unit) = Button(ctx).apply { text = t; textSize = 11f; isAllCaps = false; setOnClickListener { onClick() } }

        // ---------- top bar ----------
        topBar = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            setBackgroundColor(Color.argb(205, 0, 0, 0)); setPadding(dp(6), dp(2), dp(6), dp(2))
            layoutParams = LayoutParams(-1, -2, Gravity.TOP)
        }
        statusTv = strip("Drone Relay", 12f).apply { layoutParams = LinearLayout.LayoutParams(0, -2, 1f) }
        batteryTv = strip("--%"); satsTv = strip("GPS --"); signalTv = strip("video --")
        recDotTv = shade(TextView(ctx), 12f, Color.rgb(255, 40, 40)).apply { text = "●"; setPadding(dp(4), 0, 0, 0); visibility = INVISIBLE }
        verTv = strip("v", 8f).apply { setTextColor(Color.argb(200, 220, 220, 220)) }
        verTv.text = "v" + (runCatching { ctx.packageManager.getPackageInfo(ctx.packageName, 0).versionName }.getOrNull() ?: "")
        gearBtn = round("⚙", 48) { openPanel() }
        mapBtn = round("Map", 48) { actions.map() }
        topBar.addView(statusTv); topBar.addView(batteryTv); topBar.addView(satsTv); topBar.addView(signalTv)
        topBar.addView(recDotTv); topBar.addView(verTv); topBar.addView(mapBtn); topBar.addView(gearBtn)
        addView(topBar)

        // ---------- telemetry strip (bottom-left) ----------
        telemTv = shade(TextView(ctx), 14f).apply {
            typeface = Typeface.create(Typeface.MONOSPACE, Typeface.BOLD); text = "H --   D --\nH.S. --  V.S. --"
            setPadding(dp(6), dp(3), dp(8), dp(3)); setBackgroundColor(Color.argb(205, 0, 0, 0))
        }
        run { val lp = LayoutParams(-2, -2, Gravity.BOTTOM or Gravity.START); lp.setMargins(dp(4), 0, 0, dp(6)); addView(telemTv, lp) }

        // ---------- left column ----------
        leftCol = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL; gravity = Gravity.CENTER_VERTICAL
            // symmetric top/bottom margins keep the column centred in the band between the top bar and STOP
            layoutParams = LayoutParams(-2, -2, Gravity.START or Gravity.CENTER_VERTICAL).apply { leftMargin = dp(4); topMargin = dp(44); bottomMargin = dp(44) }
        }
        engageBtn = round("ENGAGE", 64) { actions.engage() }
        takeoffBtn = round("Take off", 64) { }.also { holdToConfirm(it, "Hold to take off") { actions.takeoff() } }
        landBtn = round("Land", 64) { }.also { holdToConfirm(it, "Hold to land") { actions.land() } }
        rthBtn = round("Return home", 64) { }.also { holdToConfirm(it, "Hold to return home", needsHold = { rthNeedsHold }) { actions.rth() } }
        listOf(engageBtn, takeoffBtn, landBtn, rthBtn).forEach { inCol(leftCol, it, 64) }
        addView(leftCol)

        // ---------- right column ----------
        rightCol = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL; gravity = Gravity.CENTER_VERTICAL
            layoutParams = LayoutParams(-2, -2, Gravity.END or Gravity.CENTER_VERTICAL).apply { rightMargin = dp(4); topMargin = dp(44); bottomMargin = dp(44) }
        }
        recBtn = round("Record", 64) { actions.record() }
        trackBtn = round("Track", 64) { actions.track() }
        followBtn = round("Follow", 64) { toggleFollowPopup() }
        scanBtn = round("Look\naround", 64) { actions.scan() }
        listOf(recBtn, trackBtn, followBtn, scanBtn).forEach { inCol(rightCol, it, 64) }
        addView(rightCol)

        // ---------- follow pop-out ----------
        followPopup = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL; visibility = GONE
            setBackgroundColor(Color.argb(180, 18, 18, 24)); setPadding(dp(3), dp(3), dp(3), dp(3))
            layoutParams = LayoutParams(-2, -2, Gravity.END or Gravity.CENTER_VERTICAL).apply { rightMargin = dp(72); topMargin = dp(44); bottomMargin = dp(44) }
        }
        for ((label, cls) in listOf("Person" to 0, "Bike" to 1, "Car" to 2)) {
            val b = round(label, 48) { actions.follow(cls); toggleFollowPopup() }
            val lp = LinearLayout.LayoutParams(dp(48), dp(48)); lp.setMargins(0, dp(2), 0, dp(2)); followPopup.addView(b, lp)
        }
        addView(followPopup)

        // ---------- who-is-flying pill (top centre, always visible) ----------
        modePill = TextView(ctx).apply {
            textSize = 17f; typeface = Typeface.DEFAULT_BOLD; setTextColor(Color.WHITE); gravity = Gravity.CENTER
            setPadding(dp(14), dp(4), dp(14), dp(4)); text = "NO AIRCRAFT"
            background = GradientDrawable().apply { cornerRadius = dp(18).toFloat(); setColor(Color.rgb(90, 90, 90)); setStroke(dp(2), Color.WHITE) }
        }
        run { val lp = LayoutParams(-2, -2, Gravity.TOP or Gravity.CENTER_HORIZONTAL); lp.topMargin = dp(58); addView(modePill, lp) }
        // ---------- alert banner (worst problem first; hidden when all is well) ----------
        alertTv = TextView(ctx).apply {
            textSize = 15f; typeface = Typeface.DEFAULT_BOLD; setTextColor(Color.WHITE); gravity = Gravity.CENTER
            setPadding(dp(12), dp(3), dp(12), dp(3)); visibility = GONE
        }
        run { val lp = LayoutParams(-2, -2, Gravity.TOP or Gravity.CENTER_HORIZONTAL); lp.topMargin = dp(100); addView(alertTv, lp) }

        // ---------- STOP (always visible, same spot, never in a menu) ----------
        stopBtn = Button(ctx).apply {
            text = "STOP"; textSize = 24f; isAllCaps = false; setTextColor(Color.WHITE)
            background = GradientDrawable().apply {
                cornerRadius = dp(12).toFloat(); setColor(Color.rgb(200, 0, 0))
                setStroke(dp(2), Color.argb(200, 255, 255, 255))
            }
            setShadowLayer(3f, 0f, 1f, Color.BLACK); setLayerType(LAYER_TYPE_SOFTWARE, null)
            setOnClickListener { actions.stop() }
        }
        run { val lp = LayoutParams(dp(200), dp(60), Gravity.BOTTOM or Gravity.CENTER_HORIZONTAL); lp.bottomMargin = dp(10); addView(stopBtn, lp) }

        // ---------- settings slide-in panel ----------
        panel = FrameLayout(ctx).apply {
            setBackgroundColor(Color.argb(238, 16, 16, 21)); visibility = GONE
            isClickable = true   // swallows touches so blank panel area does not fall through to the video
            layoutParams = LayoutParams(dp(340), -1, Gravity.END)
            translationX = dcpf(340)
        }
        val panelScroll = ScrollView(ctx)
        val col = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL; setPadding(dp(8), dp(4), dp(8), dp(8)) }
        col.addView(panelRow(shade(TextView(ctx), 15f).apply { text = "Settings"; layoutParams = LinearLayout.LayoutParams(0, -2, 1f) },
            flat("X") { closePanel() }))
        col.addView(panelRow(flat("ENGAGE") { actions.engage() }, flat("Hold") { actions.mode(Mode.HOLD) }, flat("Policy") { actions.mode(Mode.POLICY) }))
        panelAvoidBtn = flat("Avoid: off") { actions.avoid() }
        panelBoxesBtn = flat("Boxes") { actions.boxes() }
        col.addView(panelRow(panelAvoidBtn, panelBoxesBtn))
        panelDistTv = shade(TextView(ctx), 12f).apply { gravity = Gravity.CENTER; text = "-- ft" }
        col.addView(panelRow(flat("-5 ft") { actions.followMinus() }, panelDistTv, flat("+5 ft") { actions.followPlus() }))
        col.addView(flat("Calibrate range") { actions.calibrate() })
        panelFenceTv = shade(TextView(ctx), 12f).apply { gravity = Gravity.CENTER; text = "-- m" }
        col.addView(panelRow(flat("-5 m") { actions.fenceMinus() }, panelFenceTv, flat("+5 m") { actions.fencePlus() }))
        simHost = EditText(ctx).apply { hint = "laptop IP (sim)"; textSize = 12f }
        col.addView(panelRow(flat("Aircraft") { actions.connect(false) }.apply { setOnLongClickListener { actions.devSim(); true } }, flat("Simulator") { actions.connect(true) }))
        col.addView(simHost)
        col.addView(flat("legacy layout") { actions.legacyLayout() })
        visionTv = shade(TextView(ctx), 10f, Color.LTGRAY)
        panelTelemTv = shade(TextView(ctx), 9f, Color.LTGRAY).apply { typeface = Typeface.MONOSPACE }
        diagTv = shade(TextView(ctx), 10f, Color.rgb(160, 220, 160))
        logTv = shade(TextView(ctx), 9f, Color.rgb(190, 190, 190))
        col.addView(visionTv); col.addView(panelTelemTv); col.addView(diagTv); col.addView(logTv)
        panelScroll.addView(col)
        panel.addView(panelScroll, LayoutParams(-1, -1))
        addView(panel)
    }

    /** Press-and-hold confirmation (DJI Fly pattern): the ring fills over HOLD_MS; release early = nothing happens. */
    private fun holdToConfirm(b: Button, hint: String, needsHold: () -> Boolean = { true }, fire: () -> Unit) {
        val ring = b.background as GradientDrawable
        var armed: Runnable? = null
        b.setOnClickListener(null)
        b.setOnTouchListener { v, e ->
            when (e.actionMasked) {
                android.view.MotionEvent.ACTION_DOWN -> {
                    if (!needsHold()) { v.performHapticFeedback(android.view.HapticFeedbackConstants.VIRTUAL_KEY); fire(); return@setOnTouchListener true }
                    ring.setStroke(dp(4), Color.rgb(255, 196, 0))
                    armed = Runnable { armed = null; ring.setStroke(dp(2), Color.argb(210, 255, 255, 255))
                        v.performHapticFeedback(android.view.HapticFeedbackConstants.LONG_PRESS); fire() }
                    v.postDelayed(armed, HOLD_MS)
                }
                android.view.MotionEvent.ACTION_UP, android.view.MotionEvent.ACTION_CANCEL -> {
                    armed?.let { v.removeCallbacks(it); armed = null
                        ring.setStroke(dp(2), Color.argb(210, 255, 255, 255))
                        if (e.actionMasked == android.view.MotionEvent.ACTION_UP) showHint(hint) }
                }
            }
            true
        }
    }

    private fun showHint(t: String) {
        alertTv.text = t; alertTv.setBackgroundColor(Color.rgb(60, 60, 70)); alertTv.visibility = VISIBLE
        alertTv.removeCallbacks(clearHint); alertTv.postDelayed(clearHint, 1500)
    }
    private val clearHint = Runnable { if (alertTv.text.startsWith("Hold to")) alertTv.visibility = GONE }

    /** Who is flying. Returns true when it CHANGED (caller plays the tone/haptic). */
    fun setAnnunciation(a: Annunciation): Boolean {
        modePill.text = if (a.sim) a.label + "  ·  FC-SIM" else a.label
        (modePill.background as GradientDrawable).setColor(a.color.toInt())
        val changed = lastWho != null && lastWho != a.who
        lastWho = a.who
        return changed
    }

    fun setAlerts(list: List<HudAlert>) {
        if (list.isEmpty()) { if (!alertTv.text.startsWith("Hold to")) alertTv.visibility = GONE; return }
        val top = list.first()
        alertTv.text = top.text + if (list.size > 1) "   (+${list.size - 1})" else ""
        alertTv.setBackgroundColor(if (top.level == AlertLevel.DANGER) Color.rgb(198, 40, 40) else Color.rgb(176, 104, 0))
        alertTv.visibility = VISIBLE
    }

    companion object { const val HOLD_MS = 900L }

    /** The video goes underneath everything. */
    fun setVideo(v: View) { addView(v, 0, LayoutParams(-1, -1)) }

    fun toggleFollowPopup() {
        followPopupOpen = !followPopupOpen
        followPopup.visibility = if (followPopupOpen) VISIBLE else GONE
    }

    fun openPanel(animate: Boolean = true) {
        panel.visibility = VISIBLE
        if (animate) {
            if (panel.width > 0) panel.translationX = panel.width.toFloat()
            panel.animate().translationX(0f).setDuration(180).start()
        } else panel.translationX = 0f
    }

    fun closePanel(animate: Boolean = true) {
        if (animate) panel.animate().translationX(dcpf(340)).setDuration(180).withEndAction { panel.visibility = GONE }.start()
        else { panel.translationX = dcpf(340); panel.visibility = GONE }
    }
}
