package com.ryan.dronerelay

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.graphics.RectF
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
    val devSim: () -> Unit = {},   // S9b: props-off FC-simulator bench dialog (button in Settings + long-press Aircraft)
    val tacHud: () -> Unit = {},   // tactical HUD on/off (Settings > Display)
    val recFrames: () -> Unit = {},   // REC-1: record camera frames + synced pose (Settings > Display)
    val camRec: () -> Unit = {},      // VID-1a: "Drone camera: record video on the drone" toggle (Settings, prefs "camrec", default ON)
    val droneVideos: () -> Unit = {}, // VID-1c: "Drone videos" screen — onboard SD clips, Send to lab (Wi-Fi only by default)
    val ovWorld: () -> Unit = {},     // VID-1b: overlay checkbox "3-D world overlay" (Settings, prefs "ovWorld", default ON)
    val ovInfo: () -> Unit = {},      // VID-1b: overlay checkbox "flight info (ft/mph)" (Settings, prefs "ovInfo", default ON)
    val ovDepth: () -> Unit = {},     // VID-1b: overlay checkbox "AI depth panel" (Settings, prefs "ovDepth", default OFF)
    val ovBlur: () -> Unit = {},      // VID-1b: overlay checkbox "blur people" (Settings, prefs "ovBlur", default ON)
    val autopilot: () -> Unit = {},
    val framesMobile: () -> Unit = {},
    val battery: () -> Unit = {},
    val worldView: () -> Unit = {},    // INT-1: World view overlay on/off (default off)
    val liveMap: () -> Unit = {},      // INT-1: live 3-D map pipeline on/off (default on)      // 0.13.20-field: open the battery-optimisation page // 0.13.19-field: "Upload frames on mobile data" toggle (Settings > Display)   // 0.13.18-field: ONE big AUTOPILOT button (real aircraft, airborne) -> chooser -> arm + engage + mode
    val gimbalPreset: (Int) -> Unit = {},   // 0.15.0-scale: gimbal-only preset buttons (0 / FLIGHT_DEG -15 deg). HARD RULE: this hook may never reach a flight-control call.
    val newSegment: () -> Unit = {},        // 0.15.0-scale: capture checklist "New segment"
    val checks: () -> Unit = {},            // 0.15.2: PRE-FLIGHT checks screen (display + ground-only compass calibration)
)

/** Line icons drawn in code (no drawable resources in this project). All drawn in a 24-unit box. */
enum class HudIcon { ENGAGE, TAKEOFF, LAND, HOME, FOLLOW, TRACK, SCAN, RECORD, MAP, SETTINGS, VIDEO, DOWNLOAD, CLOUD, CHECK, PAUSE, SKIP }

/**
 * Controller-safe zones (Ryan 2026-11-13, Mavic Mini remote): the remote's body grips the phone along its TOP edge, so the
 * top strip, the top corners and the upper part of both side edges cannot be pressed. Nothing touchable may sit there;
 * HudRenderTest enforces it at both Fold 7 screen sizes.
 */
object HudZones {
    const val TOP_BLOCK_DP = 64          // no touch target above this line
    const val SIDE_BLOCK_DP = 72         // ...nor this close to the left/right edge in the upper half
    fun allowed(l: Int, t: Int, r: Int, b: Int, w: Int, h: Int): Boolean {
        if (t < TOP_BLOCK_DP) return false
        if (t < h / 2 && (l < SIDE_BLOCK_DP || r > w - SIDE_BLOCK_DP)) return false
        return l >= 0 && r <= w && b <= h
    }
}

/** The one 'active' blue used by Track / Add: on / Offline: on tiles. */
private val ACTIVE_BLUE = Color.rgb(25, 110, 190)

/**
 * One HUD control: a rounded-square glass tile with a line icon and a small caps label. MainActivity keeps setting the
 * plain text it always set ("Record: ON", "ENGAGED: FOLLOW", "Cancel return"...); the tile turns that into a short label
 * plus an active colour, so no caller had to change. The background stays a GradientDrawable (hold-to-confirm recolours
 * its stroke).
 */
class HudButton(ctx: Context, private val icon: HudIcon?, private val baseLabel: String) : Button(ctx) {
    private val dens = ctx.resources.displayMetrics.density
    private val bg = GradientDrawable().apply { cornerRadius = 14 * dens }
    private val iconPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE; strokeWidth = 2f * dens; strokeCap = Paint.Cap.ROUND; strokeJoin = Paint.Join.ROUND; color = Color.WHITE
    }
    private val fillPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val labelPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.argb(230, 255, 255, 255); textAlign = Paint.Align.CENTER; textSize = 9.5f * dens
        typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD); letterSpacing = 0.06f
    }
    private val path = Path()
    private var ready = false   // TextView's constructor calls the hooks below before these fields exist

    init {
        ready = true
        text = baseLabel; isAllCaps = false; minWidth = 0; minHeight = 0; setPadding(0, 0, 0, 0)
        setTextColor(Color.TRANSPARENT)          // the tile draws its own label in onDraw
        background = bg; restyle()
        contentDescription = baseLabel
    }

    /** (short label, active colour or null) from whatever text MainActivity set. */
    fun display(): Pair<String, Int?> {
        val raw = text?.toString() ?: ""
        val on = raw.contains(": ON") || raw.startsWith("ENGAGED")
        return when {
            raw.startsWith("ENGAGED") -> "ENGAGED" to Color.rgb(11, 130, 88)
            raw.startsWith("ENGAGE") -> "ENGAGE" to null
            raw.startsWith("Record") -> ("RECORD" + if (raw.contains("(+f)")) " +f" else "") to (if (on) Color.rgb(200, 30, 30) else null)
            raw.startsWith("Track") -> "TRACK" to (if (on) ACTIVE_BLUE else null)
            raw.startsWith("Add: on") -> "TAP MAP" to ACTIVE_BLUE
            raw.startsWith("Video") -> "VIDEO" to null
            raw.startsWith("Save area") -> "SAVE MAP" to null
            raw.startsWith("Map: sat") -> "SATELLITE" to ACTIVE_BLUE
            raw.startsWith("Map: offline") -> "OFFLINE ON" to ACTIVE_BLUE
            raw.startsWith("Map:") -> "STREET" to null
            raw.startsWith("Offline: on") -> "OFFLINE ON" to ACTIVE_BLUE
            raw.startsWith("Offline") -> "OFFLINE" to null
            raw.startsWith("Check") -> "CHECK" to Color.rgb(16, 110, 60)
            raw.startsWith("route running") -> "RUNNING" to null
            raw.startsWith("Cancel return") -> "CANCEL" to Color.rgb(179, 92, 0)
            raw.startsWith("Return home") -> "RETURN" to null
            raw.startsWith("Look") -> "LOOK" to null
            else -> raw.uppercase().replace("\n", " ") to null
        }
    }

    private var lastActive: Int? = -1
    private fun restyle() {
        if (!ready) return
        val active = display().second
        if (active == lastActive && !isPressed) return
        lastActive = active
        bg.setColor(when {
            isPressed -> Color.argb(215, 70, 74, 84)
            active != null -> active
            else -> Color.argb(165, 14, 16, 20)
        })
        bg.setStroke(Math.round(1 * dens), if (active != null) Color.argb(120, 255, 255, 255) else Color.argb(70, 255, 255, 255))
    }

    override fun drawableStateChanged() { super.drawableStateChanged(); lastActive = -1; restyle() }

    override fun onTextChanged(t: CharSequence?, start: Int, before: Int, after: Int) {
        super.onTextChanged(t, start, before, after); if (!ready) return; lastActive = -1; restyle(); contentDescription = display().first; invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        val (label, _) = display()
        val w = width.toFloat(); val h = height.toFloat()
        if (icon != null) {
            val s = 22f * dens; val cx = w / 2; val cy = h / 2 - 6f * dens
            canvas.save(); canvas.translate(cx - s / 2, cy - s / 2); canvas.scale(s / 24f, s / 24f)
            iconPaint.strokeWidth = 2f * 24f / 22f
            drawIcon(canvas, icon)
            canvas.restore()
            fitLabel(label, w, 9.5f)
            canvas.drawText(label, w / 2, h - 8f * dens, labelPaint)
        } else {
            fitLabel(label, w, 11f)
            canvas.drawText(label, w / 2, h / 2 - (labelPaint.ascent() + labelPaint.descent()) / 2, labelPaint)
        }
    }

    /** Largest text size (<= [maxSp], >= 7 sp) at which [label] fits the tile with a little margin. */
    private fun fitLabel(label: String, w: Float, maxSp: Float) {
        var sp = maxSp
        labelPaint.textSize = sp * dens
        while (sp > 7f && labelPaint.measureText(label) > w - 6f * dens) { sp -= 0.5f; labelPaint.textSize = sp * dens }
    }

    private fun drawIcon(c: Canvas, i: HudIcon) {
        val p = iconPaint
        path.reset()
        when (i) {
            HudIcon.ENGAGE -> {                                   // a control wheel: the app takes the controls
                c.drawCircle(12f, 12f, 9f, p); c.drawCircle(12f, 12f, 2.2f, p)
                c.drawLine(12f, 9.8f, 12f, 3f, p); c.drawLine(10.1f, 13.1f, 4.2f, 16.5f, p); c.drawLine(13.9f, 13.1f, 19.8f, 16.5f, p)
            }
            HudIcon.TAKEOFF -> { c.drawLine(12f, 17f, 12f, 4f, p); path.moveTo(7f, 9f); path.lineTo(12f, 4f); path.lineTo(17f, 9f); c.drawPath(path, p); c.drawLine(5f, 21f, 19f, 21f, p) }
            HudIcon.LAND -> { c.drawLine(12f, 3f, 12f, 16f, p); path.moveTo(7f, 11f); path.lineTo(12f, 16f); path.lineTo(17f, 11f); c.drawPath(path, p); c.drawLine(5f, 21f, 19f, 21f, p) }
            HudIcon.HOME -> {
                path.moveTo(3.5f, 11.5f); path.lineTo(12f, 4f); path.lineTo(20.5f, 11.5f); c.drawPath(path, p)
                path.reset(); path.moveTo(6f, 10f); path.lineTo(6f, 20f); path.lineTo(18f, 20f); path.lineTo(18f, 10f); c.drawPath(path, p)
                c.drawLine(10.5f, 20f, 10.5f, 15f, p); c.drawLine(10.5f, 15f, 13.5f, 15f, p); c.drawLine(13.5f, 15f, 13.5f, 20f, p)
            }
            HudIcon.FOLLOW -> {
                c.drawCircle(9f, 7f, 3f, p)
                path.moveTo(3f, 20f); path.cubicTo(3f, 13f, 15f, 13f, 15f, 20f); c.drawPath(path, p)
                path.reset(); path.moveTo(17f, 8f); path.lineTo(21f, 12f); path.lineTo(17f, 16f); c.drawPath(path, p)
            }
            HudIcon.TRACK -> {
                c.drawRoundRect(RectF(6f, 6f, 18f, 18f), 2f, 2f, p)
                c.drawLine(12f, 2f, 12f, 6f, p); c.drawLine(12f, 18f, 12f, 22f, p); c.drawLine(2f, 12f, 6f, 12f, p); c.drawLine(18f, 12f, 22f, 12f, p)
                fillPaint.color = Color.WHITE; c.drawCircle(12f, 12f, 1.6f, fillPaint)
            }
            HudIcon.SCAN -> {
                c.drawArc(RectF(4f, 4f, 20f, 20f), -60f, 300f, false, p)
                path.moveTo(16f, 3.5f); path.lineTo(16.5f, 6.9f); path.lineTo(20f, 6.4f); c.drawPath(path, p)
                fillPaint.color = Color.WHITE; c.drawCircle(12f, 12f, 1.6f, fillPaint)
            }
            HudIcon.RECORD -> { c.drawCircle(12f, 12f, 9f, p); fillPaint.color = Color.rgb(235, 55, 55); c.drawCircle(12f, 12f, 5f, fillPaint) }
            HudIcon.MAP -> {
                path.moveTo(3f, 6f); path.lineTo(9f, 4f); path.lineTo(15f, 6f); path.lineTo(21f, 4f); path.lineTo(21f, 18f)
                path.lineTo(15f, 20f); path.lineTo(9f, 18f); path.lineTo(3f, 20f); path.close(); c.drawPath(path, p)
                c.drawLine(9f, 4f, 9f, 18f, p); c.drawLine(15f, 6f, 15f, 20f, p)
            }
            HudIcon.VIDEO -> {                                     // camera
                c.drawRoundRect(RectF(3f, 6f, 17f, 18f), 2.5f, 2.5f, p)
                path.moveTo(17f, 10.5f); path.lineTo(21f, 7.5f); path.lineTo(21f, 16.5f); path.lineTo(17f, 13.5f); path.close(); c.drawPath(path, p)
            }
            HudIcon.DOWNLOAD -> {                                  // arrow into a tray
                c.drawLine(12f, 3f, 12f, 14f, p); path.moveTo(7.5f, 9.5f); path.lineTo(12f, 14f); path.lineTo(16.5f, 9.5f); c.drawPath(path, p)
                path.reset(); path.moveTo(4f, 15f); path.lineTo(4f, 20f); path.lineTo(20f, 20f); path.lineTo(20f, 15f); c.drawPath(path, p)
            }
            HudIcon.CLOUD -> {
                path.moveTo(7f, 18f); path.cubicTo(2.5f, 18f, 2.5f, 11f, 8f, 11f); path.cubicTo(8.5f, 6.5f, 16.5f, 6.5f, 17f, 11.5f)
                path.cubicTo(21.5f, 11.5f, 21.5f, 18f, 17f, 18f); path.close(); c.drawPath(path, p)
            }
            HudIcon.CHECK -> { path.moveTo(4.5f, 12.5f); path.lineTo(9.5f, 17.5f); path.lineTo(19.5f, 6.5f); c.drawPath(path, p) }
            HudIcon.PAUSE -> { c.drawLine(8f, 5f, 8f, 19f, p); c.drawLine(16f, 5f, 16f, 19f, p) }
            HudIcon.SKIP -> {
                path.moveTo(5f, 6f); path.lineTo(12f, 12f); path.lineTo(5f, 18f); c.drawPath(path, p)
                path.reset(); path.moveTo(12f, 6f); path.lineTo(19f, 12f); path.lineTo(12f, 18f); c.drawPath(path, p)
            }
            HudIcon.SETTINGS -> {                                  // three sliders
                c.drawLine(4f, 6f, 20f, 6f, p); c.drawLine(4f, 12f, 20f, 12f, p); c.drawLine(4f, 18f, 20f, 18f, p)
                fillPaint.color = Color.rgb(20, 22, 26)
                for ((x, y) in listOf(15f to 6f, 8f to 12f, 13f to 18f)) { c.drawCircle(x, y, 2.4f, fillPaint); c.drawCircle(x, y, 2.4f, p) }
            }
        }
    }
}

/**
 * DJI Fly-style full-screen HUD, controller-safe edition (2026-11-13):
 *  - top strip = information only (link, flight numbers, battery, GPS, video, recording) - nothing to press up there;
 *  - ONE dock at the bottom centre holds every control: Map | flight (engage, take off, land, return) | STOP | camera
 *    (follow, track, look around, record) | Settings. Kept clear of the corners where the remote's arms are.
 * Text strips are deliberately NOT clickable so taps fall through to the video and Overlay's tap-to-pick keeps working.
 * STOP is always visible in the same spot and never inside a menu. Every control is >= 48dp.
 */
class FlyHud(ctx: Context, private val actions: HudActions) : FrameLayout(ctx) {
    private val dens = ctx.resources.displayMetrics.density
    private fun dp(v: Int) = Math.round(v * dens)
    private fun dcpf(v: Int) = v * dens

    // --- top strip (information only) ---
    val topBar: LinearLayout
    val statusTv: TextView
    val batteryTv: TextView
    val satsTv: TextView
    val signalTv: TextView
    val recDotTv: TextView
    val verTv: TextView
    val telemTv: TextView
    /** NS-N0 field build: big red banner while REAL FLIGHT is armed (display only); also shows why it last disarmed. */
    val realBannerTv: TextView
    /** 0.13.18-field: big AUTOPILOT button (lower right, above the dock; controller-safe zone). GONE unless the real aircraft is linked + airborne. */
    val autopilotBtn: Button
    /** 0.15.2: PRE-FLIGHT checks button (lower left, mirror of AUTOPILOT; controller-safe zone). Green ALL CLEAR / amber / red. */
    val checksBtn: Button
    /** 0.15.4: SCALE pass readout on the video (display only, lower left above CHECKS). */
    val passTv: TextView
    val panelFramesMobileBtn: Button
    val panelBatteryBtn: Button
    val panelWorldBtn: Button
    val panelLiveBtn: Button
    // --- 0.15.0-scale: scale-capture section (gimbal presets + big capture checklist) ---
    val panelGimbal0Btn: Button
    val panelGimbalM20Btn: Button
    val segmentNameEt: EditText
    val segmentNewBtn: Button
    val segDistTv: TextView
    val segSpeedTv: TextView
    val segTiltTv: TextView
    val segGoodTv: TextView
    // --- bottom dock ---
    val dock: LinearLayout
    val leftCol: LinearLayout            // flight group (kept under the old name for the tests)
    val engageBtn: Button
    val takeoffBtn: Button
    val landBtn: Button
    val rthBtn: Button
    val rightCol: LinearLayout           // camera / vision group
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
    val panelTacBtn: Button
    val panelRecFramesBtn: Button
    val panelCamRecBtn: Button   // VID-1a: drone camera video toggle (Settings)
    val panelOvWorldBtn: Button  // VID-1b: the four overlay checkboxes (☑/☐) — logged in the recording header for the lab renderer (VID-2)
    val panelOvInfoBtn: Button
    val panelOvDepthBtn: Button
    val panelOvBlurBtn: Button
    val panelDroneVideosBtn: Button   // VID-1c: opens the "Drone videos" screen (onboard SD clips)
    val panelDistTv: TextView
    val panelFenceTv: TextView
    val panelCloseBtn: Button
    val simHost: EditText
    val logTv: TextView
    val diagTv: TextView
    val visionTv: TextView
    val panelTelemTv: TextView
    var followPopupOpen = false; private set
    val isPanelOpen: Boolean get() = panel.visibility == VISIBLE

    private val tile = 56
    private val panelW = 340

    init {
        setBackgroundColor(Color.BLACK)

        fun shade(v: TextView, size: Float, color: Int = Color.WHITE): TextView {
            v.textSize = size; v.setTextColor(color)
            v.setShadowLayer(3f, 0f, 1f, Color.argb(200, 0, 0, 0))
            return v
        }
        fun info(t: String, size: Float = 12f) = shade(TextView(ctx), size).apply {
            text = t; setPadding(dp(7), 0, dp(7), 0); typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD); letterSpacing = 0.03f
        }
        fun tileBtn(icon: HudIcon?, label: String, onClick: () -> Unit) = HudButton(ctx, icon, label).apply { setOnClickListener { onClick() } }
        fun group(vararg b: View) = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            b.forEach { v -> addView(v, LinearLayout.LayoutParams(dp(tile), dp(tile)).apply { setMargins(dp(3), 0, dp(3), 0) }) }
        }
        fun divider() = View(ctx).apply { setBackgroundColor(Color.argb(60, 255, 255, 255)) }
        fun panelRow(vararg v: View): LinearLayout = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            v.forEach { addView(it, LinearLayout.LayoutParams(0, -2, 1f).apply { setMargins(dp(3), dp(3), dp(3), dp(3)) }) }
        }
        fun flat(t: String, onClick: () -> Unit) = Button(ctx).apply {
            text = t; textSize = 12f; isAllCaps = false; setTextColor(Color.WHITE); minHeight = dp(48); minimumHeight = dp(48)
            typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD)
            background = GradientDrawable().apply { cornerRadius = dcpf(10); setColor(Color.argb(255, 40, 43, 50)); setStroke(dp(1), Color.argb(50, 255, 255, 255)) }
            setOnClickListener { onClick() }
        }
        fun header(t: String) = TextView(ctx).apply {
            text = t.uppercase(); textSize = 10f; letterSpacing = 0.12f; setTextColor(Color.argb(150, 255, 255, 255))
            typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD); setPadding(dp(4), dp(12), 0, dp(2))
        }

        // ---------- top strip: information only, nothing touchable ----------
        topBar = object : LinearLayout(ctx) {
            override fun onSizeChanged(w: Int, h: Int, ow: Int, oh: Int) {
                super.onSizeChanged(w, h, ow, oh)
                background = GradientDrawable(GradientDrawable.Orientation.TOP_BOTTOM, intArrayOf(Color.argb(190, 0, 0, 0), Color.argb(0, 0, 0, 0)))
            }
        }.apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            setPadding(dp(14), dp(4), dp(14), dp(10))
            layoutParams = LayoutParams(-1, -2, Gravity.TOP)
        }
        statusTv = info("Drone Relay").apply { setTextColor(Color.argb(220, 255, 255, 255)); maxLines = 1; ellipsize = android.text.TextUtils.TruncateAt.END }
        telemTv = info("H --   D --   H.S. --   V.S. --", 12.5f).apply {
            typeface = Typeface.create(Typeface.MONOSPACE, Typeface.BOLD); letterSpacing = 0f; gravity = Gravity.CENTER; maxLines = 1
        }
        batteryTv = info("--%"); satsTv = info("GPS --"); signalTv = info("VIDEO --")
        recDotTv = shade(TextView(ctx), 12f, Color.rgb(255, 60, 60)).apply { text = "● REC"; typeface = Typeface.DEFAULT_BOLD; setPadding(dp(7), 0, dp(4), 0); visibility = INVISIBLE }
        verTv = info("v", 9f).apply { setTextColor(Color.argb(150, 255, 255, 255)) }
        verTv.text = "v" + (runCatching { ctx.packageManager.getPackageInfo(ctx.packageName, 0).versionName }.getOrNull() ?: "")
        topBar.addView(statusTv, LinearLayout.LayoutParams(0, -2, 1f))
        topBar.addView(telemTv, LinearLayout.LayoutParams(-2, -2))
        topBar.addView(LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.END or Gravity.CENTER_VERTICAL
            addView(recDotTv); addView(batteryTv); addView(satsTv); addView(signalTv); addView(verTv)
        }, LinearLayout.LayoutParams(0, -2, 1f))
        addView(topBar)

        // ---------- who-is-flying pill (top centre, always visible, display only) ----------
        modePill = TextView(ctx).apply {
            textSize = 13f; typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD); letterSpacing = 0.08f
            setTextColor(Color.WHITE); gravity = Gravity.CENTER
            setPadding(dp(16), dp(5), dp(16), dp(5)); text = "NO AIRCRAFT"
            background = GradientDrawable().apply { cornerRadius = dcpf(16); setColor(Color.rgb(90, 90, 90)); setStroke(dp(1), Color.argb(140, 255, 255, 255)) }
        }
        run { val lp = LayoutParams(-2, -2, Gravity.TOP or Gravity.CENTER_HORIZONTAL); lp.topMargin = dp(40); addView(modePill, lp) }
        // ---------- alert banner (worst problem first; hidden when all is well) ----------
        alertTv = TextView(ctx).apply {
            textSize = 12.5f; typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD); letterSpacing = 0.05f
            setTextColor(Color.WHITE); gravity = Gravity.CENTER
            setPadding(dp(12), dp(4), dp(12), dp(4)); visibility = GONE
            background = GradientDrawable().apply { cornerRadius = dcpf(8); setColor(Color.rgb(176, 104, 0)) }
        }
        run { val lp = LayoutParams(-2, -2, Gravity.TOP or Gravity.CENTER_HORIZONTAL); lp.topMargin = dp(76); addView(alertTv, lp) }
        // ---------- REAL FLIGHT banner (display only, never clickable; hidden unless armed or a disarm reason is showing) ----------
        realBannerTv = TextView(ctx).apply {
            textSize = 15f; typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD); letterSpacing = 0.06f
            setTextColor(Color.WHITE); gravity = Gravity.CENTER; isClickable = false; isFocusable = false
            setPadding(dp(16), dp(6), dp(16), dp(6)); visibility = GONE
            background = GradientDrawable().apply { cornerRadius = dcpf(10); setColor(Color.rgb(200, 0, 0)); setStroke(dp(2), Color.WHITE) }
        }
        run { val lp = LayoutParams(-2, -2, Gravity.TOP or Gravity.CENTER_HORIZONTAL); lp.topMargin = dp(108); addView(realBannerTv, lp) }
        autopilotBtn = Button(ctx).apply {
            text = "AUTOPILOT"; textSize = 18f; typeface = Typeface.DEFAULT_BOLD; letterSpacing = 0.06f; isAllCaps = false
            setTextColor(Color.WHITE); visibility = GONE
            background = GradientDrawable().apply { cornerRadius = dcpf(14); setColor(Color.rgb(0, 120, 215)); setStroke(dp(2), Color.WHITE) }
            setOnClickListener { actions.autopilot() }
        }

        checksBtn = Button(ctx).apply {
            text = "CHECKS \u2026"; textSize = 15f; typeface = Typeface.DEFAULT_BOLD; isAllCaps = false; setTextColor(Color.WHITE)
            background = GradientDrawable().apply { cornerRadius = dcpf(14); setColor(Color.rgb(90, 90, 90)); setStroke(dp(2), Color.WHITE) }
            setOnClickListener { actions.checks() }
            contentDescription = "Pre-flight checks"
        }

        passTv = TextView(ctx).apply {
            textSize = 14f; typeface = Typeface.DEFAULT_BOLD; setTextColor(Color.WHITE); isClickable = false; isFocusable = false; visibility = GONE
            setPadding(dp(10), dp(6), dp(10), dp(6))
            background = GradientDrawable().apply { cornerRadius = dcpf(10); setColor(Color.argb(150, 0, 0, 0)) }
        }

        // ---------- bottom dock: every control lives here ----------
        mapBtn = tileBtn(HudIcon.MAP, "Map") { actions.map() }
        gearBtn = tileBtn(HudIcon.SETTINGS, "Settings") { togglePanel() }
        engageBtn = tileBtn(HudIcon.ENGAGE, "ENGAGE") { actions.engage() }
        takeoffBtn = tileBtn(HudIcon.TAKEOFF, "Take off") { }.also { holdToConfirm(it, "Hold to take off") { actions.takeoff() } }
        landBtn = tileBtn(HudIcon.LAND, "Land") { }.also { holdToConfirm(it, "Hold to land") { actions.land() } }
        rthBtn = tileBtn(HudIcon.HOME, "Return home") { }.also { holdToConfirm(it, "Hold to return home", needsHold = { rthNeedsHold }) { actions.rth() } }
        followBtn = tileBtn(HudIcon.FOLLOW, "Follow") { toggleFollowPopup() }
        trackBtn = tileBtn(HudIcon.TRACK, "Track") { actions.track() }
        scanBtn = tileBtn(HudIcon.SCAN, "Look around") { actions.scan() }
        recBtn = tileBtn(HudIcon.RECORD, "Record") { actions.record() }
        leftCol = group(engageBtn, takeoffBtn, landBtn, rthBtn)
        rightCol = group(followBtn, trackBtn, scanBtn, recBtn)

        stopBtn = Button(ctx).apply {
            text = "STOP"; textSize = 19f; isAllCaps = false; setTextColor(Color.WHITE); letterSpacing = 0.14f
            typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD); minWidth = 0; minHeight = 0; setPadding(0, 0, 0, 0)
            background = GradientDrawable().apply { cornerRadius = dcpf(14); setColor(Color.rgb(205, 28, 28)); setStroke(dp(1), Color.argb(150, 255, 255, 255)) }
            setOnClickListener { actions.stop() }
            contentDescription = "STOP: give the aircraft back to the remote sticks"
        }

        dock = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL
            setPadding(dp(6), dp(6), dp(6), dp(6))
            background = GradientDrawable().apply { cornerRadius = dcpf(20); setColor(Color.argb(110, 8, 10, 14)); setStroke(dp(1), Color.argb(40, 255, 255, 255)) }
            fun sep(gap: Int) { addView(divider(), LinearLayout.LayoutParams(dp(1), dp(36)).apply { setMargins(dp(gap), 0, dp(gap), 0) }) }
            addView(mapBtn, LinearLayout.LayoutParams(dp(tile), dp(tile)).apply { setMargins(dp(3), 0, dp(3), 0) })
            sep(5); addView(leftCol)
            addView(stopBtn, LinearLayout.LayoutParams(dp(112), dp(tile)).apply { setMargins(dp(14), 0, dp(14), 0) })
            addView(rightCol); sep(5)
            addView(gearBtn, LinearLayout.LayoutParams(dp(tile), dp(tile)).apply { setMargins(dp(3), 0, dp(3), 0) })
        }
        run { val lp = LayoutParams(-2, -2, Gravity.BOTTOM or Gravity.CENTER_HORIZONTAL); lp.bottomMargin = dp(10); addView(dock, lp) }
        run { val lp = LayoutParams(dp(176), dp(64), Gravity.BOTTOM or Gravity.END); lp.bottomMargin = dp(10 + tile + 18); lp.rightMargin = dp(16); addView(autopilotBtn, lp) }
        run { val lp = LayoutParams(dp(176), dp(52), Gravity.BOTTOM or Gravity.START); lp.bottomMargin = dp(10 + tile + 18); lp.leftMargin = dp(16); addView(checksBtn, lp) }
        run { val lp = LayoutParams(-2, -2, Gravity.BOTTOM or Gravity.START); lp.bottomMargin = dp(10 + tile + 18 + 60); lp.leftMargin = dp(16); addView(passTv, lp) }

        // ---------- follow pop-out: chips just above the dock ----------
        followPopup = LinearLayout(ctx).apply {
            orientation = LinearLayout.HORIZONTAL; visibility = GONE; gravity = Gravity.CENTER
            setPadding(dp(6), dp(6), dp(6), dp(6))
            background = GradientDrawable().apply { cornerRadius = dcpf(16); setColor(Color.argb(200, 14, 16, 20)); setStroke(dp(1), Color.argb(50, 255, 255, 255)) }
        }
        followPopup.addView(TextView(ctx).apply { text = "FOLLOW"; textSize = 10f; letterSpacing = 0.12f; setTextColor(Color.argb(160, 255, 255, 255)); typeface = Typeface.DEFAULT_BOLD; setPadding(dp(8), 0, dp(6), 0) })
        for ((label, cls) in listOf("Person" to 0, "Bike" to 1, "Car" to 2)) {
            val b = HudButton(ctx, null, label).apply { setOnClickListener { actions.follow(cls); toggleFollowPopup() } }
            followPopup.addView(b, LinearLayout.LayoutParams(dp(72), dp(48)).apply { setMargins(dp(3), 0, dp(3), 0) })
        }
        run { val lp = LayoutParams(-2, -2, Gravity.BOTTOM or Gravity.CENTER_HORIZONTAL); lp.bottomMargin = dp(10 + tile + 12 + 10); addView(followPopup, lp) }

        // ---------- settings panel: slides in from the right; content starts below the remote's grip ----------
        panel = FrameLayout(ctx).apply {
            setBackgroundColor(Color.argb(242, 16, 17, 21)); visibility = GONE
            isClickable = true   // swallows touches so blank panel area does not fall through to the video
            layoutParams = LayoutParams(dp(panelW), -1, Gravity.END)
            translationX = dcpf(panelW)
        }
        val panelScroll = ScrollView(ctx)
        val col = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL; setPadding(dp(12), dp(HudZones.TOP_BLOCK_DP), dp(12 + 0), dp(8)) }
        col.addView(TextView(ctx).apply { text = "Settings"; textSize = 17f; setTextColor(Color.WHITE); typeface = Typeface.DEFAULT_BOLD; setPadding(dp(4), 0, 0, dp(2)) })
        col.addView(header("Connect"))
        col.addView(panelRow(flat("Aircraft") { actions.connect(false) }.apply { setOnLongClickListener { actions.devSim(); true } }, flat("Simulator") { actions.connect(true) }))
        col.addView(panelRow(flat("FC simulator (props-off bench)") { actions.devSim() }))
        simHost = EditText(ctx).apply { hint = "laptop IP (sim)"; textSize = 12f; setTextColor(Color.WHITE); setHintTextColor(Color.GRAY) }
        col.addView(simHost)
        col.addView(header("Flight mode"))
        col.addView(panelRow(flat("ENGAGE") { actions.engage() }, flat("Hold") { actions.mode(Mode.HOLD) }, flat("Policy") { actions.mode(Mode.POLICY) }))
        col.addView(header("Follow distance"))
        panelDistTv = shade(TextView(ctx), 13f).apply { gravity = Gravity.CENTER; text = "-- ft" }
        col.addView(panelRow(flat("-5 ft") { actions.followMinus() }, panelDistTv, flat("+5 ft") { actions.followPlus() }))
        col.addView(panelRow(flat("Calibrate range") { actions.calibrate() }))
        col.addView(header("Fence"))
        panelFenceTv = shade(TextView(ctx), 13f).apply { gravity = Gravity.CENTER; text = "-- ft" }
        col.addView(panelRow(flat("-16 ft") { actions.fenceMinus() }, panelFenceTv, flat("+16 ft") { actions.fencePlus() }))
        col.addView(header("Display"))
        panelAvoidBtn = flat("Avoid: off") { actions.avoid() }
        panelBoxesBtn = flat("Boxes") { actions.boxes() }
        panelTacBtn = flat("HUD: ON") { actions.tacHud() }
        panelRecFramesBtn = flat("Rec frames: off") { actions.recFrames() }
        panelCamRecBtn = flat("Drone camera: record video on the drone: ON") { actions.camRec() }
        col.addView(panelRow(panelTacBtn, panelBoxesBtn))
        col.addView(panelRow(panelAvoidBtn))
        col.addView(panelRow(panelRecFramesBtn))
        col.addView(panelRow(panelCamRecBtn))
        panelDroneVideosBtn = flat("Drone videos (SD card)") { actions.droneVideos() }
        col.addView(panelRow(panelDroneVideosBtn))
        // VID-1b: what the pilot wants in the LAB render of this flight (VID-2). Remembered in prefs; the choices
        // ride the first line (k:'ov') of every recording. The phone itself never paints these onto the recorded frames.
        col.addView(header("Overlays (for the lab render)"))
        panelOvWorldBtn = flat(OverlayChoices.label("3-D world overlay", OverlayChoices.DEFAULT.world)) { actions.ovWorld() }
        panelOvInfoBtn = flat(OverlayChoices.label("flight info (ft/mph)", OverlayChoices.DEFAULT.info)) { actions.ovInfo() }
        panelOvDepthBtn = flat(OverlayChoices.label("AI depth panel", OverlayChoices.DEFAULT.depth)) { actions.ovDepth() }
        panelOvBlurBtn = flat(OverlayChoices.label("blur people", OverlayChoices.DEFAULT.blur)) { actions.ovBlur() }
        col.addView(panelRow(panelOvWorldBtn, panelOvInfoBtn))
        col.addView(panelRow(panelOvDepthBtn, panelOvBlurBtn))
        panelFramesMobileBtn = flat("Upload frames on mobile data: off") { actions.framesMobile() }
        col.addView(panelRow(panelFramesMobileBtn))
        panelBatteryBtn = flat("Battery: unrestricted (needed for background flight/uploads)") { actions.battery() }
        col.addView(panelRow(panelBatteryBtn))
        col.addView(header("3-D map (INT-1 shadow, no commands)"))
        panelLiveBtn = flat("Live 3-D map: ON") { actions.liveMap() }
        panelWorldBtn = flat("World view: off") { actions.worldView() }
        col.addView(panelRow(panelLiveBtn, panelWorldBtn))
        // ---------- 0.15.0-scale: scale capture (gimbal presets + big checklist). Gimbal ONLY — no flight control lives here. ----------
        col.addView(header("Scale capture"))
        panelGimbal0Btn = flat("Gimbal 0\u00b0") { actions.gimbalPreset(0) }
        panelGimbalM20Btn = flat("Gimbal ${GimbalPresets.FLIGHT_DEG}\u00b0") { actions.gimbalPreset(GimbalPresets.FLIGHT_DEG) }   // 0.15.2: the flight angle (field name kept)
        col.addView(panelRow(panelGimbal0Btn, panelGimbalM20Btn))
        segmentNameEt = EditText(ctx).apply { hint = "segment name"; textSize = 14f; setTextColor(Color.WHITE); setHintTextColor(Color.GRAY) }
        segmentNewBtn = flat("New segment") { actions.newSegment() }
        col.addView(panelRow(segmentNameEt, segmentNewBtn))
        fun bigRow(t: String) = shade(TextView(ctx), 26f).apply {
            text = t; typeface = Typeface.create(Typeface.MONOSPACE, Typeface.BOLD); gravity = Gravity.CENTER
        }
        segDistTv = bigRow("DISTANCE --")
        segSpeedTv = bigRow("SPEED --")
        segTiltTv = bigRow("TILT --")
        col.addView(segDistTv); col.addView(segSpeedTv); col.addView(segTiltTv)
        segGoodTv = TextView(ctx).apply {
            text = "SEGMENT GOOD"; textSize = 28f; letterSpacing = 0.05f
            typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD)
            gravity = Gravity.CENTER; setTextColor(Color.argb(70, 255, 255, 255))
            setPadding(dp(8), dp(8), dp(8), dp(8))
            background = GradientDrawable().apply { cornerRadius = dcpf(10); setColor(Color.argb(40, 255, 255, 255)) }
        }
        col.addView(segGoodTv)
        col.addView(panelRow(flat("legacy layout") { actions.legacyLayout() }))
        col.addView(header("Diagnostics"))
        visionTv = shade(TextView(ctx), 10f, Color.LTGRAY)
        panelTelemTv = shade(TextView(ctx), 9f, Color.LTGRAY).apply { typeface = Typeface.MONOSPACE }
        diagTv = shade(TextView(ctx), 10f, Color.rgb(160, 220, 160))
        logTv = shade(TextView(ctx), 9f, Color.rgb(190, 190, 190))
        col.addView(visionTv); col.addView(panelTelemTv); col.addView(diagTv); col.addView(logTv)
        panelScroll.addView(col)
        // Close sits at the panel's BOTTOM (the old top-right X was under the remote's grip).
        panelCloseBtn = flat("Close") { closePanel() }
        val panelInner = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL }
        panelInner.addView(panelScroll, LinearLayout.LayoutParams(-1, 0, 1f))
        panelInner.addView(panelCloseBtn, LinearLayout.LayoutParams(-1, dp(52)).apply { setMargins(dp(12), dp(6), dp(12), dp(10)) })
        panel.addView(panelInner, LayoutParams(-1, -1))
        addView(panel)
    }

    /** Press-and-hold confirmation (DJI Fly pattern): the outline turns amber over HOLD_MS; release early = nothing happens. */
    private fun holdToConfirm(b: Button, hint: String, needsHold: () -> Boolean = { true }, fire: () -> Unit) {
        val ring = b.background as GradientDrawable
        var armed: Runnable? = null
        var oneTapPending = false
        // Accessibility fallback: TalkBack / D-pad call performClick(), which bypasses the touch listener. Hold intent preserved.
        b.setOnClickListener { if (needsHold()) showHint(hint) else fire() }
        b.setOnTouchListener { v, e ->
            when (e.actionMasked) {
                android.view.MotionEvent.ACTION_DOWN -> {
                    // one-tap path (cancel a return in progress) fires on RELEASE, so a brush of the tile cannot cancel it
                    if (!needsHold()) { oneTapPending = true; return@setOnTouchListener true }
                    ring.setStroke(dp(3), Color.rgb(255, 196, 0))
                    armed = Runnable {
                        if (!v.isAttachedToWindow) return@Runnable      // view torn down: never fire a flight command from a dead view
                        armed = null; ring.setStroke(dp(1), Color.argb(70, 255, 255, 255))
                        v.performHapticFeedback(android.view.HapticFeedbackConstants.LONG_PRESS); fire() }
                    v.postDelayed(armed, HOLD_MS)
                }
                android.view.MotionEvent.ACTION_UP, android.view.MotionEvent.ACTION_CANCEL -> {
                    if (oneTapPending) {
                        oneTapPending = false
                        if (e.actionMasked == android.view.MotionEvent.ACTION_UP) { v.performHapticFeedback(android.view.HapticFeedbackConstants.VIRTUAL_KEY); fire() }
                        return@setOnTouchListener true
                    }
                    armed?.let { v.removeCallbacks(it); armed = null
                        ring.setStroke(dp(1), Color.argb(70, 255, 255, 255))
                        if (e.actionMasked == android.view.MotionEvent.ACTION_UP) showHint(hint) }
                }
            }
            true
        }
    }

    private var hintActive = false
    private var alertActive = false
    private fun showHint(t: String) {
        if (alertActive) return          // never mask a live alert (battery, link lost) with a hint
        hintActive = true
        alertTv.text = t; (alertTv.background as GradientDrawable).setColor(Color.rgb(60, 62, 72)); alertTv.visibility = VISIBLE
        alertTv.removeCallbacks(clearHint); alertTv.postDelayed(clearHint, 1500)
    }
    private val clearHint = Runnable { hintActive = false; if (!alertActive) alertTv.visibility = GONE }

    /** Who is flying. Returns true when it CHANGED (caller plays the tone/haptic). */
    fun setAnnunciation(a: Annunciation): Boolean {
        val label = if (a.sim) a.label + "  ·  FC-SIM" else a.label
        if (modePill.text.toString() != label) { modePill.text = label; (modePill.background as GradientDrawable).setColor(a.color) }
        val changed = lastWho != null && lastWho != a.who
        lastWho = a.who
        return changed
    }

    fun setAlerts(list: List<HudAlert>) {
        if (list.isEmpty()) { alertActive = false; if (!hintActive) alertTv.visibility = GONE; return }
        if (hintActive) { hintActive = false; alertTv.removeCallbacks(clearHint) }
        alertActive = true
        val top = list.first()
        alertTv.text = top.text + if (list.size > 1) "   (+${list.size - 1})" else ""
        (alertTv.background as GradientDrawable).setColor(if (top.level == AlertLevel.DANGER) Color.rgb(198, 40, 40) else Color.rgb(176, 104, 0))
        alertTv.visibility = VISIBLE
    }

    /** 0.15.0-scale: the big GOOD light of the capture checklist (lit = the segment met its straight-run criterion). */
    /** 0.15.2: paint the CHECKS button from the worst pre-flight level. */
    fun setChecks(text: String, level: Preflight.Level) {
        checksBtn.text = text
        (checksBtn.background as? GradientDrawable)?.setColor(when (level) {
            Preflight.Level.OK -> Color.rgb(20, 140, 60); Preflight.Level.WARN -> Color.rgb(205, 130, 0)
            Preflight.Level.BAD -> Color.rgb(200, 0, 0); Preflight.Level.UNKNOWN -> Color.rgb(90, 90, 90) })
    }
    fun setSegmentGood(lit: Boolean) {
        segGoodTv.text = if (lit) "SEGMENT GOOD \u2713" else "SEGMENT GOOD"
        segGoodTv.setTextColor(if (lit) Color.rgb(60, 230, 120) else Color.argb(70, 255, 255, 255))
        (segGoodTv.background as GradientDrawable).setColor(if (lit) Color.argb(120, 11, 130, 88) else Color.argb(40, 255, 255, 255))
    }

    companion object { const val HOLD_MS = 900L }

    /** The video goes underneath everything. */
    fun setVideo(v: View) { addView(v, 0, LayoutParams(-1, -1)) }

    fun toggleFollowPopup() {
        followPopupOpen = !followPopupOpen
        followPopup.visibility = if (followPopupOpen) VISIBLE else GONE
    }

    fun togglePanel() { if (isPanelOpen) closePanel() else openPanel() }

    /** Called when Settings opens, so its (otherwise idle) log/diagnostic texts can be refreshed once. */
    var onPanelOpen: (() -> Unit)? = null

    fun openPanel(animate: Boolean = true) {
        panel.visibility = VISIBLE
        onPanelOpen?.invoke()
        if (animate) {
            if (panel.width > 0) panel.translationX = panel.width.toFloat()
            panel.animate().translationX(0f).setDuration(180).start()
        } else panel.translationX = 0f
    }

    fun closePanel(animate: Boolean = true) {
        if (animate) panel.animate().translationX(dcpf(panelW)).setDuration(180).withEndAction { panel.visibility = GONE }.start()
        else { panel.translationX = dcpf(panelW); panel.visibility = GONE }
    }
}
