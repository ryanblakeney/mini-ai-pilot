package com.ryan.dronerelay

import android.content.Context
import android.graphics.Color
import android.graphics.Typeface
import android.view.Gravity
import android.view.View
import android.widget.Button
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView

/** Button plumbing for the "Drone videos" page (VID-1c). MainActivity owns all drone/media work. */
data class DroneVideoActions(
    val back: () -> Unit,
    val refresh: () -> Unit,
    val send: (OnboardClip) -> Unit,
    val toggleMobile: () -> Unit,
)

/**
 * VID-1c: the "Drone videos" screen — what is on the drone's own microSD, matched to app flights
 * (via the k:'e' cam-rec-file events VID-1a wrote), and [Send to lab] per clip: download over the link
 * when the aircraft supports it and queue it in the persistent [UploadQueue] (Wi-Fi only by default, the files are large).
 * When download is NOT supported (likely on the Mavic Mini) it says so plainly and shows the manual way
 * (microSD -> USB-C reader on the phone) — the manual text is ALWAYS on screen, support or not.
 * Display + these four buttons only; no flight control anywhere near it.
 */
class DroneVideosPage(ctx: Context, private val actions: DroneVideoActions) : FrameLayout(ctx) {
    private val statusTv: TextView
    private val supportedTv: TextView
    private val listLl = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL }
    private val scroll = ScrollView(ctx)
    private val mobileBtn: Button
    private val rows = mutableMapOf<String, Pair<TextView, Button>>()

    init {
        setBackgroundColor(Color.rgb(10, 14, 18))
        isClickable = true   // the page swallows touches: nothing behind it (HUD buttons!) can be pressed through
        val pad = (14 * resources.displayMetrics.density).toInt()
        val outer = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL; setPadding(pad, pad, pad, pad) }

        val head = LinearLayout(ctx).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL }
        val backBtn = Button(ctx).apply { text = "\u2190 Video"; textSize = 15f; setBackgroundColor(Color.rgb(34, 40, 48)); setTextColor(Color.WHITE) ; setOnClickListener { actions.back() } }
        val title = TextView(ctx).apply { text = "Drone videos (onboard SD)"; textSize = 19f; setTypeface(typeface, Typeface.BOLD); setTextColor(Color.WHITE); setPadding(pad, 0, pad, 0) }
        val refreshBtn = Button(ctx).apply { text = "Refresh list"; textSize = 15f; setBackgroundColor(Color.rgb(34, 40, 48)); setTextColor(Color.WHITE); setOnClickListener { actions.refresh() } }
        head.addView(backBtn); head.addView(title, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)); head.addView(refreshBtn)
        outer.addView(head)

        statusTv = TextView(ctx).apply { text = "Pull-to-read the drone's SD: press Refresh list."; textSize = 14f; setTextColor(Color.rgb(190, 200, 210)); setPadding(0, pad / 2, 0, pad / 2) }
        outer.addView(statusTv)
        supportedTv = TextView(ctx).apply { textSize = 13f; setTextColor(Color.rgb(255, 196, 87)); setPadding(0, 0, 0, pad / 2) }
        outer.addView(supportedTv)

        scroll.addView(listLl)
        outer.addView(scroll, LinearLayout.LayoutParams(-1, 0, 1f))

        mobileBtn = Button(ctx).apply { textSize = 14f; setBackgroundColor(Color.rgb(34, 40, 48)); setTextColor(Color.WHITE); setOnClickListener { actions.toggleMobile() } }
        outer.addView(mobileBtn)
        TextView(ctx).apply {
            text = DroneVideos.MANUAL_HOWTO + " Videos upload over the lab's Wi-Fi by default \u2014 they are large."
            textSize = 13f; setTextColor(Color.rgb(150, 160, 170)); setPadding(0, pad / 2, 0, 0)
        }.also { outer.addView(it) }

        addView(outer, LayoutParams(-1, -1))
    }

    fun setStatus(s: String) { statusTv.text = s }

    /** Honest download capability line (empty detail = nothing extra to say). */
    fun setDownloadSupported(ok: Boolean, detail: String = "") {
        supportedTv.text = when {
            ok -> "\u2611 This drone can send files over the link."
            detail.isNotEmpty() && !detail.startsWith("No drone") ->
                "\u2610 Sending files over the link is NOT supported on this drone (typical for the Mavic Mini). Use the manual way below."
            else -> ""
        }
    }

    fun setMobilePolicy(on: Boolean) { mobileBtn.text = "Send videos on mobile data: " + if (on) "ON" else "off (Wi-Fi only)" }

    /** Rebuild the clip rows (newest first, as listed). */
    fun setClips(clips: List<OnboardClip>) {
        listLl.removeAllViews(); rows.clear()
        if (clips.isEmpty()) { listLl.addView(TextView(context).apply { text = "(no videos listed)"; textSize = 14f; setTextColor(Color.GRAY) }); return }
        for (c in clips) {
            val row = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL; setPadding(0, 8, 0, 8) }
            val info = TextView(context).apply {
                val stamp = android.text.format.DateUtils.formatDateTime(context, c.createdMs,
                    android.text.format.DateUtils.FORMAT_SHOW_DATE or android.text.format.DateUtils.FORMAT_SHOW_TIME)
                text = c.name + "\n" + DroneVideos.sizeMb(c.sizeBytes) + "  \u00b7  " + stamp + "  \u00b7  " + (c.flight ?: "no matching flight log")
                textSize = 13f; setTextColor(Color.WHITE)
            }
            val sendBtn = Button(context).apply {
                text = "Send to lab"; textSize = 14f; setBackgroundColor(Color.rgb(28, 78, 54)); setTextColor(Color.WHITE)
                setOnClickListener { actions.send(c) }
            }
            row.addView(info, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
            row.addView(sendBtn)
            listLl.addView(row)
            rows[c.name] = info to sendBtn
        }
    }

    fun setProgress(name: String, pct: Int) { rows[name]?.second?.text = "Downloading $pct%" }
    fun setSent(name: String) { rows[name]?.second?.text = "Queued \u2713"; rows[name]?.second?.isEnabled = false }
    fun setIdle(name: String) { rows[name]?.second?.text = "Send to lab"; rows[name]?.second?.isEnabled = true }
}
