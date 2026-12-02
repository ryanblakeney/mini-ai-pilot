package com.ryan.dronerelay

import android.content.Context
import android.graphics.Bitmap
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.os.Handler
import android.os.Looper
import android.speech.RecognitionListener
import android.speech.RecognizerIntent
import android.speech.SpeechRecognizer
import android.view.Gravity
import android.view.View
import android.widget.Button
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import java.io.File
import java.io.FileOutputStream

/** The fixed bench question set (docs/BENCH_LLM0.md): each asked twice, depth running and depth paused. */
object LlmBench {
    val QUESTIONS: List<String> = listOf(
        "what is directly ahead?",
        "is there a tree within 20 ft?",
        "describe obstacles on the left and right",
        "is there a person?",
        "what is on the ground in front of me?",
        "is there a fence in view?",
        "is the path straight ahead clear or blocked?",
        "what is the closest object and roughly how far (feet)?",
        "is there a building or house visible?",
        "list everything you can see.",
    )
}

/** What the Ask page may ask of the app (implemented by MainActivity). Read-only + one depth pause flag: never flight control. */
interface AskHost {
    fun currentFrame(): Bitmap?                                  // newest camera frame copy, null = no video
    fun depthActive(): Boolean                                   // depth inference active right now
    fun setDepthPaused(on: Boolean)                              // pauseDepthExtern while the LLM query runs
    fun emitMetrics(json: String)                                // Recorder.event("llm") + Diag.d("llm")
    fun log(s: String)
    fun navFly()                                                 // back to the video
}

/**
 * Ask the drone (beta): chat-style page in the same root stack as the HUD (MapPage pattern — no new Activity).
 * CONTROLLER-SAFE (HudZones): every touch target sits in the bottom rows, >= 48dp; the top strip is display-only text.
 * Engine lifecycle: loads on open when a model file exists, unloads on close (LlmRuntime), after idle, or via the
 * Unload button (RAM). All answers are display-only — this page never sends a flight command.
 */
class AskPage(ctx: Context, private val host: AskHost) : FrameLayout(ctx) {
    private val dens = ctx.resources.displayMetrics.density
    private fun dp(v: Int) = Math.round(v * dens)
    private val ui = Handler(Looper.getMainLooper())
    private val prefs = context.getSharedPreferences("relay", Context.MODE_PRIVATE)
    private val store = ModelStore(context) { s -> ui.post { statusTv.text = s; host.log(s) } }

    private val statusTv: TextView
    private val chatTv: TextView
    private val chatScroll: ScrollView
    private val answerTv: TextView
    private val inputEt: EditText
    private val askBtn: Button
    private val micBtn: Button
    private var speech: SpeechRecognizer? = null
    private var modelsBlock: LinearLayout
    private var modelStatusTv: TextView
    private var baseUrlEt: EditText
    private var backendBtn: Button
    private var progTimer: Runnable? = null
    @Volatile private var inflight = false

    init {
        setBackgroundColor(Color.rgb(16, 17, 21))
        fun flat(t: String, size: Float = 12f, onClick: () -> Unit) = Button(context).apply {
            text = t; textSize = size; isAllCaps = false; setTextColor(Color.WHITE); minHeight = dp(48); minimumHeight = dp(48)
            typeface = Typeface.create(Typeface.DEFAULT, Typeface.BOLD)
            background = GradientDrawable().apply { cornerRadius = 10 * dens; setColor(Color.argb(255, 40, 43, 50)); setStroke(dp(1), Color.argb(50, 255, 255, 255)) }
            setOnClickListener { onClick() }
        }

        val col = LinearLayout(context).apply { orientation = LinearLayout.VERTICAL; setPadding(dp(12), dp(HudZones.TOP_BLOCK_DP), dp(12), dp(6)) }
        statusTv = TextView(context).apply {
            textSize = 11.5f; setTextColor(Color.rgb(160, 220, 160)); maxLines = 2
            setShadowLayer(3f, 0f, 1f, Color.argb(200, 0, 0, 0))
        }
        col.addView(statusTv, LinearLayout.LayoutParams(-1, -2))

        val chatPanel = LinearLayout(context).apply { orientation = LinearLayout.VERTICAL }
        chatTv = TextView(context).apply { textSize = 12.5f; setTextColor(Color.WHITE); text = "" }
        answerTv = TextView(context).apply { textSize = 16f; setTextColor(Color.rgb(120, 230, 160)); text = "" }
        chatScroll = ScrollView(context).apply { addView(chatPanel) }
        chatPanel.addView(chatTv); chatPanel.addView(answerTv)
        col.addView(chatScroll, LinearLayout.LayoutParams(-1, 0, 1f))

        // ---- model management block (shown when the selected model is not on the phone) ----
        modelsBlock = LinearLayout(context).apply { orientation = LinearLayout.VERTICAL; visibility = GONE }
        modelStatusTv = TextView(context).apply { textSize = 11f; setTextColor(Color.LTGRAY) }
        baseUrlEt = EditText(context).apply {
            hint = "model mirror base URL"; textSize = 12f; setTextColor(Color.WHITE); setHintTextColor(Color.GRAY)
            setText(prefs.getString(LlmCatalog.PREF_BASE_URL, LlmCatalog.DEFAULT_BASE_URL))
        }
        modelsBlock.addView(baseUrlEt)
        for (spec in LlmCatalog.MODELS) {
            val row = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL }
            val infoTv = TextView(context).apply { textSize = 11f; setTextColor(Color.WHITE); text = spec.display; maxLines = 2 }
            row.addView(infoTv, LinearLayout.LayoutParams(0, -2, 1.4f))
            val dlBtn = flat("Download") { startDownload(spec) }
            val delBtn = flat("Delete") { deleteModelNow(spec) }
            row.addView(dlBtn, LinearLayout.LayoutParams(0, dp(48), 1f).apply { setMargins(dp(3), dp(3), dp(3), dp(3)) })
            row.addView(delBtn, LinearLayout.LayoutParams(0, dp(48), 1f).apply { setMargins(dp(3), dp(3), dp(3), dp(3)) })
            modelsBlock.addView(row)
            if (spec.key == "gemma-3n-e2b") modelsBlock.addView(TextView(context).apply {
                textSize = 10f; setTextColor(Color.rgb(220, 180, 120)); text = "3n must come from the lab mirror (license-gated on Hugging Face)."
            })
        }
        modelsBlock.addView(modelStatusTv)
        modelsBlock.addView(flat("Save base URL") { prefs.edit().putString(LlmCatalog.PREF_BASE_URL, baseUrlEt.text.toString().trim()).apply(); host.log("model base URL saved") })
        col.addView(modelsBlock)

        // ---- bottom rows: engine controls, then input (all touch targets here, >= 48dp) ----
        backendBtn = flat("Backend: CPU") {
            val nowGpu = backendBtn.tag != true
            backendBtn.tag = nowGpu
            backendBtn.text = "Backend: " + if (nowGpu) "GPU (next load)" else "CPU (next load)"
            prefs.edit().putBoolean("llmGpu", nowGpu).apply()
        }
        backendBtn.tag = prefs.getBoolean("llmGpu", false)
        backendBtn.text = "Backend: " + if (prefs.getBoolean("llmGpu", false)) "GPU (next load)" else "CPU"
        val unloadBtn = flat("Unload model") { Thread { LlmRuntime.close("unload button"); ui.post { refresh() } }.start() }
        val backBtn = flat("Video") { host.navFly() }
        val rowCtl = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL }
        rowCtl.addView(backBtn, LinearLayout.LayoutParams(0, dp(48), 1f).apply { setMargins(dp(3), 0, dp(3), 0) })
        rowCtl.addView(backendBtn, LinearLayout.LayoutParams(0, dp(48), 1f).apply { setMargins(dp(3), 0, dp(3), 0) })
        rowCtl.addView(unloadBtn, LinearLayout.LayoutParams(0, dp(48), 1f).apply { setMargins(dp(3), 0, dp(3), 0) })
        col.addView(rowCtl)

        val rowAsk = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL }
        inputEt = EditText(context).apply {
            hint = "ask about the camera view…"; textSize = 13f; setTextColor(Color.WHITE); setHintTextColor(Color.GRAY)
            setBackgroundColor(Color.argb(255, 30, 32, 38)); minHeight = dp(48); maxLines = 2
        }
        micBtn = flat("Mic") { listen() }
        askBtn = flat("Ask", 14f) { askNow() }
        rowAsk.addView(inputEt, LinearLayout.LayoutParams(0, dp(48), 2.4f).apply { setMargins(dp(3), dp(4), dp(3), dp(4)) })
        rowAsk.addView(micBtn, LinearLayout.LayoutParams(0, dp(48), 0.8f).apply { setMargins(dp(3), dp(4), dp(3), dp(4)) })
        rowAsk.addView(askBtn, LinearLayout.LayoutParams(0, dp(48), 0.9f).apply { setMargins(dp(3), dp(4), dp(3), dp(4)) })
        col.addView(rowAsk)
        addView(col, LayoutParams(-1, -1))

        // graceful degradation: no recognizer on the device (or no RECORD_AUDIO) -> hide the mic
        if (!SpeechRecognizer.isRecognitionAvailable(context)) micBtn.visibility = GONE
    }

    // ---------------------------------------------------------------- lifecycle
    fun onPageShown() {
        refresh()
        val spec = selectedModel() ?: return
        if (!store.present(spec)) { modelsBlock.visibility = VISIBLE; refreshModelStatus(); return }
        modelsBlock.visibility = GONE
        if (!LlmRuntime.isLoadedFor(spec.key)) Thread {
            val ok = LlmRuntime.ensureLoaded(context, spec, prefs.getBoolean("llmGpu", false)) { s -> ui.post { statusTv.text = s } }
            ui.post { refresh(); if (!ok) statusTv.text = "model load failed — see log" }
        }.also { it.isDaemon = true }.start()
    }
    fun onPageHidden() {
        progTimer?.let { ui.removeCallbacks(it) }; progTimer = null
        stopSpeech(); speech?.destroy(); speech = null
        LlmRuntime.close("ask screen closed")
        inflight = false
    }

    private fun selectedModel(): LlmModelSpec? {
        val key = prefs.getString("llmModel", null) ?: return null
        val spec = LlmCatalog.find(key) ?: return null
        return if (store.present(spec)) spec else null
    }
    /** Fallback for the bench: prefer the saved model; if absent and any downloaded model exists, take that. */
    private fun anyModel(): LlmModelSpec? = selectedModel() ?: LlmCatalog.MODELS.firstOrNull { store.present(it) }

    private fun refresh() {
        val spec = selectedModel()
        if (spec == null) { modelsBlock.visibility = VISIBLE; refreshModelStatus() } else modelsBlock.visibility = GONE
        statusTv.text = when {
            spec == null -> "No model downloaded — pick one below (${store.freeBytes() / 1_048_576} MB free)."
            !LlmRuntime.isLoadedFor(spec.key) -> "${spec.key}: on the phone, engine idle (loads with the next question)."
            else -> "${spec.key} loaded on ${LlmRuntime.backendName.uppercase()} — ask away."
        }
    }
    private fun refreshModelStatus() {
        modelStatusTv.text = LlmCatalog.MODELS.joinToString("  ") { m ->
            "${m.key}: " + if (store.present(m)) "${store.sizeOf(m) / 1_048_576} MB on phone" else "not downloaded"
        } + " | free ${(store.freeBytes() / 1_048_576)} MB"
    }

    // ---------------------------------------------------------------- downloads
    private fun startDownload(spec: LlmModelSpec) {
        if (store.busy) { statusTv.text = "a download is already running"; return }
        val need = spec.sizeBytes - (if (store.present(spec)) store.sizeOf(spec) else 0)
        if (store.freeBytes() < need) { statusTv.text = "not enough space: need ${need / 1_048_576} MB, ${store.freeBytes() / 1_048_576} MB free"; return }
        host.log("downloading ${spec.file} (${spec.sizeBytes / 1_048_576} MB) from ${LlmCatalog.urls(prefs.getString(LlmCatalog.PREF_BASE_URL, LlmCatalog.DEFAULT_BASE_URL)!!, spec).first()}")
        store.download(spec, prefs.getString(LlmCatalog.PREF_BASE_URL, LlmCatalog.DEFAULT_BASE_URL)!!,
            onProgress = { done, total -> ui.post { if (total > 0) statusTv.text = "${spec.key}: ${done * 100 / total}% (${done / 1_048_576}/${total / 1_048_576} MB)" else statusTv.text = "${spec.key}: ${done / 1_048_576} MB" } },
            onDone = { ok, msg -> ui.post {
                host.log("download ${spec.key}: $msg")
                refreshModelStatus()
                if (ok) { prefs.edit().putString("llmModel", spec.key).apply(); refresh(); onPageShown() }
            } })
    }
    private fun deleteModelNow(spec: LlmModelSpec) {
        if (LlmRuntime.isLoadedFor(spec.key)) LlmRuntime.close("model deleted")
        val ok = store.deleteModel(spec)
        host.log("delete ${spec.file}: " + if (ok) "freed" else "nothing to delete (check for a .part)")
        prefs.edit().remove("llmModel").apply(); refresh()
    }

    // ---------------------------------------------------------------- ask
    private fun askNow() {
        if (inflight) { statusTv.text = "still answering — wait for the reply"; return }
        val q = inputEt.text.toString().trim()
        if (q.isEmpty()) return
        val spec = anyModel()
        if (spec == null) { statusTv.text = "download a model first"; modelsBlock.visibility = VISIBLE; return }
        inputEt.setText("")
        inflight = true; askBtn.isEnabled = false; askBtn.alpha = 0.5f
        chatTv.append("\n\nYou: $q\n"); answerTv.text = "…"
        val t0 = System.currentTimeMillis()
        val thermalBefore = phoneThermalStatus(context)
        val battBefore = phoneBatteryPct(context)
        val depthOn = host.depthActive()
        val pauseForLlm = LlmThermalPolicy.pauseDepth(thermalBefore, depthOn)
        if (pauseForLlm) { host.setDepthPaused(true); statusTv.text = "phone hot: depth paused for this query" }
        if (LlmThermalPolicy.hotCaution(thermalBefore)) statusTv.text = "PHONE HOT (thermal $thermalBefore) — answers will be slow, cool it down."
        // capture the CURRENT camera frame -> JPEG <= 640 px wide in cacheDir
        var jpegPath: String? = null
        host.currentFrame()?.let { bmp ->
            runCatching {
                val w = if (bmp.width > 640) 640 else bmp.width
                val h = (bmp.height.toLong() * w / bmp.width).toInt().coerceAtLeast(1)
                val small = if (bmp.width > 640) Bitmap.createScaledBitmap(bmp, w, h, true) else bmp
                val f = File(context.cacheDir, "llm_ask_$t0.jpg")
                FileOutputStream(f).use { small.compress(Bitmap.CompressFormat.JPEG, 85, it) }
                jpegPath = f.absolutePath
            }
        }
        if (jpegPath == null) statusTv.text = "no camera frame — answering from the question text only."
        val t0q = System.currentTimeMillis()
        Thread {
            val start = System.currentTimeMillis()
            var firstChunkMs = -1L
            LlmRuntime.ensureLoaded(context, spec, prefs.getBoolean("llmGpu", false)) { s -> Diag.d("llm", s) }
            LlmRuntime.ask(q, jpegPath,
                onChunk = { piece ->
                    if (firstChunkMs < 0) firstChunkMs = System.currentTimeMillis() - start
                    ui.post { answerTv.append(piece) }
                },
                onDone = { answer, chunks ->
                    finish(query = q, t0q = t0q, firstChunkMs = firstChunkMs, chunks = chunks, answer = answer, spec = spec,
                        jpeg = jpegPath != null, thermalBefore = thermalBefore, battBefore = battBefore, depthOn = depthOn, paused = pauseForLlm)
                },
                onError = { err ->
                    finish(query = q, t0q = t0q, firstChunkMs = firstChunkMs, chunks = 0, answer = "(error: $err)", spec = spec,
                        jpeg = jpegPath != null, thermalBefore = thermalBefore, battBefore = battBefore, depthOn = depthOn, paused = pauseForLlm)
                })
        }.also { it.isDaemon = true }.start()
    }

    private fun finish(query: String, t0q: Long, firstChunkMs: Long, chunks: Int, answer: String, spec: LlmModelSpec,
                       jpeg: Boolean, thermalBefore: Int, battBefore: Int, depthOn: Boolean, paused: Boolean) {
        val totalMs = System.currentTimeMillis() - t0q
        val ttft = if (firstChunkMs >= 0) firstChunkMs else totalMs
        val stats = LlmQueryStats(
            model = spec.key, backend = LlmRuntime.backendName, frame = if (jpeg) "jpeg" else "none",
            ttftMs = ttft, prefillMs = ttft, totalMs = totalMs,
            tokensOut = chunks, charsOut = answer.length,
            thermalBefore = thermalBefore, thermalAfter = phoneThermalStatus(context),
            battBefore = battBefore, battAfter = phoneBatteryPct(context),
            depthOn = depthOn, depthPausedForLlm = paused)
        val json = LlmMetrics.line(stats)
        host.emitMetrics(json)
        if (paused) host.setDepthPaused(false)
        ui.post {
            inflight = false; askBtn.isEnabled = true; askBtn.alpha = 1f
            statusTv.text = "ttft ${ttft}ms · total ${totalMs}ms · ${chunks} chunks · backend ${LlmRuntime.backendName} · thermal ${phoneThermalStatus(context)}"
            refresh()
        }
    }

    // ---------------------------------------------------------------- mic (last priority, degrades to hidden)
    private fun listen() {
        if (speech != null) return
        runCatching {
            speech = SpeechRecognizer.createSpeechRecognizer(context).apply {
                setRecognitionListener(object : RecognitionListener {
                    override fun onResults(b: android.os.Bundle) {
                        val best = b.getStringArrayList(SpeechRecognizer.RESULTS_RECOGNITION)?.firstOrNull()
                        if (!best.isNullOrEmpty()) ui.post { inputEt.setText(best) }
                    }
                    override fun onError(e: Int) { ui.post { micBtn.text = "Mic"; statusTv.text = "speech error $e" } }
                    override fun onPartialResults(b: android.os.Bundle) {}
                    override fun onEvent(a: Int, b: android.os.Bundle) {}
                    override fun onReadyForSpeech(b: android.os.Bundle) { ui.post { micBtn.text = "Listening…" } }
                    override fun onBeginningOfSpeech() {}
                    override fun onRmsChanged(v: Float) {}
                    override fun onBufferReceived(b: ByteArray) {}
                    override fun onEndOfSpeech() {}
                })
                startListening(android.content.Intent(RecognizerIntent.ACTION_RECOGNIZE_SPEECH).apply {
                    putExtra(RecognizerIntent.EXTRA_LANGUAGE_MODEL, RecognizerIntent.LANGUAGE_MODEL_FREE_FORM)
                    putExtra(RecognizerIntent.EXTRA_PREFER_OFFLINE, true)
                })
            }
            micBtn.text = "Mic…"
        }.onFailure { micBtn.visibility = GONE }
    }
    private fun stopSpeech() { runCatching { speech?.stopListening() } }
}
