package com.ryan.dronerelay

import android.content.Context
import android.os.BatteryManager
import android.os.Build
import android.os.PowerManager
import com.google.ai.edge.litertlm.Backend
import com.google.ai.edge.litertlm.Content
import com.google.ai.edge.litertlm.Contents
import com.google.ai.edge.litertlm.Conversation
import com.google.ai.edge.litertlm.ConversationConfig
import com.google.ai.edge.litertlm.Engine
import com.google.ai.edge.litertlm.EngineConfig
import com.google.ai.edge.litertlm.LiteRtLmJniException
import com.google.ai.edge.litertlm.Message
import java.io.File
import java.util.Locale
import kotlinx.coroutines.runBlocking

/** Keep it short — prefill tokens dominate latency on this hardware. */
object LlmPrompt {
    const val SYSTEM = "You are the vision assistant of a drone. Use feet for distances. Answer briefly and factually about what is in the image. If unsure, say so."
    fun systemInstruction(): String = SYSTEM
}

/** Thermal rule (pure): pause the depth model while an LLM query runs when the phone already reports heat. */
object LlmThermalPolicy {
    /** thermalBefore = PowerManager.currentThermalStatus (-1 = API < 29 / unknown). >= 2 = moderate or worse. */
    fun pauseDepth(thermalBefore: Int, depthOn: Boolean): Boolean = depthOn && thermalBefore >= 2
    fun hotCaution(thermalBefore: Int): Boolean = thermalBefore >= 3
}

/** One completed LLM query — every field of the bench metrics line (pure: JVM-tested). */
data class LlmQueryStats(
    val model: String, val backend: String, val frame: String,          // frame: "jpeg" | "none"
    val ttftMs: Long, val prefillMs: Long, val totalMs: Long,
    val tokensOut: Int, val charsOut: Int,
    val thermalBefore: Int, val thermalAfter: Int,
    val battBefore: Int, val battAfter: Int,
    val depthOn: Boolean, val depthPausedForLlm: Boolean,
)

/** One single-line JSON per query; Recorder sanitises quotes for its jsonl, Diag carries it raw. */
object LlmMetrics {
    fun esc(s: String): String = buildString {
        for (ch in s) when (ch) {
            '\\' -> append("\\\\")
            '"' -> append("\\\"")
            '\n', '\r' -> Unit   // dropped: never leave raw control chars in the jsonl
            else -> if (ch.code >= 0x20) append(ch)
        }
    }
    fun line(q: LlmQueryStats): String {
        val decode = if (q.totalMs - q.ttftMs > 0) q.tokensOut * 1000.0 / (q.totalMs - q.ttftMs) else 0.0
        return "{" +
            "\"e\":\"llm\"," +
            "\"model\":\"${esc(q.model)}\"," +
            "\"backend\":\"${esc(q.backend)}\"," +
            "\"frame\":\"${esc(q.frame)}\"," +
            "\"ttftMs\":${q.ttftMs},\"prefillMs\":${q.prefillMs},\"totalMs\":${q.totalMs}," +
            "\"tokensOut\":${q.tokensOut},\"charsOut\":${q.charsOut}," +
            "\"decodeTokPerS\":${String.format(Locale.US, "%.2f", decode)}," +
            "\"thermalBefore\":${q.thermalBefore},\"thermalAfter\":${q.thermalAfter}," +
            "\"battBefore\":${q.battBefore},\"battAfter\":${q.battAfter}," +
            "\"depthOn\":${q.depthOn},\"depthPausedForLlm\":${q.depthPausedForLlm}}"
    }
}

fun phoneThermalStatus(ctx: Context): Int =
    if (Build.VERSION.SDK_INT >= 29) runCatching { (ctx.getSystemService(Context.POWER_SERVICE) as PowerManager).currentThermalStatus }.getOrDefault(-1) else -1

/** Battery % from the sticky broadcast — a plain value read, safe off the main thread. */
fun phoneBatteryPct(ctx: Context): Int = runCatching {
    val i = ctx.registerReceiver(null, android.content.IntentFilter(android.content.Intent.ACTION_BATTERY_CHANGED)) ?: return -1
    val lv = i.getIntExtra(BatteryManager.EXTRA_LEVEL, -1); val sc = i.getIntExtra(BatteryManager.EXTRA_SCALE, 100)
    if (lv >= 0 && sc > 0) lv * 100 / sc else -1
}.getOrDefault(-1)

/**
 * LiteRT-LM wrapper: exactly one engine loaded at a time (3.4 GB models eat RAM/heat).
 * Load on demand (initialize() takes tens of seconds — always on a background thread),
 * unload on Ask-screen close and after LlmRuntime.IDLE_MS of no queries. Display-only: this NEVER touches flight control.
 */
object LlmRuntime {
    const val IDLE_MS = 120_000L
    @Volatile private var engine: Engine? = null
    @Volatile private var modelKey: String? = null
    @Volatile var backendName = "cpu"; private set
    @Volatile var lastUseMs = 0L; private set
    @Volatile var busy = false; private set

    fun loadedModel(): String? = modelKey
    fun isLoadedFor(key: String): Boolean = modelKey == key

    /** Slow (tens of seconds): call on a background thread. GPU is tried first when asked, falling back to CPU. */
    @Synchronized fun ensureLoaded(ctx: Context, spec: LlmModelSpec, wantGpu: Boolean, onLog: (String) -> Unit): Boolean {
        if (modelKey == spec.key) return true
        close("model switch")
        val path = File(ctx.getExternalFilesDir("llm"), spec.file).absolutePath
        if (!File(path).isFile) { onLog("model file missing: ${spec.file}"); return false }
        lastUseMs = System.currentTimeMillis()
        val tries = if (wantGpu) listOf("gpu" to Backend.GPU(), "cpu" to Backend.CPU()) else listOf("cpu" to Backend.CPU())
        for ((name, be) in tries) {
            val t0 = System.currentTimeMillis()
            try {
                onLog("loading ${spec.key} on $name (slow first time)…")
                val e = Engine(EngineConfig(modelPath = path, backend = be, visionBackend = be, cacheDir = ctx.cacheDir.absolutePath))
                e.initialize()
                engine = e; modelKey = spec.key; backendName = name; lastUseMs = System.currentTimeMillis()
                onLog("${spec.key} loaded on $name in ${(System.currentTimeMillis() - t0) / 1000}s")
                startIdleWatch()
                return true
            } catch (ex: Throwable) {
                val msg = ex.message?.take(200) ?: ex.javaClass.simpleName
                onLog("load on $name failed: $msg")
                Diag.d("llm", "engine load failed ($name): ${ex.javaClass.simpleName}")
            }
        }
        return false
    }

    /**
     * Streams one answer. Runs on the CALLER's thread (background); onChunk/onDone/onError are called from it,
     * so the UI must post to itself. stats carry thermal/battery/depth snapshots taken by the caller around this.
     */
    fun ask(question: String, jpegPath: String?, onChunk: (String) -> Unit, onDone: (answer: String, chunks: Int) -> Unit, onError: (String) -> Unit) {
        val e = engine ?: run { onError("engine not loaded"); return }
        var conv: Conversation? = null
        try {
            conv = e.createConversation(ConversationConfig(systemInstruction = Contents.of(LlmPrompt.SYSTEM)))
            val contents = if (jpegPath != null) Contents.of(Content.ImageFile(jpegPath), Content.Text(question)) else Contents.of(question)
            val sb = StringBuilder(); var chunks = 0
            val flow = conv.sendMessageAsync(contents)
            runBlocking {
                flow.collect { m ->
                    val piece = textOf(m)
                    if (piece.isNotEmpty()) { chunks++; sb.append(piece); onChunk(piece) }
                }
            }
            onDone(sb.toString(), chunks)
        } catch (ex: LiteRtLmJniException) { onError("engine: ${ex.message?.take(200) ?: "jni error"}") }
        catch (ex: Throwable) { onError("${ex.javaClass.simpleName}: ${ex.message?.take(200)}") }
        finally { runCatching { conv?.close() }; lastUseMs = System.currentTimeMillis() }
    }

    /** Message chunk -> plain text (ImageFile/other parts ignored). */
    fun textOf(m: Message): String = m.contents.contents.filterIsInstance<Content.Text>().joinToString("") { it.text }

    @Synchronized fun close(reason: String) {
        val e = engine ?: return
        engine = null; modelKey = null
        runCatching { e.close() }
        Diag.d("llm", "engine unloaded ($reason)")
    }

    private var idleWatch: Thread? = null
    private fun startIdleWatch() {
        if (idleWatch?.isAlive == true) return
        idleWatch = Thread {
            while (true) {
                try { Thread.sleep(10_000) } catch (_: InterruptedException) { break }
                if (engine == null) break
                if (System.currentTimeMillis() - lastUseMs > IDLE_MS) { close("idle ${IDLE_MS / 1000}s"); break }
            }
        }.also { it.isDaemon = true; it.name = "llm-idle" }.also { it.start() }
    }
}
