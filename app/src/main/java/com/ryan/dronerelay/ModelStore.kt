package com.ryan.dronerelay

import android.content.Context
import java.io.File
import java.io.FileInputStream
import java.net.HttpURLConnection
import java.net.URL
import java.security.MessageDigest

/** One on-device LLM the Ask-the-drone beta can download. Pure data (no Android types): JVM-tested. */
data class LlmModelSpec(val key: String, val display: String, val file: String, val sizeBytes: Long,
                        /** empty = checksum not pinned yet: the actual sha256 is still computed and logged. */
                        val sha256: String,
                        /** Public fallback URL (only Apache-2.0 models; the 3n is license-gated on HF). */
                        val hfFallback: String? = null)

/** Model catalog + URL resolution (lab mirror first). Pure: JVM-tested. */
object LlmCatalog {
    const val DEFAULT_BASE_URL = "http://100.115.127.16:8234/"     // lab mirror (tools/lab_server serving the .litertlm files)
    const val PREF_BASE_URL = "llmBaseUrl"
    val MODELS: List<LlmModelSpec> = listOf(
        LlmModelSpec("gemma-3n-e2b", "Gemma 3n E2B (3.4 GB, Gemma license — private use OK; 3n must come from the lab mirror)",
            "gemma-3n-E2B-it-int4.litertlm", 3_655_827_456L,
            sha256 = "2ed7bc3a0026c93d5b8a4544b352d9d00cd66ff0bac3ef6a20ac3d2cba4010d6"),  // lab copy in ~/llm-models/llm0, size verified
        LlmModelSpec("gemma-4-e2b", "Gemma 4 E2B (2.4 GB, Apache-2.0)",
            "gemma-4-E2B-it.litertlm", 2_588_147_712L,
            sha256 = "181938105e0eefd105961417e8da75903eacda102c4fce9ce90f50b97139a63c",   // lab copy in ~/llm-models/llm0, verified
            hfFallback = "https://huggingface.co/litert-community/gemma-4-E2B-it-litert-lm/resolve/main/gemma-4-E2B-it.litertlm"),
    )
    fun find(key: String): LlmModelSpec? = MODELS.firstOrNull { it.key == key }
    /** Lab mirror first; the Hugging Face fallback only for models that declare one. */
    fun urls(baseUrl: String, spec: LlmModelSpec): List<String> {
        val b = baseUrl.trim().ifEmpty { DEFAULT_BASE_URL }
        return listOf((if (b.endsWith("/")) b else "$b/") + spec.file) + listOfNotNull(spec.hfFallback)
    }
}

/** Downloads/inspects .litertlm files in app external storage — never bundled in the APK. Resume via HTTP Range; sha256 checked when the catalog pins one. */
class ModelStore(private val ctx: Context, private val onLog: (String) -> Unit) {
    private val dir: File get() = ctx.getExternalFilesDir("llm") ?: File(ctx.filesDir, "llm").also { it.mkdirs() }
    @Volatile var busy = false; private set

    fun fileFor(spec: LlmModelSpec): File = File(dir, spec.file)
    fun present(spec: LlmModelSpec): Boolean = fileFor(spec).isFile && fileFor(spec).length() > 0
    fun sizeOf(spec: LlmModelSpec): Long = fileFor(spec).length()
    fun freeBytes(): Long = dir.usableSpace
    /** true when the finished (not partial) file matches its expected size. */
    fun complete(spec: LlmModelSpec): Boolean = present(spec) && sizeOf(spec) == spec.sizeBytes

    fun deleteModel(spec: LlmModelSpec): Boolean {
        val part = File(dir, spec.file + ".part")
        val ok = fileFor(spec).delete()
        part.delete()
        return ok
    }

    /** Background download: .part + Range resume, progress, sha256 log (mismatch vs a non-empty catalog hash deletes the file). One download at a time. */
    fun download(spec: LlmModelSpec, baseUrl: String,
                 onProgress: (done: Long, total: Long) -> Unit,
                 onDone: (ok: Boolean, msg: String) -> Unit): Thread {
        if (busy) { onDone(false, "a download is already running"); return Thread { } }
        busy = true
        val t = Thread {
            try {
                runCatching { fetch(spec, baseUrl, onProgress) }
                    .onSuccess { onDone(true, it) }
                    .onFailure { onDone(false, "error: ${it.javaClass.simpleName}: ${it.message}") }
            } finally { busy = false }
        }
        t.isDaemon = true; t.name = "llm-download"; t.start(); return t
    }

    private fun fetch(spec: LlmModelSpec, baseUrl: String, onProgress: (Long, Long) -> Unit): String {
        val errors = StringBuilder()
        for (url in LlmCatalog.urls(baseUrl, spec)) {
            try { return fetchOne(spec, url, onProgress) }
            catch (e: Throwable) { errors.append(" | $url: ${e.javaClass.simpleName} ${e.message}"); onLog("download failed from $url (${e.message})") }
        }
        throw IllegalStateException("no source could deliver ${spec.file}:$errors")
    }

    private fun fetchOne(spec: LlmModelSpec, url: String, onProgress: (Long, Long) -> Unit): String {
        val part = File(dir, spec.file + ".part")
        var done = if (part.isFile) part.length() else 0L
        val c = URL(url).openConnection() as HttpURLConnection
        c.connectTimeout = 8000; c.readTimeout = 30_000
        if (done > 0) c.setRequestProperty("Range", "bytes=$done-")
        val code = c.responseCode
        if (code == HttpURLConnection.HTTP_PARTIAL) { /* resume from $done */ }
        else if (code == HttpURLConnection.HTTP_OK) { done = 0 }        // server ignores Range: start over
        else { c.disconnect(); throw IllegalStateException("HTTP $code from $url") }
        val total = if (spec.sizeBytes > 0) spec.sizeBytes else if (code == 206) done + c.contentLength.toLong() else c.contentLength.toLong()
        if (total > 0 && c.contentLength.toLong() > 0 && total - done > freeBytes()) { c.disconnect(); throw IllegalStateException("not enough free space: need ${(total - done) / 1_048_576} MB") }
        c.inputStream.use { input ->
            part.outputStream().buffered().use { out ->
                val buf = ByteArray(1 shl 16)
                var lastTick = 0L
                while (true) {
                    val n = input.read(buf); if (n <= 0) break
                    out.write(buf, 0, n); done += n
                    val now = System.currentTimeMillis()
                    if (now - lastTick >= 500) { lastTick = now; onProgress(done, total) }
                }
            }
        }
        c.disconnect()
        if (total > 0 && part.length() != total) throw IllegalStateException("incomplete: ${part.length()}/$total bytes")
        val sha = sha256Of(part)
        onLog("${spec.file} sha256=$sha")
        if (spec.sha256.isNotEmpty() && !sha.equals(spec.sha256, ignoreCase = true)) {
            part.delete(); throw IllegalStateException("sha256 mismatch (expected ${spec.sha256.take(16)}…, got ${sha.take(16)}…) — file deleted")
        }
        val f = fileFor(spec)
        if (f.exists()) f.delete()
        if (!part.renameTo(f)) throw IllegalStateException("rename to ${f.name} failed")
        return "done: ${f.length() / 1_048_576} MB"
    }

    private fun sha256Of(f: File): String =
        DigestInputStreamShim.sha256(f)
}

/** Streaming sha256 of a file (no Android types: JVM-tested). */
object DigestInputStreamShim {
    fun sha256(f: File): String =
        FileInputStream(f).use { input ->
            val md = MessageDigest.getInstance("SHA-256")
            val buf = ByteArray(1 shl 16)
            while (true) { val n = input.read(buf); if (n <= 0) break; md.update(buf, 0, n) }
            md.digest().joinToString("") { "%02x".format(it) }
        }
}
