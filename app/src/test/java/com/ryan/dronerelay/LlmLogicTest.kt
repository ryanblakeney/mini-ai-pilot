package com.ryan.dronerelay

import org.json.JSONObject
import org.junit.Assert.*
import org.junit.Test

/** LLM-0 pure-logic tests: metrics line, model catalog + URL policy, thermal policy, prompt. No Robolectric needed. */
class LlmLogicTest {

    private fun stats(model: String = "gemma-4-e2b") = LlmQueryStats(
        model = model, backend = "cpu", frame = "jpeg",
        ttftMs = 1500, prefillMs = 1500, totalMs = 6000,
        tokensOut = 90, charsOut = 412,
        thermalBefore = 1, thermalAfter = 2,
        battBefore = 88, battAfter = 87,
        depthOn = true, depthPausedForLlm = true)

    // (a) metrics line: exactly one line, valid JSON, every field, quote/newline escaping
    @Test fun metricsLineIsOneValidJsonLineWithAllFields() {
        val line = LlmMetrics.line(stats())
        assertEquals("single line", 1, line.lines().size)
        assertFalse("no raw newline", line.contains('\n'))
        val o = JSONObject(line)
        for (f in listOf("e", "model", "backend", "frame", "ttftMs", "prefillMs", "totalMs", "tokensOut", "charsOut",
            "decodeTokPerS", "thermalBefore", "thermalAfter", "battBefore", "battAfter", "depthOn", "depthPausedForLlm"))
            assertTrue("field $f present", o.has(f))
        assertEquals("llm", o.getString("e"))
        assertEquals("gemma-4-e2b", o.getString("model"))
        assertEquals(1500, o.getLong("ttftMs"))
        assertEquals(6000, o.getLong("totalMs"))
        assertEquals(90, o.getInt("tokensOut"))
        assertEquals(20.0, o.getDouble("decodeTokPerS"), 0.001)   // 90 chunks over (6000-1500) ms = 20 tok/s
        assertTrue(o.getBoolean("depthOn") && o.getBoolean("depthPausedForLlm"))
    }

    @Test fun metricsEscapesQuotesAndDropsNewlines() {
        val line = LlmMetrics.line(stats().copy(model = "evil\"model\\key", backend = "cp\nu"))
        assertEquals(1, line.lines().size)
        val o = JSONObject(line)   // would throw on broken JSON
        assertEquals("evil\"model\\key", o.getString("model"))
        assertEquals("cpu", o.getString("backend"))   // control chars (newline) dropped, never left raw
    }

    @Test fun metricsDecodeRateZeroWhenNoDecodeTime() {
        val o = JSONObject(LlmMetrics.line(stats().copy(ttftMs = 500, totalMs = 500)))
        assertEquals(0.0, o.getDouble("decodeTokPerS"), 0.0001)
    }

    // (b) catalog: sizes, files, lab-first URL resolution + HF fallback ONLY for gemma-4-e2b
    @Test fun catalogEntriesMatchSpec() {
        val three = LlmCatalog.find("gemma-3n-e2b")!!
        val four = LlmCatalog.find("gemma-4-e2b")!!
        assertEquals("gemma-3n-E2B-it-int4.litertlm", three.file)
        assertEquals(3_655_827_456L, three.sizeBytes)
        assertEquals("gemma-4-E2B-it.litertlm", four.file)
        assertEquals(2_588_147_712L, four.sizeBytes)
        assertEquals(LlmCatalog.DEFAULT_BASE_URL, "http://100.115.127.16:8234/")
    }

    @Test fun urlResolutionLabFirstFallbackOnlyForGemma4() {
        val three = LlmCatalog.find("gemma-3n-e2b")!!
        val four = LlmCatalog.find("gemma-4-e2b")!!
        val u3 = LlmCatalog.urls("http://100.115.127.16:8234/", three)
        assertEquals(listOf("http://100.115.127.16:8234/gemma-3n-E2B-it-int4.litertlm"), u3)   // license-gated: lab mirror only
        val u4 = LlmCatalog.urls("http://100.115.127.16:8234/", four)
        assertEquals(2, u4.size)
        assertEquals("http://100.115.127.16:8234/gemma-4-E2B-it.litertlm", u4[0])              // lab FIRST
        assertTrue(u4[1].startsWith("https://huggingface.co/litert-community/"))
        assertEquals(2, LlmCatalog.urls("http://mirror.local", four).size)                      // missing trailing slash fixed
        assertTrue(LlmCatalog.urls("http://mirror.local", four)[0].startsWith("http://mirror.local/"))
        val blank = LlmCatalog.urls("  ", four)                               // blank base falls back to the default mirror
        assertEquals(2, blank.size)
        assertTrue(blank[0].startsWith(LlmCatalog.DEFAULT_BASE_URL))
    }

    // (c) thermal policy: pause depth only when depth actually runs AND the phone reports moderate+ heat
    @Test fun thermalPausePolicy() {
        assertFalse(LlmThermalPolicy.pauseDepth(-1, true))    // API < 29 / unknown
        assertFalse(LlmThermalPolicy.pauseDepth(0, true))     // none
        assertFalse(LlmThermalPolicy.pauseDepth(1, true))     // light
        assertTrue(LlmThermalPolicy.pauseDepth(2, true))      // moderate -> yield the cores
        assertTrue(LlmThermalPolicy.pauseDepth(3, true))      // severe
        assertTrue(LlmThermalPolicy.pauseDepth(4, true))      // critical+
        assertFalse(LlmThermalPolicy.pauseDepth(3, false))    // depth not running: nothing to pause
        assertTrue(LlmThermalPolicy.hotCaution(3)); assertFalse(LlmThermalPolicy.hotCaution(2))
    }

    // (d) prompt builder must keep the feet instruction
    @Test fun promptUsesFeetAndStaysShort() {
        val p = LlmPrompt.systemInstruction()
        assertTrue("mentions feet", p.contains("feet"))
        assertTrue(p.contains("drone"))
        assertTrue("short on purpose (prefill latency)", p.length < 250)
    }

    @Test fun benchQuestionSet() {
        assertEquals(10, LlmBench.QUESTIONS.size)
        assertEquals("what is directly ahead?", LlmBench.QUESTIONS.first())
        assertEquals("list everything you can see.", LlmBench.QUESTIONS.last())
        assertTrue(LlmBench.QUESTIONS.any { it.contains("ft") })
    }

    @Test fun sha256OfKnownBytes() {   // empty input digest (also used by ModelStore on finished files)
        val f = java.io.File.createTempFile("llm-sha", ".bin"); f.deleteOnExit()
        java.io.FileOutputStream(f).use { it.write("abc".toByteArray()) }
        assertEquals("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", DigestInputStreamShim.sha256(f))
    }
}
